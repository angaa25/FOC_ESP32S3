/*
 * FOC para PMSM en ESP32-S3 (ESP-IDF 5.2 o superior)
 * Pines segun el esquematico de la PCB (ESP32-S3-DEVKITC-1-N8)
 *
 *  - Lazo de corriente (id/iq) a 10 kHz sincronizado con MCPWM -> tarea en el nucleo 1
 *  - PWM 20 kHz centrado (up/down) con MCPWM (3 salidas, una por fase)
 *  - Encoder en cuadratura con PCNT (x4)
 *  - ADC continuo (DMA) para ia, ib, Vbus, temperatura y potenciometro
 *  - Lazo de velocidad a 1 kHz (opcional)
 *  - Botones Start / Stop / Dir y LEDs verde / amarillo / rojo de estado
 *  - Telemetria UART binaria a 921600 baud: muestras FOC a 2 kHz y estado a 50 Hz
 *
 *  >>> ANTES DE PROBAR: revisa TODA la seccion "CONFIGURACION" (motor, limites, escalas). <<<
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "driver/pulse_cnt.h"
#include "driver/uart.h"
#include "esp_adc/adc_continuous.h"
#include "soc/soc_caps.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "esp_attr.h"
#include "ota_update.h"
#include "cloud_logger.h"
#include "remote_control.h"

/* ============================ CONFIGURACION ============================ */

/* ---- Pines (segun las etiquetas del esquematico) ---- */
#define PIN_PWM_A       8        /* PWMA      -> GPIO8  (pin 12 del modulo) */
#define PIN_PWM_B       18       /* PWMB      -> GPIO18 (pin 11) */
#define PIN_PWM_C       5        /* PWMC      -> GPIO5  (pin 5)  */
#define PIN_DRV_EN      (-1)     /* el esquematico no tiene pin de habilitacion; -1 = no existe */
#define PIN_ENC_A       11       /* EncA      -> GPIO11 (pin 17); encoder de 5 V: usa nivel 3.3 V seguro */
#define PIN_ENC_B       10       /* EncB      -> GPIO10 (pin 16) */
#define PIN_ENC_Z       9        /* EncZ      -> GPIO9  (pin 15); indice, no se usa por ahora */
#define ENC_GLITCH_FILTER_NS 1000 /* rechaza picos <1 us; a 100-200 rad/s no recorta pulsos válidos */
#define PIN_BTN_START   16       /* B_start   -> GPIO16 (pin 9),  activo en bajo */
#define PIN_BTN_STOP    17       /* B_stop    -> GPIO17 (pin 10), activo en bajo */
#define PIN_BTN_DIR     15       /* B_dir     -> GPIO15 (pin 8),  activo en bajo */
#define PIN_LED_FAULT   12       /* LED de falla -> GPIO12 (pin 18) */
#define PIN_LED_G       21       /* LED_G     -> GPIO21 (pin 27) */
#define PIN_LED_Y       41       /* LED_Y     -> GPIO41 (pin 38, MTDI) */
#define PIN_LED_R       40       /* LED_R     -> GPIO40 (pin 37, MTDO) */

#define LED_ON_LEVEL    1        /* nivel que enciende el LED (0 si tu LED va a 3V3) */


/* Canales ADC1 (en ESP32-S3: GPIO1..GPIO10 = ADC1_CH0..CH9). Usa solo ADC1. */
#define ADC_CH_IA       ADC_CHANNEL_1   /* ADC_A -> GPIO2 */
#define ADC_CH_IB       ADC_CHANNEL_0   /* ADC_B -> GPIO1 */
#define ADC_CH_VBUS     ADC_CHANNEL_5   /* Vbus  -> GPIO6 */
#define ADC_CH_TEMP     ADC_CHANNEL_3   /* Temp  -> GPIO4 */
#define ADC_CH_POT      ADC_CHANNEL_6   /* Sref  -> GPIO7 (potenciometro de referencia) */

/* ---- Escalas del ADC y vueltas de conductor por sensor ---- */
#define I_PER_COUNT     (282.84f / 4096.0f)   /* A/cuenta para una pasada por el sensor */
#define CURRENT_SENSOR_TURNS_A 9.0f           /* el conductor de fase A atraviesa el sensor 8 veces */
#define CURRENT_SENSOR_TURNS_B 9.0f           /* el conductor de fase B atraviesa el sensor 8 veces */
#define I_PER_COUNT_A   (I_PER_COUNT / CURRENT_SENSOR_TURNS_A)
#define I_PER_COUNT_B   (I_PER_COUNT / CURRENT_SENSOR_TURNS_B)
#define I_SIGN_A        (1.0f)                 /* sentido fisico A invertido: restaurar polaridad ADC */
#define I_SIGN_B        (1.0f)                 /* sentido fisico B invertido: restaurar polaridad ADC */
#define I_GAIN_A        1.000f                 /* calibración individual; ajustar solo con amperímetro */
#define I_GAIN_B        1.000f                 /* calibración individual; ajustar solo con amperímetro */
#define VBUS_CAL_REAL_V 48.0f                 /* punto de calibracion medido con multimetro */
#define VBUS_CAL_APP_V  45.0f                 /* lectura aproximada actual del panel a 48 V reales */
#define VBUS_PER_COUNT  ((80.0f / 4096.0f) * (VBUS_CAL_REAL_V / VBUS_CAL_APP_V)) /* V/cuenta */
/* Temperatura: NTC de la STEVAL en divisor 3V3 -> R6 -> NTC -> (Vout) -> R7 -> GND */
#define NTC_VCC         3.3f
#define NTC_R6          0.0f         /* ohm: del diagrama sale ~0 (0.8 V a 25 C con R7 = 1.5k) */
#define NTC_R7          1500.0f      /* ohm */
#define NTC_R0          4700.0f      /* ohm a 25 C */
#define NTC_T0_K        298.15f
#define NTC_BETA        3500.0f      /* valida de 25 a 50 C (error ~2 C a 100 C) */
#define ADC_VFS_V       3.3f         /* mismo supuesto que VBUS_PER_COUNT; con 12 dB el real ronda 3.1 V: calibra */
#define POT_MAX_COUNTS  (4095.0f)

/* ---- Motor (EJEMPLO: Teknic M-2310 P/C/Y; cambia por tu modelo) ---- */
#define PP              4            /* pares de polos (8 polos) */
#define CPR             4000         /* cuentas por vuelta POST-cuadratura de tu encoder */
#define RS_MOTOR_PHASE  0.36f        /* ohm por fase del motor (fase-fase / 2) */
#define R_SERIE_EXT     0.44f        /* DCR medida de cada reactor externo [ohm/fase] */
#define RS              (RS_MOTOR_PHASE + R_SERIE_EXT) /* 0.80 ohm total por fase */
#define LS_MOTOR        0.2e-3f      /* H por fase del motor (fase-fase / 2) */
#define L_SERIE_EXT     1.0e-3f      /* H añadidos en serie en CADA fase; poner 0 si se retiran */
#define LS              (LS_MOTOR + L_SERIE_EXT) /* inductancia total por fase: 1.2 mH con L_SERIE_EXT=1 mH */
#define J_TOTAL         7.0616e-6f   /* kg*m^2: inercia del rotor M-2310P; suma la carga acoplada */
#define KT_NM_A         (1.5f * PP * 0.00639f)   /* N*m/A = 1.5*pp*lambda_pm */

/* ---- Frecuencias ---- */
#define F_PWM           20000
#define F_CTRL          10000                    /* lazo de corriente */
#define F_SPD           10000                     /* lazo de velocidad: coincide con el Ts de las ganancias PID */
#define SPD_DIV         (F_CTRL / F_SPD)
#define TS_I            (1.0f / F_CTRL)
#define TS_W            (1.0f / F_SPD)

/* ---- Ganancias PI (EDITA ESTE BLOQUE PARA AJUSTAR EL CONTROL) ----
 * Valores iniciales conservados del ajuste original del archivo.
 * PI de corriente: KP en V/A, KI en V/(A*s).
 * PI de velocidad: KP en A/(rad/s), KI en A/(rad/s*s).
 * LS incluye las inductancias externas para el modelo; estas ganancias son constantes y no se recalculan solas.
 * Cambia estos valores directamente; no es necesario modificar el resto del código.
 */
#define PI_F            3.14159265f
#define PI_ID_KP        3.01593f    /* RL a 400 Hz: 2*pi*400*LS, LS total = 1.2 mH */
#define PI_ID_KI        2010.62f    /* 2*pi*400*RS, RS total = 0.80 ohm/fase */
#define PI_IQ_KP        3.01593f
#define PI_IQ_KI        2010.62f
/* PID de velocidad: zeta=1, wn=25 rad/s, razon Kt*Kd/J=0.25.
 * Calculado con J_TOTAL nominal; agregar la inercia real de cualquier carga acoplada. */
#define PI_SPEED_KP     0.0115115f
#define PI_SPEED_KI     0.143893f
#define PI_SPEED_KD     4.60459e-5f /* derivada sobre velocidad medida */
#define PI_SPEED_TF     0.0031831f  /* filtro D a 50 Hz */
/* Anti-windup por back-calculation: ganancia [1/s] con que el integrador se descarga cuando iq satura. */
#define PI_SPEED_AW_KB  200.0f

/* ---- Observador de velocidad (PLL) a 10 kHz: reemplaza diferencia a 1 kHz + filtro de 30 Hz ----
 * Seguidor de tipo 2 sobre la cuenta del encoder: th' = w + L1*e, w' = L2*e, con L1 = 2*w0 y L2 = w0^2.
 * Sube SPEED_OBS_HZ para menos retardo (mas ruido de cuantizacion); 150 Hz es el valor simulado. */
#define SPEED_OBS_HZ    150.0f
#define SPEED_OBS_W0    (2.0f * 3.14159265f * SPEED_OBS_HZ)
#define SPEED_OBS_L1    (2.0f * SPEED_OBS_W0)
#define SPEED_OBS_L2    (SPEED_OBS_W0 * SPEED_OBS_W0)
/* Filtro adicional tras el PLL, solo para la realimentacion del PI de velocidad.
 * Su corte queda muy por encima del ancho de banda mecanico para no retrasar el control. */
#define SPEED_CTRL_FILTER_HZ 50.0f

/* ---- Freno activo contra sobrevelocidad (p. ej. al quitar la carga de golpe) ----
 * Si |velocidad| supera a la referencia en mas de MARGIN, se fuerza iq de signo contrario
 * proporcional al exceso, con tope IMAX. Devuelve energia al bus: vigila Vbus (VBUS_MAX = 75 V). */
#define SPEED_BRAKE_EN      1
#define SPEED_BRAKE_MARGIN  15.0f    /* rad/s de exceso antes de frenar */
#define SPEED_BRAKE_KP      0.05f    /* A por rad/s de exceso */
#define SPEED_BRAKE_IMAX    3.0f     /* A, corriente maxima de frenado */

/* (SPEED_FILTER_HZ ya no se usa: el filtro de 30 Hz fue sustituido por el observador.) */
/* Telemetría binaria UART: 2 kHz, compacta para no bloquear el FOC. */
#define POT_FILTER_HZ   10.0f        /* suaviza el ruido del potenciometro sin retraso excesivo */
#define FOC_UART_BAUD 921600
#define WAVE_TELEM_HZ 2000
#define UART_TX_RING_BYTES 8192
#define WAVE_QUEUE_DEPTH 64
#define UART_SYNC_0 0xA5
#define UART_SYNC_1 0x5A
#define UART_TYPE_WAVE 0x03          /* v5: agrega Iq sin limite, Vq e indice de modulacion */
#define UART_TYPE_STATUS 0x02
#define UART_WAVE_FRAME_LEN 32
#define UART_STATUS_FRAME_LEN 23

_Static_assert((F_CTRL % WAVE_TELEM_HZ) == 0, "F_CTRL debe ser multiplo de WAVE_TELEM_HZ");
_Static_assert((F_PWM % F_CTRL) == 0, "F_PWM debe ser multiplo de F_CTRL");

/* ---- Modo de prueba ---- */
#define USE_SPEED_LOOP  1            /* 1: lazo de velocidad con el potenciometro; 0: iq fija */
#define TEST_IQ_REF     0.5f         /* A, solo si USE_SPEED_LOOP = 0 */
#define IQ_RAMP         2.0f         /* A/s, rampa de iq en modo iq fija */
#define SPEED_MAX_RPM   6000.0f     /* limite de la referencia del potenciometro */
#define SPEED_MAX_RADS  (SPEED_MAX_RPM * 0.10471976f) /* rad/s mecanicos: 6000 rpm = 628.32 rad/s */
#define SPEED_ZERO_TARGET_RADS 5.0f /* debajo de esto, trata el pot como cero y no energiza */
#define SPEED_RAMP      50.0f        /* rad/s^2 */
#define SPEED_RAMP_DOWN 75.0f        /* rad/s^2 */
#define TEST_PROFILE_ENABLE 1        /* Start ejecuta una prueba automatica; Stop la cancela */
#define TEST_PROFILE_TARGET_RADS (0.5f * SPEED_MAX_RADS) /* mitad del nominal: 3000 rpm */
#define TEST_PROFILE_DURATION_MS 30000UL
#define TEST_PROFILE_RAMP_UP_MS ((uint32_t)(1000.0f * TEST_PROFILE_TARGET_RADS / SPEED_RAMP + 0.5f))
#define TEST_PROFILE_RAMP_DOWN_MS ((uint32_t)(1000.0f * TEST_PROFILE_TARGET_RADS / SPEED_RAMP_DOWN + 0.5f))
#define TEST_PROFILE_HOLD_MS (TEST_PROFILE_DURATION_MS - TEST_PROFILE_RAMP_UP_MS - TEST_PROFILE_RAMP_DOWN_MS)
#define SPEED_TOL_IN    0.5f         /* rad/s */
#define SPEED_TOL_OUT   2.5f         /* rad/s */
#define SPEED_AT_TOL_IN_MIN  4.0f    /* tolerancia minima real para declarar velocidad alcanzada [rad/s] */
#define SPEED_AT_TOL_OUT_MIN 8.0f    /* banda de salida con histeresis [rad/s] */
#define SPEED_AT_TOL_IN_FRAC  0.02f  /* 2% de la referencia */
#define SPEED_AT_TOL_OUT_FRAC 0.04f  /* 4% de la referencia */
#define SPEED_AT_DWELL_MS     250    /* tiempo estable requerido para LED rojo */
#define SPEED_LOST_DWELL_MS  200    /* error persistente requerido para volver a LED amarillo */
#define IQ_MAX          5.5f         /* A  <<< PON AQUI TU VALOR REAL (en tu prueba con carga la peticion llego a 5.5 A) */
#define I_ALIGN         1.0f         /* A en eje d durante la alineacion */
#define ALIGN_TIME_MS   1500

/* ---- Protecciones ---- */
#define I_FAULT         30.0f          /* A por fase  <<< PON AQUI TU VALOR REAL. Con 5.5 A de iq se midieron picos de 8 A (rizado PWM + ruido) */
#define OC_SAMPLES      5            /* muestras seguidas (a 10 kHz = 0.5 ms) para declarar sobrecorriente */
#define VBUS_MIN        0.0f         /* V: subvoltaje (solo si esta energizado) */
#define VBUS_MAX        75.0f        /* V: sobrevoltaje */
#define TEMP_MAX        60.0f        /* C */
#define W_FAULT         700.0f       /* rad/s = 6685 rpm; limite por encima de 6000 rpm */
#define OFFSET_MIN      1200.0f      /* cuentas: rango valido del offset de los sensores de corriente */
#define OFFSET_MAX      2900.0f      /* (con 0 A el sensor debe leer cerca de 2048) */

/* ======================= FIN DE LA CONFIGURACION ======================= */

#define SQRT3           1.7320508f
#define INV_SQRT3       0.57735027f
#define SQRT3_2         0.8660254f

/* MCPWM: 40 MHz de resolución; 2000 ticks de ciclo completo = 20 kHz. */
#define PWM_RES_HZ      40000000
#define PWM_PERIOD      (PWM_RES_HZ / F_PWM)
#define PWM_PEAK        (PWM_PERIOD / 2)

/* ADC continuo: 80 kHz totales = 16 kHz por canal (debajo del max. 83.333 kHz del S3). */
#define N_ADC           5
#define ADC_FS_HZ       80000
_Static_assert(ADC_FS_HZ <= SOC_ADC_SAMPLE_FREQ_THRES_HIGH, "ADC_FS_HZ supera el maximo permitido por ESP32-S3");
#define ADC_ATTEN       ADC_ATTEN_DB_12      /* IDF < 5.2: usa ADC_ATTEN_DB_11 */
enum { K_IA = 0, K_IB, K_VBUS, K_TEMP, K_POT };

/* ---------------- Estado global ---------------- */
typedef enum { ST_CALIB, ST_IDLE, ST_ALIGN, ST_RUN, ST_FAULT } state_t;
typedef enum { REF_READY, REF_RAMPING, REF_AT_REF, REF_STOPPING, REF_REVERSING } ref_state_t;
typedef struct {
    uint32_t seq;
    float ia, ib, ic;
    float speed, ref, iq, iq_ref, id, id_ref;
    float iq_request, vq, modulation;
} wave_sample_t;

static mcpwm_cmpr_handle_t   s_cmp[3];
static mcpwm_timer_handle_t  s_pwm_timer;
static pcnt_unit_handle_t    s_pcnt;
static adc_continuous_handle_t s_adc;
static TaskHandle_t          s_ctrl_task;
static QueueHandle_t         s_wave_queue;
static SemaphoreHandle_t     s_uart_mutex;
static volatile uint32_t     s_pwm_event_div;

static const adc_channel_t s_ch[N_ADC] = { ADC_CH_IA, ADC_CH_IB, ADC_CH_VBUS, ADC_CH_TEMP, ADC_CH_POT };
static float   s_adc_val[N_ADC] = { 2048, 2048, 0, 0, 0 };
static uint8_t s_adc_buf[256];

static volatile bool     g_cmd_start = false;
static volatile bool     g_cmd_stop  = false;
static volatile bool     g_cmd_dir   = false;
static volatile uint32_t g_state = ST_CALIB;
static volatile uint32_t g_ref_state = REF_READY;
static volatile uint32_t g_fault = 0;      /* 0 = sin falla; 1 I, 2 Vmin, 3 Vmax, 4 sobrevel., 5 temp, 6 offset de sensor invalido */
static volatile uint32_t g_overruns = 0;
static volatile uint32_t g_loop_max_us = 0;
static volatile float    g_f_ia, g_f_ib, g_f_ic;   /* corrientes en el instante de la falla */
static volatile float    g_off_a = 2048.0f, g_off_b = 2048.0f;   /* offsets de los sensores (cuentas) */

static volatile float g_sref, g_ia, g_ib, g_ic, g_speed, g_theta, g_vbus, g_temp;
static volatile float g_ia_rms, g_ib_rms, g_ic_rms;
static volatile float g_iq_cmd;
static volatile float g_id, g_id_ref, g_iq, g_iq_ref, g_modulation;
static volatile uint32_t g_wave_dropped;

/* ---------------- Utilidades ---------------- */
static inline float clampf(float x, float lo, float hi)
{
    return x < lo ? lo : (x > hi ? hi : x);
}

static uint8_t frame_crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

static inline int16_t to_i16_scaled(float value, float scale)
{
    float scaled = clampf(value * scale, -32768.0f, 32767.0f);
    return (int16_t)lrintf(scaled);
}

static inline void put_u16_le(uint8_t *dst, uint16_t value)
{
    dst[0] = (uint8_t)value;
    dst[1] = (uint8_t)(value >> 8);
}

static inline void put_i16_le(uint8_t *dst, int16_t value)
{
    put_u16_le(dst, (uint16_t)value);
}

/* Instala TX UART con ring buffer: uart_write_bytes copia la trama y retorna. */
static void telemetry_uart_init(void)
{
    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_0, 256, UART_TX_RING_BYTES, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_set_baudrate(UART_NUM_0, FOC_UART_BAUD));
}

static void uart_send_wave(const wave_sample_t *sample)
{
    uint8_t frame[UART_WAVE_FRAME_LEN] = { UART_SYNC_0, UART_SYNC_1, UART_TYPE_WAVE };
    frame[3] = (uint8_t)sample->seq;
    frame[4] = (uint8_t)(sample->seq >> 8);
    frame[5] = (uint8_t)(sample->seq >> 16);
    frame[6] = (uint8_t)(sample->seq >> 24);
    put_i16_le(&frame[7],  to_i16_scaled(sample->ia, 1000.0f)); /* mA */
    put_i16_le(&frame[9],  to_i16_scaled(sample->ib, 1000.0f));
    put_i16_le(&frame[11], to_i16_scaled(sample->ic, 1000.0f));
    put_i16_le(&frame[13], to_i16_scaled(sample->speed, 10.0f)); /* 0.1 rad/s */
    put_i16_le(&frame[15], to_i16_scaled(sample->ref, 10.0f));
    put_i16_le(&frame[17], to_i16_scaled(sample->iq, 1000.0f)); /* mA: Iq medida */
    put_i16_le(&frame[19], to_i16_scaled(sample->iq_ref, 1000.0f)); /* mA: referencia */
    put_i16_le(&frame[21], to_i16_scaled(sample->id, 1000.0f)); /* mA: Id medida */
    put_i16_le(&frame[23], to_i16_scaled(sample->id_ref, 1000.0f)); /* mA: referencia */
    put_i16_le(&frame[25], to_i16_scaled(sample->iq_request, 1000.0f)); /* mA antes del limite IQ_MAX */
    put_i16_le(&frame[27], to_i16_scaled(sample->vq, 1000.0f)); /* mV: salida del PI de corriente q */
    put_i16_le(&frame[29], to_i16_scaled(sample->modulation, 1000.0f)); /* indice de modulacion, 0..1 */
    frame[31] = frame_crc8(frame, UART_WAVE_FRAME_LEN - 1);
    if (xSemaphoreTake(s_uart_mutex, portMAX_DELAY) == pdTRUE) {
        (void)uart_write_bytes(UART_NUM_0, frame, sizeof(frame));
        xSemaphoreGive(s_uart_mutex);
    }
}

static void uart_send_status(void)
{
    uint8_t frame[UART_STATUS_FRAME_LEN] = { UART_SYNC_0, UART_SYNC_1, UART_TYPE_STATUS };
    uint16_t vbus_dV = (uint16_t)clampf(g_vbus * 10.0f, 0.0f, 65535.0f);
    put_u16_le(&frame[3], vbus_dV);
    put_i16_le(&frame[5], to_i16_scaled(g_temp, 10.0f)); /* 0.1 C */
    frame[7] = (uint8_t)g_fault;
    put_i16_le(&frame[8],  to_i16_scaled(g_ia_rms, 1000.0f)); /* mA RMS */
    put_i16_le(&frame[10], to_i16_scaled(g_ib_rms, 1000.0f));
    put_i16_le(&frame[12], to_i16_scaled(g_ic_rms, 1000.0f));
    frame[14] = (uint8_t)g_state;
    frame[15] = (uint8_t)g_ref_state;
    put_i16_le(&frame[16], to_i16_scaled(g_iq_cmd, 1000.0f));
    frame[18] = (uint8_t)g_wave_dropped;
    frame[19] = (uint8_t)(g_wave_dropped >> 8);
    frame[20] = (uint8_t)(g_wave_dropped >> 16);
    frame[21] = (uint8_t)(g_wave_dropped >> 24);
    frame[22] = frame_crc8(frame, UART_STATUS_FRAME_LEN - 1);
    if (xSemaphoreTake(s_uart_mutex, portMAX_DELAY) == pdTRUE) {
        (void)uart_write_bytes(UART_NUM_0, frame, sizeof(frame));
        xSemaphoreGive(s_uart_mutex);
    }
}

typedef struct { float kp, ki, integ; } pi_t;

static inline float pi_run(pi_t *p, float err, float ts, float lo, float hi)
{
    p->integ += p->ki * ts * err;
    p->integ  = clampf(p->integ, lo, hi);      /* anti-windup por limitacion del integrador */
    return clampf(p->kp * err + p->integ, lo, hi);
}

static inline void pi_reset(pi_t *p) { p->integ = 0.0f; }

/* ---------------- Observador de velocidad (PLL sobre la cuenta del encoder) ---------------- */
#define CNT_PER_RAD   ((float)CPR / (2.0f * PI_F))
#define RAD_PER_CNT   ((2.0f * PI_F) / (float)CPR)
/* Mayor salto de cuentas creible en un tick de 10 kHz (a W_FAULT, con 50 % de margen). */
#define OBS_MAX_DCNT  ((int32_t)((float)CPR * W_FAULT * TS_I / (2.0f * PI_F) * 1.5f) + 2)

typedef struct {
    int32_t base;    /* cuenta de referencia del estimador (evita perder precision en float) */
    float   th;      /* posicion estimada respecto de base [cuentas] */
    float   w;       /* velocidad estimada [rad/s mecanicos] */
    int32_t prev;    /* ultima cuenta aceptada (deteccion de saltos imposibles) */
    uint8_t bad;     /* lecturas dudosas consecutivas */
} speed_obs_t;

static inline void speed_obs_reset(speed_obs_t *o, int32_t cnt, float w)
{
    o->base = cnt; o->th = 0.0f; o->w = w; o->prev = cnt; o->bad = 0;
}

/* Llamar UNA vez por tick de 10 kHz con la cuenta acumulada del PCNT. */
static inline void speed_obs_update(speed_obs_t *o, int32_t cnt)
{
    int32_t d = cnt - o->prev;
    float e;
    if (d > OBS_MAX_DCNT || d < -OBS_MAX_DCNT) {
        /* Salto imposible. Una lectura aislada se ignora: el estimador avanza solo con su velocidad
           (e = 0). Si el salto persiste 3 ticks, el contador cambio de verdad: se re-engancha. */
        if (++o->bad >= 3) {
            o->base = cnt; o->th = 0.0f; o->prev = cnt; o->bad = 0;
            return;
        }
        e = 0.0f;
    } else {
        o->bad = 0;
        o->prev = cnt;
        e = (float)(cnt - o->base) - o->th;                        /* error de posicion [cuentas] */
    }
    o->th += TS_I * (o->w * CNT_PER_RAD + SPEED_OBS_L1 * e);
    o->w  += TS_I * (SPEED_OBS_L2 * RAD_PER_CNT * e);
    int32_t whole = (int32_t)o->th;                                /* re-base para mantener th pequeno */
    if (whole > 256 || whole < -256) { o->base += whole; o->th -= (float)whole; }
}

/* ---------------- Temperatura (NTC, ecuacion Beta) ---------------- */
static float ntc_temp_c(float counts)
{
    static float t_f = 25.0f;                         /* filtro pasa-bajas: la temperatura es lenta */
    float v = counts / 4095.0f * ADC_VFS_V;
    v = clampf(v, 0.01f, NTC_VCC - 0.01f);            /* evita dividir entre 0 */
    float rntc = NTC_R7 * (NTC_VCC - v) / v - NTC_R6;
    if (rntc < 1.0f) rntc = 1.0f;
    float t = 1.0f / (1.0f / NTC_T0_K + logf(rntc / NTC_R0) / NTC_BETA) - 273.15f;
    t_f += 0.001f * (t - t_f);                        /* ~0.1 s a 10 kHz */
    return t_f;
}

/* ---------------- Driver / PWM ---------------- */
static void drv_enable(bool en)
{
#if PIN_DRV_EN >= 0
    gpio_set_level(PIN_DRV_EN, en ? 1 : 0);
#else
    (void)en;
#endif
}

static inline void set_duty(float da, float db, float dc)
{
    float d[3] = { da, db, dc };
    for (int i = 0; i < 3; i++) {
        uint32_t ticks = (uint32_t)((1.0f - clampf(d[i], 0.0f, 1.0f)) * PWM_PEAK);
        mcpwm_comparator_set_compare_value(s_cmp[i], ticks);
    }
}

static bool IRAM_ATTR on_pwm_full(mcpwm_timer_handle_t timer,
                                 const mcpwm_timer_event_data_t *edata,
                                 void *user_ctx)
{
    (void)timer; (void)edata; (void)user_ctx;
    if (++s_pwm_event_div < (F_PWM / F_CTRL)) return false;
    s_pwm_event_div = 0;
    BaseType_t woke = pdFALSE;
    vTaskNotifyGiveFromISR(s_ctrl_task, &woke);
    return woke == pdTRUE;
}

static void pwm_init(void)
{
    mcpwm_timer_config_t tcfg = {
        .group_id      = 0,
        .clk_src       = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = PWM_RES_HZ,
        .count_mode    = MCPWM_TIMER_COUNT_MODE_UP_DOWN,
        .period_ticks  = PWM_PERIOD,
    };
    ESP_ERROR_CHECK(mcpwm_new_timer(&tcfg, &s_pwm_timer));

    const int pins[3] = { PIN_PWM_A, PIN_PWM_B, PIN_PWM_C };
    mcpwm_oper_handle_t oper[3];
    mcpwm_gen_handle_t  gen[3];

    for (int i = 0; i < 3; i++) {
        mcpwm_operator_config_t ocfg = { .group_id = 0 };
        ESP_ERROR_CHECK(mcpwm_new_operator(&ocfg, &oper[i]));
        ESP_ERROR_CHECK(mcpwm_operator_connect_timer(oper[i], s_pwm_timer));

        mcpwm_comparator_config_t ccfg = { .flags.update_cmp_on_tez = true };
        ESP_ERROR_CHECK(mcpwm_new_comparator(oper[i], &ccfg, &s_cmp[i]));

        mcpwm_generator_config_t gcfg = { .gen_gpio_num = pins[i] };
        ESP_ERROR_CHECK(mcpwm_new_generator(oper[i], &gcfg, &gen[i]));

        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_timer_event(gen[i],
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_LOW)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, s_cmp[i], MCPWM_GEN_ACTION_HIGH)));
        ESP_ERROR_CHECK(mcpwm_generator_set_action_on_compare_event(gen[i],
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_DOWN, s_cmp[i], MCPWM_GEN_ACTION_LOW)));

        ESP_ERROR_CHECK(mcpwm_comparator_set_compare_value(s_cmp[i], 0));
    }

    mcpwm_timer_event_callbacks_t callbacks = { .on_full = on_pwm_full };
    ESP_ERROR_CHECK(mcpwm_timer_register_event_callbacks(s_pwm_timer, &callbacks, NULL));
    ESP_ERROR_CHECK(mcpwm_timer_enable(s_pwm_timer));
}

/* ---------------- Encoder (PCNT, cuadratura x4) ---------------- */
static void encoder_init(void)
{
    pcnt_unit_config_t ucfg = {
        .low_limit  = -30000,
        .high_limit = 30000,
        .flags.accum_count = true,       /* acumula el desbordamiento: cuenta de 32 bits */
    };
    ESP_ERROR_CHECK(pcnt_new_unit(&ucfg, &s_pcnt));

    pcnt_glitch_filter_config_t fcfg = { .max_glitch_ns = ENC_GLITCH_FILTER_NS };
    ESP_ERROR_CHECK(pcnt_unit_set_glitch_filter(s_pcnt, &fcfg));

    pcnt_channel_handle_t ch_a, ch_b;
    pcnt_chan_config_t ca = { .edge_gpio_num = PIN_ENC_A, .level_gpio_num = PIN_ENC_B };
    pcnt_chan_config_t cb = { .edge_gpio_num = PIN_ENC_B, .level_gpio_num = PIN_ENC_A };
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt, &ca, &ch_a));
    ESP_ERROR_CHECK(pcnt_new_channel(s_pcnt, &cb, &ch_b));

    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_a, PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_a, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));
    ESP_ERROR_CHECK(pcnt_channel_set_edge_action(ch_b, PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE));
    ESP_ERROR_CHECK(pcnt_channel_set_level_action(ch_b, PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE));

    ESP_ERROR_CHECK(pcnt_unit_enable(s_pcnt));
    ESP_ERROR_CHECK(pcnt_unit_clear_count(s_pcnt));
    ESP_ERROR_CHECK(pcnt_unit_start(s_pcnt));
}

/* ---------------- ADC continuo ---------------- */
static void adc_init(void)
{
    adc_continuous_handle_cfg_t hcfg = {
        .max_store_buf_size = 1024,
        .conv_frame_size    = 40,
    };
    ESP_ERROR_CHECK(adc_continuous_new_handle(&hcfg, &s_adc));

    adc_digi_pattern_config_t pat[N_ADC];
    memset(pat, 0, sizeof(pat));
    for (int i = 0; i < N_ADC; i++) {
        pat[i].atten     = ADC_ATTEN;
        pat[i].channel   = s_ch[i];
        pat[i].unit      = ADC_UNIT_1;
        pat[i].bit_width = ADC_BITWIDTH_12;
    }
    adc_continuous_config_t dcfg = {
        .pattern_num    = N_ADC,
        .adc_pattern    = pat,
        .sample_freq_hz = ADC_FS_HZ,
        .conv_mode      = ADC_CONV_SINGLE_UNIT_1,
        .format         = ADC_DIGI_OUTPUT_FORMAT_TYPE2,
    };
    ESP_ERROR_CHECK(adc_continuous_config(s_adc, &dcfg));
}

/* Promedia las muestras DMA disponibles desde la iteracion anterior. */
static void adc_drain(void)
{
    uint32_t len = 0;
    if (adc_continuous_read(s_adc, s_adc_buf, sizeof(s_adc_buf), &len, 0) != ESP_OK || len == 0) return;
    uint32_t sum[N_ADC] = {0}, cnt[N_ADC] = {0};
    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
        adc_digi_output_data_t *p = (adc_digi_output_data_t *)&s_adc_buf[i];
        uint32_t ch = p->type2.channel;
        uint32_t d  = p->type2.data;
        for (int k = 0; k < N_ADC; k++) {
            if (ch == (uint32_t)s_ch[k]) { sum[k] += d; cnt[k]++; break; }
        }
    }
    for (int k = 0; k < N_ADC; k++) {
        if (cnt[k]) s_adc_val[k] = (float)sum[k] / (float)cnt[k];
    }
}

/* ---------------- Falla ---------------- */
static void latch_fault(state_t *st, uint32_t code)
{
    g_fault = code;
    *st = ST_FAULT;
    set_duty(0, 0, 0);
    drv_enable(false);
}

/* ---------------- Tarea de control (nucleo 1, maxima prioridad) ---------------- */
static void control_task(void *arg)
{
    pi_t pi_id = { PI_ID_KP, PI_ID_KI, 0 };
    pi_t pi_iq = { PI_IQ_KP, PI_IQ_KI, 0 };
    pi_t pi_w  = { PI_SPEED_KP, PI_SPEED_KI, 0 };

    state_t  st = ST_CALIB;
    uint32_t calib_n = 0, align_n = 0, spd_div = 0, diag_n = 0, oc_n = 0;
    uint32_t wave_div = 0, wave_seq = 0;
    double   acc_a = 0, acc_b = 0;
    double   rms_sum_a2 = 0, rms_sum_b2 = 0, rms_sum_c2 = 0;
    uint32_t rms_n = 0;
    float    off_a = 2048.0f, off_b = 2048.0f;
    int32_t  count_align = 0;
    speed_obs_t obs;
    float    w_f = 0, spd_ref = 0, spd_tgt = 0, iq_cmd = 0, iq_request = 0;
    float    speed_d_prev = 0.0f, speed_d_filt = 0.0f;
    float    pot_target = 0.0f;
    uint32_t at_ref_n = 0, lost_ref_n = 0;
    bool     start_after_calib = false;              /* true: la calibracion se pidio al presionar Start */
    float    dir_sign = 1.0f;                        /* +1 / -1: sentido de giro (boton B_dir) */
    ref_state_t ref_state = REF_READY;
    bool     test_profile_pending = false;
    bool     test_profile_active = false;
    int64_t  test_profile_start_us = 0;

    const uint32_t CALIB_WARMUP = F_CTRL / 20;       /* 50 ms */
    const uint32_t CALIB_ITERS  = F_CTRL / 5;        /* 200 ms de promedio */
    const uint32_t ALIGN_ITERS  = (uint32_t)((uint64_t)F_CTRL * ALIGN_TIME_MS / 1000);
    const float    POT_ALPHA   = (2.0f * PI_F * POT_FILTER_HZ * TS_W) /
                                  (1.0f + 2.0f * PI_F * POT_FILTER_HZ * TS_W);
    const float    SPEED_CTRL_ALPHA = (2.0f * PI_F * SPEED_CTRL_FILTER_HZ * TS_W) /
                                       (1.0f + 2.0f * PI_F * SPEED_CTRL_FILTER_HZ * TS_W);
    set_duty(0, 0, 0);
    drv_enable(false);
    s_ctrl_task = xTaskGetCurrentTaskHandle();
    s_pwm_event_div = 0;
    {
        int c0 = 0;
        pcnt_unit_get_count(s_pcnt, &c0);
        speed_obs_reset(&obs, c0, 0.0f);
    }
    /* El ADC continuo arranca inmediatamente antes del PWM; el FOC lee el DMA desde el pico PWM. */
    ESP_ERROR_CHECK(adc_continuous_start(s_adc));
    ESP_ERROR_CHECK(mcpwm_timer_start_stop(s_pwm_timer, MCPWM_TIMER_START_NO_STOP));

    for (;;) {
        uint32_t n = ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t0 = esp_timer_get_time();
        float vq_sample = 0.0f, modulation_sample = 0.0f;
        if (n > 1) g_overruns += (n - 1);

        /* ---------- Medidas ---------- */
        adc_drain();
        int cnt = 0;
        pcnt_unit_get_count(s_pcnt, &cnt);
        speed_obs_update(&obs, cnt);              /* PLL de velocidad a 10 kHz */

        float ia = I_SIGN_A * (s_adc_val[K_IA] - off_a) * I_PER_COUNT_A * I_GAIN_A;
        float ib = I_SIGN_B * (s_adc_val[K_IB] - off_b) * I_PER_COUNT_B * I_GAIN_B;
        float ic = -ia - ib;
        float vbus = s_adc_val[K_VBUS] * VBUS_PER_COUNT;
        float temp = ntc_temp_c(s_adc_val[K_TEMP]);

        /* RMS por fase calculado en el lazo rápido (10 kHz), no en la telemetría de 50 Hz. */
        rms_sum_a2 += (double)ia * ia;
        rms_sum_b2 += (double)ib * ib;
        rms_sum_c2 += (double)ic * ic;
        if (++rms_n >= (F_CTRL / 10)) {           /* ventana de 100 ms */
            double inv_n = 1.0 / (double)rms_n;
            g_ia_rms = sqrtf((float)(rms_sum_a2 * inv_n));
            g_ib_rms = sqrtf((float)(rms_sum_b2 * inv_n));
            g_ic_rms = sqrtf((float)(rms_sum_c2 * inv_n));
            rms_sum_a2 = rms_sum_b2 = rms_sum_c2 = 0.0;
            rms_n = 0;
        }

        float id_meas = 0.0f, id_ref_sample = 0.0f;
        float iq_meas = 0.0f, iq_ref_sample = 0.0f;

        /* ---------- Angulo electrico filtrado/interpolado por el PLL del encoder ----------
         * Se usa la posicion estimada (base + th) en lugar de la cuenta PCNT cruda.
         * El modulo se calcula en entero para evitar perdida de precision tras muchas vueltas. */
        int64_t rel_base = (int64_t)obs.base - (int64_t)count_align;
        int64_t ce_base  = (rel_base * (int64_t)PP) % (int64_t)CPR;
        float ce_f = (float)ce_base + obs.th * (float)PP;
        ce_f = fmodf(ce_f, (float)CPR);
        if (ce_f < 0.0f) ce_f += (float)CPR;
        float th = (2.0f * PI_F / CPR) * ce_f;
        if (st == ST_ALIGN) th = 0.0f;
        float s = sinf(th), c = cosf(th);

        /* ---------- Velocidad y lazo de velocidad (1 kHz) ---------- */
        if (++spd_div >= SPD_DIV) {
            spd_div = 0;
            /* Filtrado pasa-bajas a 50 Hz después del PLL a 150 Hz; w_f alimenta
               el PI de velocidad, la lógica de referencia y la telemetría. */
            w_f += SPEED_CTRL_ALPHA * (obs.w - w_f);

            float pot_raw = clampf(s_adc_val[K_POT] / POT_MAX_COUNTS, 0.0f, 1.0f) * SPEED_MAX_RADS;
            pot_target += POT_ALPHA * (pot_raw - pot_target);
            remote_command_t remote_command = {0};
            bool have_remote_command = remote_control_take_command(&remote_command);
            bool remote_start_event = have_remote_command && remote_command.type == REMOTE_CMD_START;
            bool remote_stop_event = have_remote_command && remote_command.type == REMOTE_CMD_STOP;
            bool stop_event = g_cmd_stop || remote_stop_event; g_cmd_stop = false;
            bool start_event = g_cmd_start || remote_start_event; g_cmd_start = false;
            if (stop_event) start_event = false; /* STOP remoto/local tiene prioridad */
            bool dir_event = g_cmd_dir; g_cmd_dir = false;
            bool remote_start_accepted = false;

            if (st == ST_FAULT && stop_event) {
                g_fault = 0; iq_cmd = 0; iq_request = 0; spd_ref = 0;
                pi_reset(&pi_id); pi_reset(&pi_iq); pi_reset(&pi_w);
                speed_d_prev = w_f; speed_d_filt = 0.0f;
                set_duty(0.5f, 0.5f, 0.5f); drv_enable(true);
                st = ST_IDLE; ref_state = REF_READY;
            } else if (st == ST_IDLE && start_event && !ota_update_requested() &&
                       !cloud_logger_busy() &&
                       vbus >= VBUS_MIN &&
                       (TEST_PROFILE_ENABLE || pot_target > SPEED_ZERO_TARGET_RADS)) {
                pi_reset(&pi_id); pi_reset(&pi_iq); pi_reset(&pi_w);
                speed_d_prev = w_f; speed_d_filt = 0.0f;
                align_n = 0; iq_cmd = 0; iq_request = 0; spd_ref = 0;
                calib_n = 0; acc_a = 0; acc_b = 0; start_after_calib = true;
                test_profile_pending = (TEST_PROFILE_ENABLE != 0);
                test_profile_active = false;
                ref_state = REF_RAMPING; st = ST_CALIB;
                remote_start_accepted = remote_start_event;
            } else if ((st == ST_RUN || st == ST_ALIGN) && stop_event) {
                test_profile_pending = false;
                test_profile_active = false;
                if (st == ST_RUN) ref_state = REF_STOPPING;
                else {
                    set_duty(0.5f, 0.5f, 0.5f); drv_enable(false);
                    st = ST_IDLE; ref_state = REF_READY;
                }
            } else if (dir_event) {
                if (st == ST_RUN && ref_state != REF_READY) ref_state = REF_REVERSING;
                else dir_sign = -dir_sign;
            }
            if (remote_start_event)
                remote_control_start_result(remote_command.id, remote_start_accepted);

            /* A velocidad cero no se mantiene el FOC activo: evita que el ruido del encoder
               genere torque alternante y movimiento del rotor. */
            if (st == ST_RUN && !test_profile_active && pot_target <= SPEED_ZERO_TARGET_RADS &&
                ref_state != REF_STOPPING) {
                ref_state = REF_STOPPING;
            }

            float up_step = SPEED_RAMP * TS_W;
            float down_step = SPEED_RAMP_DOWN * TS_W;
            if (st == ST_FAULT) {
                test_profile_pending = false;
                test_profile_active = false;
            }

            if (test_profile_active && st == ST_RUN) {
                uint32_t elapsed_ms = (uint32_t)((esp_timer_get_time() - test_profile_start_us) / 1000);
                float profile_target = dir_sign * TEST_PROFILE_TARGET_RADS;
                const uint32_t hold_end_ms = TEST_PROFILE_RAMP_UP_MS + TEST_PROFILE_HOLD_MS;

                if (elapsed_ms < TEST_PROFILE_RAMP_UP_MS) {
                    spd_ref = profile_target * ((float)elapsed_ms / (float)TEST_PROFILE_RAMP_UP_MS);
                    ref_state = REF_RAMPING;
                    at_ref_n = lost_ref_n = 0;
                } else if (elapsed_ms < hold_end_ms) {
                    spd_ref = profile_target;
                    float tol_in = fmaxf(SPEED_AT_TOL_IN_MIN,
                                         fabsf(profile_target) * SPEED_AT_TOL_IN_FRAC);
                    float tol_out = fmaxf(SPEED_AT_TOL_OUT_MIN,
                                          fabsf(profile_target) * SPEED_AT_TOL_OUT_FRAC);
                    if (ref_state == REF_AT_REF) {
                        if (fabsf(w_f - profile_target) > tol_out) {
                            if (++lost_ref_n >= (F_SPD * SPEED_LOST_DWELL_MS / 1000)) {
                                ref_state = REF_RAMPING;
                                at_ref_n = lost_ref_n = 0;
                            }
                        } else {
                            lost_ref_n = 0;
                        }
                    } else if (fabsf(w_f - profile_target) <= tol_in) {
                        if (++at_ref_n >= (F_SPD * SPEED_AT_DWELL_MS / 1000)) {
                            ref_state = REF_AT_REF;
                            at_ref_n = lost_ref_n = 0;
                        }
                    } else {
                        at_ref_n = 0;
                        ref_state = REF_RAMPING;
                    }
                } else if (elapsed_ms < TEST_PROFILE_DURATION_MS) {
                    uint32_t down_elapsed_ms = elapsed_ms - hold_end_ms;
                    float remaining = 1.0f - (float)down_elapsed_ms / (float)TEST_PROFILE_RAMP_DOWN_MS;
                    spd_ref = profile_target * clampf(remaining, 0.0f, 1.0f);
                    ref_state = REF_STOPPING;
                    at_ref_n = lost_ref_n = 0;
                } else {
                    spd_ref = 0.0f;
                    iq_cmd = iq_request = 0.0f;
                    pi_reset(&pi_id); pi_reset(&pi_iq); pi_reset(&pi_w);
                    speed_d_prev = w_f; speed_d_filt = 0.0f;
                    set_duty(0.5f, 0.5f, 0.5f);
                    drv_enable(false);
                    st = ST_IDLE;
                    ref_state = REF_READY;
                    test_profile_active = false;
                }
            } else switch (ref_state) {
            case REF_READY: spd_ref = 0.0f; break;
            case REF_RAMPING:
                if (st == ST_RUN) {
                    float target = dir_sign * pot_target;
                    float step = fabsf(target) >= fabsf(spd_ref) ? up_step : down_step;
                    spd_ref += clampf(target - spd_ref, -step, step);
                    float tol_in = fmaxf(SPEED_AT_TOL_IN_MIN,
                                         fabsf(target) * SPEED_AT_TOL_IN_FRAC);
                    if (fabsf(spd_ref - target) <= SPEED_TOL_IN &&
                        fabsf(w_f - target) <= tol_in) {
                        if (++at_ref_n >= (F_SPD * SPEED_AT_DWELL_MS / 1000)) {
                            ref_state = REF_AT_REF;
                            at_ref_n = 0;
                            lost_ref_n = 0;
                        }
                    } else {
                        at_ref_n = 0;
                    }
                }
                break;
            case REF_AT_REF:
                if (fabsf(spd_ref - dir_sign * pot_target) > SPEED_TOL_OUT) {
                    ref_state = REF_RAMPING;
                    at_ref_n = lost_ref_n = 0;
                } else {
                    float target = dir_sign * pot_target;
                    float tol_out = fmaxf(SPEED_AT_TOL_OUT_MIN,
                                          fabsf(target) * SPEED_AT_TOL_OUT_FRAC);
                    if (fabsf(w_f - target) > tol_out) {
                        if (++lost_ref_n >= (F_SPD * SPEED_LOST_DWELL_MS / 1000)) {
                            ref_state = REF_RAMPING;
                            at_ref_n = lost_ref_n = 0;
                        }
                    } else {
                        lost_ref_n = 0;
                    }
                }
                break;
            case REF_STOPPING:
                at_ref_n = lost_ref_n = 0;
                spd_ref += clampf(-spd_ref, -down_step, down_step);
                if (fabsf(spd_ref) <= 0.001f) {
                    spd_ref = 0; iq_cmd = 0; iq_request = 0; pi_reset(&pi_id); pi_reset(&pi_iq); pi_reset(&pi_w);
                    speed_d_prev = w_f; speed_d_filt = 0.0f;
                    set_duty(0.5f, 0.5f, 0.5f); drv_enable(false); st = ST_IDLE; ref_state = REF_READY;
                }
                break;
            case REF_REVERSING:
                at_ref_n = lost_ref_n = 0;
                spd_ref += clampf(-spd_ref, -down_step, down_step);
                if (fabsf(spd_ref) <= 0.001f) { spd_ref = 0; dir_sign = -dir_sign; ref_state = REF_RAMPING; }
                break;
            }

            if (st == ST_RUN) {
#if USE_SPEED_LOOP
                float speed_error = spd_ref - w_f;
                /* D filtrada sobre la medicion para no generar golpe al cambiar la referencia.
                   Backward Euler: D[k]=(Kd*(w[k]-w[k-1])+Tf*D[k-1])/(Tf+Ts). */
                speed_d_filt = (PI_SPEED_KD * (w_f - speed_d_prev) +
                                PI_SPEED_TF * speed_d_filt) / (PI_SPEED_TF + TS_W);
                speed_d_prev = w_f;
                pi_w.integ += pi_w.ki * TS_W * speed_error;
                pi_w.integ = clampf(pi_w.integ, -IQ_MAX, IQ_MAX);
                iq_request = pi_w.kp * speed_error + pi_w.integ - speed_d_filt;
                iq_cmd = clampf(iq_request, -IQ_MAX, IQ_MAX);
                /* Anti-windup por back-calculation: si iq satura, el integrador se descarga hacia
                   lo que realmente se aplica (antes se quedaba pegado en +-IQ_MAX). */
                pi_w.integ += PI_SPEED_AW_KB * (iq_cmd - iq_request) * TS_W;
                pi_w.integ = clampf(pi_w.integ, -IQ_MAX, IQ_MAX);
#if SPEED_BRAKE_EN
                {
                    /* Freno activo: si la velocidad se pasa de la referencia por mas de MARGIN
                       (carga que se suelta), fuerza iq contraria proporcional al exceso. */
                    float dir  = (spd_ref >= 0.0f) ? 1.0f : -1.0f;
                    float over = dir * (w_f - spd_ref) - SPEED_BRAKE_MARGIN;
                    if (over > 0.0f) {
                        float ibrk = fminf(SPEED_BRAKE_KP * over, SPEED_BRAKE_IMAX);
                        if (dir > 0.0f) {
                            iq_cmd = fminf(iq_cmd, -ibrk);
                            pi_w.integ = fminf(pi_w.integ, fmaxf(iq_cmd, 0.0f));   /* no acumula mientras frena */
                        } else {
                            iq_cmd = fmaxf(iq_cmd, ibrk);
                            pi_w.integ = fmaxf(pi_w.integ, fminf(iq_cmd, 0.0f));
                        }
                    }
                }
#endif
#else
                float stp = IQ_RAMP * TS_W;
                iq_cmd += clampf((spd_ref < 0 ? -1.0f : 1.0f) * TEST_IQ_REF - iq_cmd, -stp, stp);
                iq_request = iq_cmd;
#endif
            }
            spd_tgt = spd_ref;
        }

        /* ---------- Protecciones ---------- */
        if (st != ST_CALIB && st != ST_FAULT) {
            bool energized = (st == ST_ALIGN || st == ST_RUN);
            /* Sobrecorriente solo con el motor energizado: en reposo el vector de voltaje es cero
               y un offset mal calibrado daria una falla falsa */
            bool over = energized && (fabsf(ia) > I_FAULT || fabsf(ib) > I_FAULT || fabsf(ic) > I_FAULT);
            oc_n = over ? oc_n + 1 : 0;
            if (oc_n >= OC_SAMPLES) {
                g_f_ia = ia; g_f_ib = ib; g_f_ic = ic;
                latch_fault(&st, 1);
            }
            else if (vbus > VBUS_MAX)                                             latch_fault(&st, 3);
            else if (energized && vbus < VBUS_MIN)                                  latch_fault(&st, 2);
            else if (temp > TEMP_MAX)                                               latch_fault(&st, 5);
            else if (st == ST_RUN && fabsf(w_f) > W_FAULT)                          latch_fault(&st, 4);
        }

        /* ---------- Comandos de los botones ---------- */
        /* ---------- Maquina de estados ---------- */
        switch (st) {
        case ST_CALIB:
            /* Driver apagado: la corriente real es cero, asi se mide el offset de los sensores */
            calib_n++;
            if (calib_n > CALIB_WARMUP) {
                acc_a += s_adc_val[K_IA];
                acc_b += s_adc_val[K_IB];
            }
            if (calib_n >= CALIB_WARMUP + CALIB_ITERS) {
                float na = (float)(acc_a / CALIB_ITERS);
                float nb = (float)(acc_b / CALIB_ITERS);
                bool  ok = (na >= OFFSET_MIN && na <= OFFSET_MAX && nb >= OFFSET_MIN && nb <= OFFSET_MAX);
                if (ok) { off_a = na; off_b = nb; }
                speed_obs_reset(&obs, cnt, obs.w);
                drv_enable(true);
                set_duty(0.5f, 0.5f, 0.5f);
                if (start_after_calib) {
                    start_after_calib = false;
                    if (ok) st = ST_ALIGN;
                    else    latch_fault(&st, 6);    /* sensor sin alimentar o canal mal conectado */
                } else {
                    st = ST_IDLE;
                }
            }
            break;

        case ST_IDLE:
            set_duty(0.5f, 0.5f, 0.5f);       /* vector de voltaje cero */
            /* Con voltaje cero y el rotor detenido la corriente real es 0: el offset se sigue despacio.
               Asi se corrige solo si el sensor se energiza despues de arrancar el ESP32. */
            if (fabsf(w_f) < 5.0f) {
                float a = s_adc_val[K_IA], b = s_adc_val[K_IB];
                if (a >= OFFSET_MIN && a <= OFFSET_MAX) off_a += 0.001f * (a - off_a);
                if (b >= OFFSET_MIN && b <= OFFSET_MAX) off_b += 0.001f * (b - off_b);
            }
            break;

        case ST_FAULT:
            set_duty(0, 0, 0);
            break;

        case ST_ALIGN:
        case ST_RUN: {
            float id_ref, iq_ref;
            if (st == ST_ALIGN) {
                id_ref = I_ALIGN; iq_ref = 0.0f;
                if (++align_n >= ALIGN_ITERS) {
                    count_align = cnt;          /* el rotor quedo alineado con el eje d */
                    speed_obs_reset(&obs, cnt, 0.0f);
                    w_f = 0; spd_ref = 0; iq_cmd = 0;
                    pi_reset(&pi_id); pi_reset(&pi_iq); pi_reset(&pi_w);
                    speed_d_prev = 0.0f; speed_d_filt = 0.0f;
                    st = ST_RUN;
                    if (test_profile_pending) {
                        test_profile_pending = false;
                        test_profile_active = true;
                        test_profile_start_us = esp_timer_get_time();
                    }
                }
            } else {
                id_ref = 0.0f; iq_ref = iq_cmd;
            }
            id_ref_sample = id_ref;
            iq_ref_sample = iq_ref;

            /* Clarke (amplitud invariante) y Park */
            float al = ia;
            float be = (ia + 2.0f * ib) * INV_SQRT3;
            float id =  al * c + be * s;
            float iq = -al * s + be * c;
            id_meas = id;
            iq_meas = iq;

            /* PI de corriente con limite de voltaje (prioridad a vd, luego vq) */
            float vmax = vbus * INV_SQRT3 * 0.95f;
            float vd  = pi_run(&pi_id, id_ref - id, TS_I, -vmax, vmax);
            float vqm = sqrtf(fmaxf(vmax * vmax - vd * vd, 0.0f));
            float vq  = pi_run(&pi_iq, iq_ref - iq, TS_I, -vqm, vqm);
            vq_sample = vq;
            modulation_sample = clampf(sqrtf(vd * vd + vq * vq) / fmaxf(vmax, 0.001f), 0.0f, 1.0f);

            /* Park inversa e inversa de Clarke */
            float v_al = vd * c - vq * s;
            float v_be = vd * s + vq * c;
            float va = v_al;
            float vb = -0.5f * v_al + SQRT3_2 * v_be;
            float vc = -0.5f * v_al - SQRT3_2 * v_be;

            /* Inyeccion de modo comun (equivale a SVPWM) y conversion a duty */
            float vmx = fmaxf(va, fmaxf(vb, vc));
            float vmn = fminf(va, fminf(vb, vc));
            float v0  = -0.5f * (vmx + vmn);
            float vdc = fmaxf(vbus, 1.0f);
            set_duty(0.5f + (va + v0) / vdc,
                     0.5f + (vb + v0) / vdc,
                     0.5f + (vc + v0) / vdc);
            break;
        }
        }

        /* ---------- Variables para telemetria ---------- */
        g_state = (uint32_t)st;
        g_ref_state = (uint32_t)ref_state;
        ota_update_set_motor_safe(st == ST_IDLE && fabsf(w_f) < 5.0f);
        if (st == ST_IDLE && fabsf(w_f) < 5.0f) ota_update_mark_boot_ok();
        g_off_a = off_a; g_off_b = off_b;
        g_sref = spd_tgt; g_ia = ia; g_ib = ib; g_ic = ic;
        g_speed = w_f; g_theta = th; g_vbus = vbus; g_temp = temp;
        g_iq_cmd = iq_cmd;
        g_id = id_meas; g_id_ref = id_ref_sample;
        g_iq = iq_meas; g_iq_ref = iq_ref_sample;
        g_modulation = modulation_sample;

        /* Cada quinto tick FOC (10 kHz) encola una muestra (2 kHz); nunca espera UART. */
        if (++wave_div >= (F_CTRL / WAVE_TELEM_HZ)) {
            wave_div = 0;
            wave_sample_t sample = {
                .seq = wave_seq++, .ia = ia, .ib = ib, .ic = ic,
                .speed = w_f, .ref = spd_tgt, .iq = iq_meas, .iq_ref = iq_ref_sample,
                .id = id_meas, .id_ref = id_ref_sample,
                .iq_request = (st == ST_RUN) ? iq_request : 0.0f,
                .vq = vq_sample, .modulation = modulation_sample,
            };
            if (xQueueSend(s_wave_queue, &sample, 0) != pdTRUE) ++g_wave_dropped;
        }

        uint32_t dt = (uint32_t)(esp_timer_get_time() - t0);
        if (dt > g_loop_max_us) g_loop_max_us = dt;
        (void)diag_n;
    }
}

/* ---------------- LEDs de estado ---------------- */
static void leds_set(bool g, bool y, bool r)
{
    gpio_set_level(PIN_LED_G, g ? LED_ON_LEVEL : !LED_ON_LEVEL);
    gpio_set_level(PIN_LED_Y, y ? LED_ON_LEVEL : !LED_ON_LEVEL);
    gpio_set_level(PIN_LED_R, r ? LED_ON_LEVEL : !LED_ON_LEVEL);
}

/* ---------------- Tarea de telemetria, botones y LEDs (nucleo 0) ---------------- */
static void waveform_tx_task(void *arg)
{
    (void)arg;
    wave_sample_t sample;
    for (;;) {
        if (xQueueReceive(s_wave_queue, &sample, portMAX_DELAY) == pdTRUE)
            uart_send_wave(&sample);
    }
}

static void telemetry_task(void *arg)
{
    TickType_t last = xTaskGetTickCount();
    int start_prev = 1, stop_prev = 1, dir_prev = 1;
    uint32_t n = 0;

    for (;;) {
        vTaskDelayUntil(&last, pdMS_TO_TICKS(20));

        /* Botones (activos en bajo), deteccion de flanco cada 20 ms = antirrebote simple */
        int s1 = gpio_get_level(PIN_BTN_START);
        int s2 = gpio_get_level(PIN_BTN_STOP);
        int s3 = gpio_get_level(PIN_BTN_DIR);
        if (start_prev == 1 && s1 == 0) g_cmd_start = true;
        if (stop_prev  == 1 && s2 == 0) g_cmd_stop  = true;
        if (dir_prev   == 1 && s3 == 0) g_cmd_dir   = true;
        start_prev = s1; stop_prev = s2; dir_prev = s3;

        /* LED_G listo, LED_Y rampa/parada/reversa, LED_R referencia alcanzada.
           Durante calibración/alineación se indica actividad; falla conserva prioridad. */
        if (g_state == ST_FAULT) leds_set(false, false, true);
        else if (g_state == ST_CALIB || g_state == ST_ALIGN) leds_set(false, true, false);
        else switch ((ref_state_t)g_ref_state) {
            case REF_READY: leds_set(true, false, false); break;
            case REF_RAMPING: case REF_STOPPING: case REF_REVERSING:
                leds_set(false, true, false); break;
            case REF_AT_REF: leds_set(false, false, true); break;
        }
        gpio_set_level(PIN_LED_FAULT,
                       (g_state == ST_FAULT) ? LED_ON_LEVEL : !LED_ON_LEVEL);

        uart_send_status();
        cloud_sample_t cloud_sample = {
            .speed = g_speed, .speed_ref = g_sref,
            .ia_rms = g_ia_rms, .ib_rms = g_ib_rms, .ic_rms = g_ic_rms,
            .vbus = g_vbus, .temperature = g_temp,
            .id = g_id, .id_ref = g_id_ref, .iq = g_iq, .iq_ref = g_iq_ref,
            .iq_request = g_iq_cmd, .modulation = g_modulation,
            .state = g_state, .ref_state = g_ref_state, .fault = g_fault,
        };
        cloud_logger_update((g_state == ST_IDLE || g_state == ST_FAULT) &&
                            fabsf(g_speed) < 5.0f, &cloud_sample);
        remote_control_update(g_state, g_speed, g_sref, g_fault,
                              cloud_logger_busy(), ota_update_requested(),
                              cloud_logger_run_id());
        (void)n;
    }
}

/* ---------------- Entrada ---------------- */
void app_main(void)
{
    esp_log_level_set("*", ESP_LOG_WARN);
    telemetry_uart_init();

    gpio_config_t btn = {
        .pin_bit_mask = (1ULL << PIN_BTN_START) | (1ULL << PIN_BTN_STOP) | (1ULL << PIN_BTN_DIR),
        .mode         = GPIO_MODE_INPUT,
        .pull_up_en   = GPIO_PULLUP_ENABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&btn));

    gpio_config_t leds = {
        .pin_bit_mask = (1ULL << PIN_LED_G) | (1ULL << PIN_LED_Y) |
                        (1ULL << PIN_LED_R) | (1ULL << PIN_LED_FAULT),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&leds));
    leds_set(false, true, false);               /* amarillo mientras calibra */
    gpio_set_level(PIN_LED_FAULT, !LED_ON_LEVEL); /* LED de falla apagado */

#if PIN_DRV_EN >= 0
    gpio_config_t en = {
        .pin_bit_mask = (1ULL << PIN_DRV_EN),
        .mode         = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&en));
    gpio_set_level(PIN_DRV_EN, 0);
#endif

    pwm_init();         /* configura PWM centrado; lo inicia control_task */
    encoder_init();
    adc_init();

    s_wave_queue = xQueueCreate(WAVE_QUEUE_DEPTH, sizeof(wave_sample_t));
    configASSERT(s_wave_queue != NULL);
    s_uart_mutex = xSemaphoreCreateMutex();
    configASSERT(s_uart_mutex != NULL);

    xTaskCreatePinnedToCore(control_task, "ctrl", 4096, NULL, configMAX_PRIORITIES - 1, &s_ctrl_task, 1);
    xTaskCreatePinnedToCore(telemetry_task, "telem", 4096, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(waveform_tx_task, "wave_tx", 4096, NULL, 4, NULL, 0);
    ota_update_start();
    cloud_logger_start();
    remote_control_start();
}
