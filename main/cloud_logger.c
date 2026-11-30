#include "cloud_logger.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "nvs.h"

#define CLOUD_NS "ts_cfg"
#define CLOUD_ROWS 900U             /* hasta 180 s a 5 muestras/s */
#define CLOUD_SAMPLE_MS 200U
#define CLOUD_BODY_CAP (CLOUD_ROWS * 128U + 256U)
#define THINGSPEAK_BULK_URL "https://api.thingspeak.com/channels/%lu/bulk_update.csv"

static const char *TAG = "foc_cloud";

typedef struct {
    uint32_t t_ms;
    int16_t speed_x10, speed_ref_x10;
    int16_t ia_mA, ib_mA, ic_mA;
    int16_t vbus_cV, temp_x10, fault;
    int16_t id_mA, id_ref_mA, iq_mA, iq_ref_mA, iq_request_mA;
    int16_t modulation_x1000, state, ref_state;
} cloud_row_t;

typedef struct {
    char data[64];
    size_t used;
} response_capture_t;

static cloud_row_t s_rows[CLOUD_ROWS];
static uint32_t s_count;
static uint32_t s_last_sample_ms;
static volatile uint32_t s_run_id;
static cloud_sample_t s_sum;
static uint32_t s_sum_count;
static bool s_capturing;
static volatile bool s_pending;
static volatile bool s_motor_safe;
static bool s_overflow;
static bool s_sent_a, s_sent_b;
static uint32_t s_channel_a, s_channel_b;
static char s_write_a[33], s_write_b[33];
static TaskHandle_t s_task;

static int16_t q(float value, float scale)
{
    float v = value * scale;
    if (v > 32767.0f) v = 32767.0f;
    if (v < -32768.0f) v = -32768.0f;
    return (int16_t)lrintf(v);
}

static bool load_cloud_config(void)
{
    nvs_handle_t nvs;
    if (nvs_open(CLOUD_NS, NVS_READONLY, &nvs) != ESP_OK) return false;
    size_t ka = sizeof(s_write_a), kb = sizeof(s_write_b);
    esp_err_t err = nvs_get_u32(nvs, "ch1", &s_channel_a);
    if (err == ESP_OK) err = nvs_get_u32(nvs, "ch2", &s_channel_b);
    if (err == ESP_OK) err = nvs_get_str(nvs, "key1", s_write_a, &ka);
    if (err == ESP_OK) err = nvs_get_str(nvs, "key2", s_write_b, &kb);
    nvs_close(nvs);
    return err == ESP_OK && s_channel_a != 0U && s_channel_b != 0U &&
           s_write_a[0] != '\0' && s_write_b[0] != '\0';
}

static esp_err_t response_event(esp_http_client_event_t *event)
{
    response_capture_t *capture = (response_capture_t *)event->user_data;
    if (event->event_id == HTTP_EVENT_ON_DATA && capture != NULL && event->data_len > 0) {
        size_t n = (size_t)event->data_len;
        if (n > sizeof(capture->data) - 1U - capture->used)
            n = sizeof(capture->data) - 1U - capture->used;
        memcpy(capture->data + capture->used, event->data, n);
        capture->used += n;
        capture->data[capture->used] = '\0';
    }
    return ESP_OK;
}

static bool send_bulk(uint32_t channel, const char *api_key, bool channel_b)
{
    char url[128];
    (void)snprintf(url, sizeof(url), THINGSPEAK_BULK_URL, (unsigned long)channel);
    char *body = malloc(CLOUD_BODY_CAP);
    if (body == NULL) return false;

    int used = snprintf(body, CLOUD_BODY_CAP,
                        "write_api_key=%s&time_format=relative&updates=", api_key);
    if (used < 0 || (size_t)used >= CLOUD_BODY_CAP) { free(body); return false; }

    for (uint32_t i = 0; i < s_count; ++i) {
        const cloud_row_t *r = &s_rows[i];
        const uint32_t dt_ms = (i == 0U) ? 0U : (r->t_ms - s_rows[i - 1U].t_ms);
        char dt[16];
        (void)snprintf(dt, sizeof(dt), "%lu.%03lu",
                       (unsigned long)(dt_ms / 1000U), (unsigned long)(dt_ms % 1000U));
        int n;
        if (!channel_b) {
            /* Ch1: velocidad, referencia, RMS A/B/C, Vbus, temperatura, falla, estado de prueba. */
            n = snprintf(body + used, CLOUD_BODY_CAP - (size_t)used,
                         "%s%s,%d,%d,%d,%d,%d,%d,%d,%d,,,,r%08lx",
                         i == 0U ? "" : "|", dt,
                         r->speed_x10, r->speed_ref_x10, r->ia_mA, r->ib_mA, r->ic_mA,
                         r->vbus_cV, r->temp_x10, r->fault,
                         (unsigned long)s_run_id);
        } else {
            /* Ch2: Id, Id ref, Iq, Iq ref, solicitud Iq, modulacion, estado, ref_state. */
            n = snprintf(body + used, CLOUD_BODY_CAP - (size_t)used,
                         "%s%s,%d,%d,%d,%d,%d,%d,%d,%d,,,,r%08lx",
                         i == 0U ? "" : "|", dt,
                         r->id_mA, r->id_ref_mA, r->iq_mA, r->iq_ref_mA,
                         r->iq_request_mA, r->modulation_x1000,
                         r->state, r->ref_state, (unsigned long)s_run_id);
        }
        if (n < 0 || (size_t)n >= CLOUD_BODY_CAP - (size_t)used) { free(body); return false; }
        used += n;
    }

    response_capture_t response = {0};
    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 30000,
        .buffer_size = 1024,
        .buffer_size_tx = 1024,
        .event_handler = response_event,
        .user_data = &response,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) { free(body); return false; }
    (void)esp_http_client_set_header(client, "Content-Type", "application/x-www-form-urlencoded");
    esp_err_t err = esp_http_client_set_post_field(client, body, used);
    if (err == ESP_OK) err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    free(body);

    /* ThingSpeak puede responder 200 con success=false; comprueba el cuerpo además del HTTP. */
    return err == ESP_OK && status == 200 && strstr(response.data, "success") != NULL &&
           strstr(response.data, "true") != NULL;
}

static void cloud_task(void *arg)
{
    (void)arg;
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        while (s_pending) {
            if (!s_motor_safe) { vTaskDelay(pdMS_TO_TICKS(500)); continue; }
            wifi_ap_record_t ap;
            if (esp_wifi_sta_get_ap_info(&ap) != ESP_OK) {
                vTaskDelay(pdMS_TO_TICKS(5000));
                continue;
            }
            if (!s_sent_a) {
                s_sent_a = send_bulk(s_channel_a, s_write_a, false);
                if (!s_sent_a) ESP_LOGW(TAG, "Fallo el envio del canal 1; se reintentara");
            }
            if (s_sent_a && !s_sent_b) {
                s_sent_b = send_bulk(s_channel_b, s_write_b, true);
                if (!s_sent_b) ESP_LOGW(TAG, "Fallo el envio del canal 2; se reintentara");
            }
            if (s_sent_a && s_sent_b) {
                ESP_LOGW(TAG, "Prueba %08lx cargada en ThingSpeak: %lu muestras%s",
                         (unsigned long)s_run_id, (unsigned long)s_count,
                         s_overflow ? " (buffer lleno; datos finales omitidos)" : "");
                s_count = 0U;
                s_run_id = 0U;
                s_pending = false;
                s_sent_a = s_sent_b = false;
            } else {
                vTaskDelay(pdMS_TO_TICKS(16000)); /* ThingSpeak: >=15 s entre lotes del mismo canal. */
            }
        }
    }
}

void cloud_logger_start(void)
{
    if (!load_cloud_config()) {
        ESP_LOGW(TAG, "Nube desactivada: faltan canales o Write API Keys en NVS ts_cfg");
        return;
    }
    BaseType_t ok = xTaskCreatePinnedToCore(cloud_task, "cloud_log", 6144, NULL, 2, &s_task, 0);
    configASSERT(ok == pdPASS);
}

bool cloud_logger_busy(void)
{
    return s_pending;
}

uint32_t cloud_logger_run_id(void)
{
    return s_run_id;
}

void cloud_logger_update(bool motor_safe, const cloud_sample_t *sample)
{
    if (s_task == NULL || sample == NULL) return;
    s_motor_safe = motor_safe;
    if (s_pending) return;

    if (sample->state == 3U) { /* ST_RUN */
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        if (!s_capturing) {
            s_capturing = true;
            s_count = 0U;
            s_overflow = false;
            s_last_sample_ms = now_ms - CLOUD_SAMPLE_MS;
            s_run_id = now_ms;
            memset(&s_sum, 0, sizeof(s_sum));
            s_sum_count = 0U;
        }
        if (s_count >= CLOUD_ROWS) { s_overflow = true; return; }
        s_sum.speed += sample->speed;
        s_sum.speed_ref += sample->speed_ref;
        s_sum.ia_rms += sample->ia_rms;
        s_sum.ib_rms += sample->ib_rms;
        s_sum.ic_rms += sample->ic_rms;
        s_sum.vbus += sample->vbus;
        s_sum.temperature += sample->temperature;
        s_sum.id += sample->id;
        s_sum.id_ref += sample->id_ref;
        s_sum.iq += sample->iq;
        s_sum.iq_ref += sample->iq_ref;
        s_sum.iq_request += sample->iq_request;
        s_sum.modulation += sample->modulation;
        ++s_sum_count;
        if ((uint32_t)(now_ms - s_last_sample_ms) < CLOUD_SAMPLE_MS) return;
        s_last_sample_ms = now_ms;
        cloud_sample_t avg = *sample;
        float inv_count = 1.0f / (float)s_sum_count;
        avg.speed = s_sum.speed * inv_count;
        avg.speed_ref = s_sum.speed_ref * inv_count;
        avg.ia_rms = s_sum.ia_rms * inv_count;
        avg.ib_rms = s_sum.ib_rms * inv_count;
        avg.ic_rms = s_sum.ic_rms * inv_count;
        avg.vbus = s_sum.vbus * inv_count;
        avg.temperature = s_sum.temperature * inv_count;
        avg.id = s_sum.id * inv_count;
        avg.id_ref = s_sum.id_ref * inv_count;
        avg.iq = s_sum.iq * inv_count;
        avg.iq_ref = s_sum.iq_ref * inv_count;
        avg.iq_request = s_sum.iq_request * inv_count;
        avg.modulation = s_sum.modulation * inv_count;
        memset(&s_sum, 0, sizeof(s_sum));
        s_sum_count = 0U;

        cloud_row_t *r = &s_rows[s_count++];
        r->t_ms = now_ms;
        r->speed_x10 = q(avg.speed, 10.0f);
        r->speed_ref_x10 = q(avg.speed_ref, 10.0f);
        r->ia_mA = q(avg.ia_rms, 1000.0f);
        r->ib_mA = q(avg.ib_rms, 1000.0f);
        r->ic_mA = q(avg.ic_rms, 1000.0f);
        r->vbus_cV = q(avg.vbus, 100.0f);
        r->temp_x10 = q(avg.temperature, 10.0f);
        r->fault = (int16_t)avg.fault;
        r->id_mA = q(avg.id, 1000.0f);
        r->id_ref_mA = q(avg.id_ref, 1000.0f);
        r->iq_mA = q(avg.iq, 1000.0f);
        r->iq_ref_mA = q(avg.iq_ref, 1000.0f);
        r->iq_request_mA = q(avg.iq_request, 1000.0f);
        r->modulation_x1000 = q(avg.modulation, 1000.0f);
        r->state = (int16_t)avg.state;
        r->ref_state = (int16_t)avg.ref_state;
    } else if (s_capturing) {
        s_capturing = false;
        if (s_count != 0U) {
            s_pending = true;
            s_sent_a = s_sent_b = false;
            xTaskNotifyGive(s_task);
        }
    }
}
