#include "remote_control.h"

#include <ctype.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_netif_sntp.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "nvs.h"

#define REMOTE_NS                 "remote_cfg"
#define REMOTE_POLL_MS            1000U
#define REMOTE_HEARTBEAT_MS       60000U
#define REMOTE_WRITE_GAP_MS       16000U
#define REMOTE_START_TTL_SEC      180
#define REMOTE_TEST_REMAIN_SEC    32.0f /* 30 s de perfil + aprox. 1.7 s de calibración/alineación */
#define REMOTE_HTTP_TIMEOUT_MS    3500
#define REMOTE_RESPONSE_CAP       1536U

enum {
    CLOUD_STATE_IDLE = 0,
    CLOUD_STATE_PREPARING = 1,
    CLOUD_STATE_RUNNING = 2,
    CLOUD_STATE_UPLOADING = 3,
    CLOUD_STATE_COMPLETE = 4,
    CLOUD_STATE_REJECTED = 5,
    CLOUD_STATE_FAULT = 6,
    CLOUD_STATE_STOPPED = 7,
};

static const char *TAG = "foc_remote";
static QueueHandle_t s_commands, s_results;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile bool s_enabled;
static uint32_t s_talkback_id, s_status_channel;
static char s_talkback_key[33], s_status_write_key[33];
static uint32_t s_last_status_write_ms;

typedef struct {
    uint32_t state;
    float speed, speed_ref;
    uint32_t fault;
    bool cloud_busy, ota_busy;
    uint32_t run_id;
} remote_snapshot_t;

typedef struct {
    uint32_t command_id;
    bool accepted;
} remote_result_t;

static remote_snapshot_t s_snapshot;
static uint32_t s_current_command_id;
static char s_current_token[17] = "-";
static bool s_remote_start_pending;
static bool s_remote_start_prepared;
static bool s_remote_run_context;
static bool s_stop_pending;
static uint32_t s_remote_start_issue_epoch;
static uint64_t s_remote_start_received_us;
static uint32_t s_run_id_latched;
static bool s_seen_run, s_run_finished, s_latched_fault;
static uint64_t s_run_start_us;
static uint32_t s_reported_state = UINT32_MAX;
static uint32_t s_last_command_result_id;
static bool s_last_command_accepted;
static bool s_command_result_ready;
static uint32_t s_command_result_state = CLOUD_STATE_REJECTED;

typedef struct {
    char body[REMOTE_RESPONSE_CAP];
    size_t used;
} response_t;

static esp_err_t response_handler(esp_http_client_event_t *event)
{
    response_t *response = event->user_data;
    if (event->event_id == HTTP_EVENT_ON_DATA && response != NULL && event->data_len > 0) {
        size_t n = (size_t)event->data_len;
        if (n > sizeof(response->body) - 1U - response->used)
            n = sizeof(response->body) - 1U - response->used;
        memcpy(response->body + response->used, event->data, n);
        response->used += n;
        response->body[response->used] = '\0';
    }
    return ESP_OK;
}

static bool json_string_value(const char *json, const char *key, char *out, size_t out_size)
{
    char needle[48];
    if (snprintf(needle, sizeof(needle), "\"%s\"", key) >= (int)sizeof(needle)) return false;
    const char *p = strstr(json, needle);
    if (p == NULL || (p = strchr(p, ':')) == NULL) return false;
    while (*++p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') { }
    if (*p++ != '"') return false;
    size_t used = 0U;
    while (*p && *p != '"' && used + 1U < out_size) {
        if (*p == '\\') {
            ++p;
            if (*p == '\0') return false;
            if (*p == '"' || *p == '\\' || *p == '/') out[used++] = *p++;
            else return false;
        } else {
            out[used++] = *p++;
        }
    }
    if (*p != '"') return false;
    out[used] = '\0';
    return true;
}

static bool json_u32_value(const char *json, const char *key, uint32_t *out)
{
    char needle[48];
    if (snprintf(needle, sizeof(needle), "\"%s\"", key) >= (int)sizeof(needle)) return false;
    const char *p = strstr(json, needle);
    if (p == NULL || (p = strchr(p, ':')) == NULL) return false;
    while (*++p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') { }
    if (!isdigit((unsigned char)*p)) return false;
    char *end = NULL;
    unsigned long value = strtoul(p, &end, 10);
    if (end == p || value > UINT32_MAX) return false;
    *out = (uint32_t)value;
    return true;
}

static bool load_config(void)
{
    nvs_handle_t nvs;
    if (nvs_open(REMOTE_NS, NVS_READONLY, &nvs) != ESP_OK) return false;
    uint32_t talkback = 0, channel = 0;
    size_t tb_len = sizeof(s_talkback_key), write_len = sizeof(s_status_write_key);
    esp_err_t err = nvs_get_u32(nvs, "tb_id", &talkback);
    if (err == ESP_OK) err = nvs_get_str(nvs, "tb_key", s_talkback_key, &tb_len);
    if (err == ESP_OK) err = nvs_get_u32(nvs, "st_ch", &channel);
    if (err == ESP_OK) err = nvs_get_str(nvs, "st_key", s_status_write_key, &write_len);
    nvs_close(nvs);
    s_talkback_id = talkback;
    s_status_channel = channel;
    return err == ESP_OK && talkback != 0U && channel != 0U &&
           s_talkback_key[0] != '\0' && s_status_write_key[0] != '\0';
}

static bool wifi_connected(void)
{
    wifi_ap_record_t ap;
    return esp_wifi_sta_get_ap_info(&ap) == ESP_OK;
}

static bool http_post(const char *url, const char *body, response_t *response)
{
    esp_http_client_config_t cfg = {
        .url = url,
        .method = HTTP_METHOD_POST,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = REMOTE_HTTP_TIMEOUT_MS,
        .buffer_size = 1024,
        .buffer_size_tx = 512,
        .event_handler = response_handler,
        .user_data = response,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) return false;
    (void)esp_http_client_set_header(client, "Content-Type", "application/x-www-form-urlencoded");
    (void)esp_http_client_set_post_field(client, body, (int)strlen(body));
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    return err == ESP_OK && status == 200;
}

static uint32_t current_elapsed_ms(void)
{
    if (s_run_start_us == 0U) return 0U;
    uint64_t elapsed = (esp_timer_get_time() - s_run_start_us) / 1000ULL;
    return elapsed > UINT32_MAX ? UINT32_MAX : (uint32_t)elapsed;
}

static uint32_t choose_status_state(const remote_snapshot_t *snapshot)
{
    /* Refleja fallas locales además de las que aparecen durante una prueba remota;
       el panel no debe ofrecer START cuando el inversor conserva una falla. */
    if (snapshot->fault != 0U || s_latched_fault) return CLOUD_STATE_FAULT;
    if (snapshot->state == 3U && s_run_id_latched != 0U) return CLOUD_STATE_RUNNING; /* ST_RUN */
    if (s_run_finished && s_reported_state == CLOUD_STATE_COMPLETE && !s_remote_run_context)
        return CLOUD_STATE_IDLE;
    if (s_run_finished) {
        if (snapshot->fault != 0U || s_latched_fault) return CLOUD_STATE_FAULT;
        return snapshot->cloud_busy ? CLOUD_STATE_UPLOADING : CLOUD_STATE_COMPLETE;
    }
    if (s_remote_start_pending || s_remote_run_context) {
        if (s_stop_pending && snapshot->state == 1U) return CLOUD_STATE_STOPPED;
        if (snapshot->state == 0U || snapshot->state == 2U || s_remote_start_prepared)
            return CLOUD_STATE_PREPARING; /* ST_CALIB / ST_ALIGN */
        if (snapshot->fault != 0U) return CLOUD_STATE_FAULT;
    }
    return CLOUD_STATE_IDLE;
}

static bool post_status(const remote_snapshot_t *snapshot, uint32_t cloud_state,
                        float elapsed_s, float remaining_s)
{
    uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
    if (s_last_status_write_ms != 0U &&
        (uint32_t)(now_ms - s_last_status_write_ms) < REMOTE_WRITE_GAP_MS) return false;

    char url[112], body[640];
    const char *state_name = "IDLE";
    switch (cloud_state) {
        case CLOUD_STATE_PREPARING: state_name = "PREPARING"; break;
        case CLOUD_STATE_RUNNING: state_name = "RUNNING"; break;
        case CLOUD_STATE_UPLOADING: state_name = "UPLOADING"; break;
        case CLOUD_STATE_COMPLETE: state_name = "COMPLETE"; break;
        case CLOUD_STATE_REJECTED: state_name = "REJECTED"; break;
        case CLOUD_STATE_FAULT: state_name = "FAULT"; break;
        case CLOUD_STATE_STOPPED: state_name = "STOPPED"; break;
        default: break;
    }
    (void)snprintf(url, sizeof(url), "https://api.thingspeak.com/update.json");
    (void)snprintf(body, sizeof(body),
                   "api_key=%s&field1=%lu&field2=%.2f&field3=%.2f&field4=%.2f&field5=%.2f&field6=%lu&field7=%u&status=state%%3D%s%%3Bcmd%%3D%s%%3Brun%%3Dr%08lx",
                   s_status_write_key, (unsigned long)cloud_state,
                   (double)elapsed_s, (double)remaining_s,
                   (double)snapshot->speed, (double)snapshot->speed_ref,
                   (unsigned long)snapshot->fault,
                   snapshot->cloud_busy ? 1U : 0U,
                   state_name, s_current_token, (unsigned long)s_run_id_latched);

    response_t response = {0};
    if (!http_post(url, body, &response)) return false;
    uint32_t entry_id = 0U;
    bool ok = json_u32_value(response.body, "entry_id", &entry_id) && entry_id > 0U;
    if (ok) {
        s_last_status_write_ms = now_ms;
        s_reported_state = cloud_state;
        ESP_LOGI(TAG, "Estado ThingSpeak actualizado: %s", state_name);
    }
    return ok;
}

static bool execute_talkback_command(char *command_text, size_t text_size, uint32_t *id_out)
{
    char url[144], body[96];
    (void)snprintf(url, sizeof(url),
                   "https://api.thingspeak.com/talkbacks/%lu/commands/execute.json",
                   (unsigned long)s_talkback_id);
    (void)snprintf(body, sizeof(body), "api_key=%s", s_talkback_key);
    response_t response = {0};
    if (!http_post(url, body, &response) || response.used == 0U) return false;

    uint32_t id = 0U;
    bool valid = json_string_value(response.body, "command_string", command_text, text_size) &&
                 json_u32_value(response.body, "id", &id) && id > 0U;
    if (valid) *id_out = id;
    return valid;
}

static bool parse_start_command(const char *text, uint32_t *issued_at, char token[17])
{
    unsigned long epoch = 0;
    char token_buf[17] = {0};
    if (sscanf(text, "START|%lu|%16[0-9a-fA-F]", &epoch, token_buf) != 2 ||
        strlen(token_buf) < 8U || epoch > UINT32_MAX) return false;
    *issued_at = (uint32_t)epoch;
    (void)snprintf(token, 17, "%s", token_buf);
    return true;
}

static bool parse_stop_command(const char *text, char token[17])
{
    char token_buf[17] = {0};
    if (sscanf(text, "STOP|%16[0-9a-fA-F]", token_buf) != 1 || strlen(token_buf) < 8U)
        return false;
    (void)snprintf(token, 17, "%s", token_buf);
    return true;
}

static void deliver_stop(uint32_t id, const char *token)
{
    remote_command_t command = { .type = REMOTE_CMD_STOP, .id = id };
    (void)snprintf(command.token, sizeof(command.token), "%s", token);
    (void)xQueueSend(s_commands, &command, 0);
    s_current_command_id = id;
    (void)snprintf(s_current_token, sizeof(s_current_token), "%s", token);
    s_remote_start_pending = false; /* STOP cancela también cualquier START diferido */
    s_remote_start_prepared = false;
    s_stop_pending = true;
    s_remote_run_context = true;
    s_latched_fault = false;
}

static void remote_task(void *arg)
{
    (void)arg;
    const esp_sntp_config_t sntp = ESP_NETIF_SNTP_DEFAULT_CONFIG("pool.ntp.org");
    esp_err_t sntp_err = esp_netif_sntp_init(&sntp);
    if (sntp_err != ESP_OK && sntp_err != ESP_ERR_INVALID_STATE)
        ESP_LOGW(TAG, "SNTP no pudo iniciarse: %s", esp_err_to_name(sntp_err));

    uint32_t last_heartbeat_ms = 0U;
    uint32_t observed_run_id = 0U;
    TickType_t last_poll = xTaskGetTickCount();
    for (;;) {
        vTaskDelayUntil(&last_poll, pdMS_TO_TICKS(REMOTE_POLL_MS));
        if (!wifi_connected()) continue;

        remote_result_t result;
        if (xQueueReceive(s_results, &result, 0) == pdTRUE) {
            s_last_command_result_id = result.command_id;
            s_last_command_accepted = result.accepted;
            s_command_result_state = result.accepted ? CLOUD_STATE_PREPARING : CLOUD_STATE_REJECTED;
            s_command_result_ready = !result.accepted;
            if (result.accepted) {
                s_remote_run_context = true;
                s_remote_start_pending = false;
                s_remote_start_prepared = false;
                s_run_id_latched = 0U;
                s_run_start_us = 0U;
                s_run_finished = false;
                s_latched_fault = false;
            } else {
                s_remote_run_context = false;
            }
        }

        char text[128] = {0};
        uint32_t command_id = 0U;
        if (execute_talkback_command(text, sizeof(text), &command_id)) {
            char token[17] = {0};
            if (strncmp(text, "STOP|", 5U) == 0 && parse_stop_command(text, token)) {
                deliver_stop(command_id, token);
            } else if (strncmp(text, "START|", 6U) == 0 && parse_start_command(text, &s_remote_start_issue_epoch, token)) {
                s_current_command_id = command_id;
                (void)snprintf(s_current_token, sizeof(s_current_token), "%s", token);
                s_remote_start_pending = true;
                s_remote_start_prepared = false;
                s_remote_start_received_us = esp_timer_get_time();
            }
        }

        remote_snapshot_t snapshot;
        portENTER_CRITICAL(&s_mux);
        snapshot = s_snapshot;
        portEXIT_CRITICAL(&s_mux);
        time_t now = time(NULL);

        if (s_remote_start_pending && !s_remote_start_prepared) {
            if (now < 1700000000 || s_remote_start_issue_epoch == 0U) {
                /* No se habilita el motor si SNTP no dio una hora confiable. */
                if ((esp_timer_get_time() - s_remote_start_received_us) >
                    ((int64_t)REMOTE_START_TTL_SEC * 1000000LL)) {
                    s_last_command_result_id = s_current_command_id;
                    s_last_command_accepted = false;
                    s_command_result_state = CLOUD_STATE_REJECTED;
                    s_command_result_ready = true;
                    s_remote_start_pending = false;
                }
            } else if (now > (time_t)s_remote_start_issue_epoch + REMOTE_START_TTL_SEC) {
                s_last_command_result_id = s_current_command_id;
                s_last_command_accepted = false;
                s_command_result_state = CLOUD_STATE_REJECTED;
                s_command_result_ready = true;
                s_remote_start_pending = false;
            } else if (snapshot.state == 1U && snapshot.fault == 0U &&
                       !snapshot.cloud_busy && !snapshot.ota_busy && fabsf(snapshot.speed) < 5.0f) {
                if (post_status(&snapshot, CLOUD_STATE_PREPARING, 0.0f,
                                REMOTE_TEST_REMAIN_SEC)) {
                    remote_command_t command = {
                        .type = REMOTE_CMD_START,
                        .id = s_current_command_id,
                    };
                    (void)snprintf(command.token, sizeof(command.token), "%s", s_current_token);
                    if (xQueueSend(s_commands, &command, 0) == pdTRUE) {
                        s_remote_start_prepared = true;
                        s_reported_state = CLOUD_STATE_PREPARING;
                    } else {
                        s_last_command_result_id = s_current_command_id;
                        s_last_command_accepted = false;
                        s_command_result_state = CLOUD_STATE_REJECTED;
                        s_command_result_ready = true;
                        s_remote_start_pending = false;
                    }
                }
            }
        }

        if (s_command_result_ready) {
            if (!s_last_command_accepted) {
                if (post_status(&snapshot, s_command_result_state, 0.0f, 0.0f)) {
                    ESP_LOGW(TAG, "Comando remoto %lu rechazado",
                             (unsigned long)s_last_command_result_id);
                    s_command_result_ready = false;
                    s_remote_start_pending = false;
                    s_remote_start_prepared = false;
                    s_remote_run_context = false;
                }
            }
        }

        if (snapshot.run_id != 0U && snapshot.run_id != observed_run_id) {
            observed_run_id = snapshot.run_id;
            s_run_id_latched = snapshot.run_id;
            s_run_start_us = esp_timer_get_time();
            s_seen_run = true;
            s_run_finished = false;
            s_latched_fault = false;
        }
        if (s_seen_run && snapshot.state != 3U) {
            s_seen_run = false;
            s_run_finished = true;
        }
        if (snapshot.fault != 0U) s_latched_fault = true;

        uint32_t desired = choose_status_state(&snapshot);
        uint32_t now_ms = (uint32_t)(esp_timer_get_time() / 1000ULL);
        bool heartbeat_due = desired == CLOUD_STATE_IDLE &&
                             (last_heartbeat_ms == 0U ||
                              (uint32_t)(now_ms - last_heartbeat_ms) >= REMOTE_HEARTBEAT_MS);
        bool periodic_run_update = desired == CLOUD_STATE_RUNNING &&
                                   (uint32_t)(now_ms - s_last_status_write_ms) >= REMOTE_WRITE_GAP_MS;
        if ((desired != s_reported_state || heartbeat_due || periodic_run_update) &&
            (desired != CLOUD_STATE_IDLE || heartbeat_due)) {
            float elapsed = (float)current_elapsed_ms() / 1000.0f;
            float remaining = desired == CLOUD_STATE_PREPARING ? REMOTE_TEST_REMAIN_SEC :
                              fmaxf(0.0f, 30.0f - elapsed);
            bool posted = post_status(&snapshot, desired, elapsed, remaining);
            if (posted && desired == CLOUD_STATE_IDLE) last_heartbeat_ms = now_ms;
            if (posted && desired == CLOUD_STATE_STOPPED) {
                s_stop_pending = false;
                s_remote_run_context = false;
                s_latched_fault = false;
            }
            if (desired == CLOUD_STATE_COMPLETE) {
                s_remote_start_pending = false;
                s_remote_start_prepared = false;
                s_remote_run_context = false;
                s_stop_pending = false;
                s_latched_fault = snapshot.fault != 0U;
            }
        }
    }
}

void remote_control_start(void)
{
    if (!load_config()) {
        ESP_LOGW(TAG, "Control remoto desactivado: configura TalkBack y canal de estado en NVS remote_cfg");
        return;
    }
    s_commands = xQueueCreate(4, sizeof(remote_command_t));
    s_results = xQueueCreate(2, sizeof(remote_result_t));
    configASSERT(s_commands != NULL);
    configASSERT(s_results != NULL);
    s_enabled = true;
    BaseType_t ok = xTaskCreatePinnedToCore(remote_task, "remote_ctl", 7168, NULL, 2, NULL, 0);
    configASSERT(ok == pdPASS);
    ESP_LOGI(TAG, "Control remoto ThingSpeak activo; canal de estado %lu",
             (unsigned long)s_status_channel);
}

bool remote_control_take_command(remote_command_t *command)
{
    return s_enabled && command != NULL && xQueueReceive(s_commands, command, 0) == pdTRUE;
}

void remote_control_update(uint32_t state, float speed, float speed_ref,
                           uint32_t fault, bool cloud_busy, bool ota_busy,
                           uint32_t run_id)
{
    if (!s_enabled) return;
    remote_snapshot_t snapshot = {
        .state = state,
        .speed = speed,
        .speed_ref = speed_ref,
        .fault = fault,
        .cloud_busy = cloud_busy,
        .ota_busy = ota_busy,
        .run_id = run_id,
    };
    portENTER_CRITICAL(&s_mux);
    s_snapshot = snapshot;
    portEXIT_CRITICAL(&s_mux);
}

void remote_control_start_result(uint32_t command_id, bool accepted)
{
    if (!s_enabled) return;
    remote_result_t result = { .command_id = command_id, .accepted = accepted };
    if (xQueueSend(s_results, &result, 0) != pdTRUE)
        ESP_LOGE(TAG, "No se pudo informar el resultado del comando %lu",
                 (unsigned long)command_id);
}
