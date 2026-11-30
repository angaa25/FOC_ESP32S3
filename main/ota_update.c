#include "ota_update.h"

#include <stdlib.h>
#include <ctype.h>
#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_crt_bundle.h"
#include "esp_http_client.h"
#include "esp_https_ota.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_ota_ops.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/task.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "mbedtls/base64.h"

#define OTA_VERSION_URL "https://api.github.com/repos/angaa25/FOC_ESP32S3/contents/ota/version.txt?ref=main"
#define OTA_IMAGE_URL_FMT "https://raw.githubusercontent.com/angaa25/FOC_ESP32S3/main/ota/releases/v%d/FOC_ESP32S3.bin"
#define OTA_FW_VERSION  4
#define OTA_WIFI_NS     "net_cfg"
#define OTA_WIFI_SSID   "ssid"
#define OTA_WIFI_PASS   "pass"
#define WIFI_CONNECTED_BIT BIT0

static const char *TAG = "foc_ota";
static EventGroupHandle_t s_wifi_events;
static volatile bool s_update_requested;
static volatile bool s_motor_safe;
static bool s_boot_confirmed;

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        (void)esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_wifi_events, WIFI_CONNECTED_BIT);
        (void)esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_wifi_events, WIFI_CONNECTED_BIT);
    }
}

static bool read_wifi_credentials(char *ssid, size_t ssid_len, char *password, size_t pass_len)
{
    nvs_handle_t nvs;
    esp_err_t err = nvs_open(OTA_WIFI_NS, NVS_READONLY, &nvs);
    if (err != ESP_OK) return false;
    size_t s_len = ssid_len, p_len = pass_len;
    err = nvs_get_str(nvs, OTA_WIFI_SSID, ssid, &s_len);
    if (err == ESP_OK) err = nvs_get_str(nvs, OTA_WIFI_PASS, password, &p_len);
    nvs_close(nvs);
    return err == ESP_OK && ssid[0] != '\0';
}

static bool wifi_start_from_nvs(void)
{
    char ssid[33] = {0};
    char password[65] = {0};
    if (!read_wifi_credentials(ssid, sizeof(ssid), password, sizeof(password))) {
        ESP_LOGW(TAG, "No hay Wi-Fi provisionado en NVS (net_cfg/ssid y net_cfg/pass)");
        return false;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    esp_err_t err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    (void)esp_netif_create_default_wifi_sta();
    s_wifi_events = xEventGroupCreate();
    configASSERT(s_wifi_events != NULL);

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, wifi_event_handler, NULL));
    wifi_config_t wifi_cfg = {0};
    memcpy(wifi_cfg.sta.ssid, ssid, strlen(ssid));
    memcpy(wifi_cfg.sta.password, password, strlen(password));
    wifi_cfg.sta.threshold.authmode = password[0] ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    wifi_cfg.sta.pmf_cfg.capable = true;
    wifi_cfg.sta.pmf_cfg.required = false;
    memset(password, 0, sizeof(password));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
    memset(ssid, 0, sizeof(ssid));
    return true;
}

typedef struct {
    char body[2048];
    size_t used;
} version_body_t;

static esp_err_t version_http_event(esp_http_client_event_t *event)
{
    version_body_t *body = (version_body_t *)event->user_data;
    if (event->event_id == HTTP_EVENT_ON_DATA && body != NULL && event->data_len > 0) {
        size_t n = (size_t)event->data_len;
        if (n > sizeof(body->body) - 1U - body->used) n = sizeof(body->body) - 1U - body->used;
        memcpy(body->body + body->used, event->data, n);
        body->used += n;
        body->body[body->used] = '\0';
    }
    return ESP_OK;
}

static int fetch_latest_version(void)
{
    version_body_t body = {0};
    esp_http_client_config_t cfg = {
        .url = OTA_VERSION_URL,
        .event_handler = version_http_event,
        .user_data = &body,
        .user_agent = "FOC-ESP32S3-OTA/1.0",
        .username = NULL,
        .crt_bundle_attach = esp_crt_bundle_attach,
        .timeout_ms = 10000,
        .buffer_size = 512,
        .buffer_size_tx = 512,
        .disable_auto_redirect = false,
    };
    esp_http_client_handle_t client = esp_http_client_init(&cfg);
    if (client == NULL) return -1;
    (void)esp_http_client_set_header(client, "Accept", "application/vnd.github+json");
    esp_err_t err = esp_http_client_perform(client);
    int status = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    if (err != ESP_OK || status != 200 || body.used == 0) return -1;
    char *content_key = strstr(body.body, "\"content\"");
    if (content_key == NULL) return -1;
    char *p = strchr(content_key, ':');
    if (p == NULL) return -1;
    while (*++p && isspace((unsigned char)*p)) { }
    if (*p++ != '"') return -1;
    unsigned char encoded[64] = {0}, decoded[24] = {0};
    size_t enc_len = 0;
    while (*p && *p != '"' && enc_len < sizeof(encoded)) {
        if (*p == '\\') {
            ++p;
            if (*p == '\0') break;
            if (*p != 'n' && *p != 'r' && *p != 't') encoded[enc_len++] = (unsigned char)*p;
            ++p;
        } else {
            if (!isspace((unsigned char)*p)) encoded[enc_len++] = (unsigned char)*p;
            ++p;
        }
    }
    size_t decoded_len = 0;
    if (mbedtls_base64_decode(decoded, sizeof(decoded) - 1, &decoded_len, encoded, enc_len) != 0) return -1;
    decoded[decoded_len] = '\0';
    char *end = NULL;
    long version = strtol((char *)decoded, &end, 10);
    if (end == (char *)decoded || version < 0 || version > 1000000) return -1;
    return (int)version;
}

static void ota_task(void *arg)
{
    (void)arg;
    for (;;) {
        EventBits_t bits = xEventGroupWaitBits(s_wifi_events, WIFI_CONNECTED_BIT,
                                               pdFALSE, pdTRUE, pdMS_TO_TICKS(30000));
        if ((bits & WIFI_CONNECTED_BIT) == 0) continue;

        int latest = fetch_latest_version();
        if (latest > OTA_FW_VERSION) {
            ESP_LOGW(TAG, "Firmware %d disponible; esperando motor detenido", latest);
            s_update_requested = true;
            while (!s_motor_safe) vTaskDelay(pdMS_TO_TICKS(100));

            char image_url[224];
            (void)snprintf(image_url, sizeof(image_url), OTA_IMAGE_URL_FMT, latest);
            esp_http_client_config_t http_cfg = {
                .url = image_url,
                .crt_bundle_attach = esp_crt_bundle_attach,
                .timeout_ms = 30000,
                .buffer_size = 2048,
                .buffer_size_tx = 1024,
                .disable_auto_redirect = false,
            };
            esp_https_ota_config_t ota_cfg = { .http_config = &http_cfg };
            esp_err_t err = esp_https_ota(&ota_cfg);
            if (err == ESP_OK) {
                ESP_LOGW(TAG, "OTA completo; reiniciando");
                vTaskDelay(pdMS_TO_TICKS(250));
                esp_restart();
            }
            ESP_LOGE(TAG, "OTA fallo: %s; se conserva firmware actual", esp_err_to_name(err));
            s_update_requested = false;
            s_motor_safe = false;
            vTaskDelay(pdMS_TO_TICKS(5000));
        } else {
            if (latest >= 0) ESP_LOGI(TAG, "Firmware actual v%d", OTA_FW_VERSION);
            vTaskDelay(pdMS_TO_TICKS(300000));
        }
    }
}

void ota_update_start(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    } else {
        ESP_ERROR_CHECK(err);
    }
    if (!wifi_start_from_nvs()) return;
    BaseType_t ok = xTaskCreatePinnedToCore(ota_task, "ota", 6144, NULL, 2, NULL, 0);
    configASSERT(ok == pdPASS);
}

bool ota_update_requested(void)
{
    return s_update_requested;
}

void ota_update_set_motor_safe(bool safe)
{
    s_motor_safe = safe;
}

void ota_update_mark_boot_ok(void)
{
    if (s_boot_confirmed) return;
    const esp_partition_t *running = esp_ota_get_running_partition();
    esp_ota_img_states_t state;
    if (running != NULL && esp_ota_get_state_partition(running, &state) == ESP_OK &&
        state == ESP_OTA_IMG_PENDING_VERIFY) {
        esp_err_t err = esp_ota_mark_app_valid_cancel_rollback();
        if (err == ESP_OK) ESP_LOGI(TAG, "Firmware confirmado tras calibracion y reposo");
        else ESP_LOGE(TAG, "No se pudo confirmar OTA: %s", esp_err_to_name(err));
    }
    s_boot_confirmed = true;
}
