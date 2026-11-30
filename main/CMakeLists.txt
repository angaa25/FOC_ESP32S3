idf_component_register(SRCS "main.c" "ota_update.c" "cloud_logger.c" "remote_control.c"
                       INCLUDE_DIRS "."
                       REQUIRES app_update driver esp_adc esp_driver_gpio esp_driver_mcpwm
                                esp_driver_pcnt esp_driver_uart esp_event esp_http_client
                                esp_https_ota esp_netif esp_timer esp-tls esp_wifi mbedtls nvs_flash)
