/*
 * Waveshare ESP32-S3-SIM7670G-4G Persistent 4G Gateway Firmware (ESP-IDF)
 *
 * Architecture:
 *  - USB Host (GPIO19/20) -> SIM7670G USB RNDIS (persistent 4G WAN over Ethernet/DHCP + watchdog)
 *  - Dedicated UART1 (TX=GPIO18, RX=GPIO17, DTR=GPIO45, RI=GPIO40 via TXB0104)
 *    -> SIM7670G Main UART (continuous AT command console, cellular telemetry & GNSS polling)
 *  - Wi-Fi SoftAP + LwIP NAPT -> Shares 4G WAN connectivity to Wi-Fi clients
 *  - Web Administration Server (SPIFFS + REST API) -> System Overview, Network Statistics,
 *    Modem Admin (AT console), Location (OpenStreetMap + history), General Settings
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "nvs_flash.h"

#include "app_wifi.h"
#include "battery_monitor.h"
#include "modem_http_config.h"
#include "modem_manager.h"
#include "mpu6050_sensor.h"
#include "status_led.h"
#include "serial_log.h"
#include "trip_logger.h"

static const char *TAG = "4g_gateway_main";

static modem_wifi_config_t s_wifi_config = MODEM_WIFI_DEFAULT_CONFIG();

static void on_wan_ip_changed(bool got_ip, const esp_netif_ip_info_t *ip_info, const esp_netif_dns_info_t *dns_info)
{
    if (got_ip) {
        ESP_LOGI(TAG, "4G RNDIS WAN is UP — syncing SoftAP DNS & NAPT");
        app_wifi_sync_upstream_dns(dns_info);
    } else {
        ESP_LOGW(TAG, "4G RNDIS WAN is DOWN — waiting for RNDIS watchdog recovery");
    }
}

void app_main(void)
{
    if (serial_log_init() != ESP_OK) {
        ESP_LOGW(TAG, "PSRAM serial log buffer init failed; continuing with UART-only logging");
    }

    ESP_LOGI(TAG, "================================================");
    ESP_LOGI(TAG, "  ESP32-S3 SIM7670G 4G Network Gateway");
    ESP_LOGI(TAG, "  USB RNDIS WAN + Dedicated UART1 AT/GNSS + WebUI");
    ESP_LOGI(TAG, "================================================");

    /* 1. Initialize NVS */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ESP_ERROR_CHECK(nvs_flash_init());
    }

    /* 2. Initialize TCP/IP stack and default event loop */
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());

    /* 2b. Initialize onboard peripherals (MAX17048 battery, WS2812B LED, GY-521 MPU-6050) */
    battery_monitor_init();
    status_led_init();
    mpu6050_init();

    /* 3. Load Wi-Fi SoftAP configuration from NVS and start SoftAP + NAPT */
    modem_http_get_nvs_wifi_config(&s_wifi_config);
    app_wifi_main(&s_wifi_config);

    /* 4. Start Web Administration Interface (HTTP server + SPIFFS) */
#if CONFIG_EXAMPLE_ENABLE_WEB_ROUTER
    ESP_ERROR_CHECK(modem_http_init(&s_wifi_config));
    ESP_LOGI(TAG, "Web Admin UI available at http://%s (default login: %s / %s)",
             CONFIG_SERVER_IP, CONFIG_EXAMPLE_WEB_USERNAME, CONFIG_EXAMPLE_WEB_PASSWORD);
#endif

    /* 5. Start Modem Manager (GPIO33 power, UART1 AT/GNSS, persistent USB RNDIS + watchdog) */
    modem_manager_register_ip_cb(on_wan_ip_changed);
    ESP_ERROR_CHECK(modem_manager_init());

    /* 6. Start Trip & Telemetry Logger (LittleFS queue + HTTP/HTTPS periodic push) */
    ESP_ERROR_CHECK(trip_logger_init());

    ESP_LOGI(TAG, "Gateway initialization complete.");
}
