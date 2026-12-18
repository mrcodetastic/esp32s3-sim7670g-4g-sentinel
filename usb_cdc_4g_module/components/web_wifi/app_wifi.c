/*
 * SPDX-FileCopyrightText: 2022-2026 Espressif Systems (Shanghai) CO LTD
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "sdkconfig.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_netif.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "nvs_flash.h"
#include "lwip/err.h"
#include "lwip/sys.h"
#include "lwip/ip_addr.h"
#include "lwip/opt.h"
#include "lwip/lwip_napt.h"
#include "dhcpserver/dhcpserver.h"
#include "app_wifi.h"

#define EXAMPLE_ESP_MAXIMUM_RETRY  CONFIG_ESP_MAXIMUM_RETRY
#define EXAMPLE_IP_ADDR            CONFIG_SERVER_IP

static const char *TAG = "app_wifi";

static int s_retry_num = 0;
static esp_netif_t *wifi_ap_netif = NULL;
static esp_netif_t *wifi_sta_netif = NULL;
static uint32_t s_last_dhcps_dns = 0;

static void enable_softap_napt(void)
{
#if IP_NAPT
    if (wifi_ap_netif) {
        esp_err_t err = esp_netif_napt_enable(wifi_ap_netif);
        if (err == ESP_OK) {
            esp_netif_ip_info_t ip = {0};
            esp_netif_get_ip_info(wifi_ap_netif, &ip);
            ESP_LOGI(TAG, "IP NAPT enabled on SoftAP (" IPSTR ")", IP2STR(&ip.ip));
        } else {
            ESP_LOGW(TAG, "esp_netif_napt_enable failed: %s", esp_err_to_name(err));
        }
    }
#endif
}

static void event_handler(void *arg, esp_event_base_t event_base,
                          int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        if (s_retry_num < EXAMPLE_ESP_MAXIMUM_RETRY) {
            esp_wifi_connect();
            s_retry_num++;
            ESP_LOGI(TAG, "Retry connecting to STA AP (%d/%d)", s_retry_num, EXAMPLE_ESP_MAXIMUM_RETRY);
        }
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *event = (wifi_event_ap_staconnected_t *)event_data;
        ESP_LOGI(TAG, "Station " MACSTR " joined, AID=%d", MAC2STR(event->mac), event->aid);
        enable_softap_napt();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *event = (wifi_event_ap_stadisconnected_t *)event_data;
        ESP_LOGI(TAG, "Station " MACSTR " left, AID=%d", MAC2STR(event->mac), event->aid);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "STA got IP: " IPSTR, IP2STR(&event->ip_info.ip));
        s_retry_num = 0;
    }
}

void app_wifi_sync_upstream_dns(const esp_netif_dns_info_t *dns)
{
    if (!wifi_ap_netif) {
        return;
    }
    esp_netif_dns_info_t apply_dns = {0};
    if (dns && dns->ip.u_addr.ip4.addr != 0) {
        apply_dns = *dns;
    } else {
        apply_dns.ip.u_addr.ip4.addr = ipaddr_addr("8.8.8.8");
        apply_dns.ip.type = IPADDR_TYPE_V4;
    }

    if (s_last_dhcps_dns == apply_dns.ip.u_addr.ip4.addr) {
        enable_softap_napt();
        return;
    }

    /* Do not bounce the SoftAP DHCP server while a client is connected (restarting dhcps
     * mid-session wipes active leases and triggers Windows NLA to spawn "SSID 2" profiles). */
    wifi_sta_list_t sta_list = {0};
    if (s_last_dhcps_dns != 0 && esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK && sta_list.num > 0) {
        ESP_LOGI(TAG, "SoftAP has %d connected client(s) — keeping existing DHCP DNS to avoid lease disruption",
                 sta_list.num);
        enable_softap_napt();
        return;
    }

    dhcps_offer_t dhcps_dns_value = OFFER_DNS;
    esp_netif_dhcps_stop(wifi_ap_netif);
    esp_netif_dhcps_option(wifi_ap_netif, ESP_NETIF_OP_SET, ESP_NETIF_DOMAIN_NAME_SERVER,
                           &dhcps_dns_value, sizeof(dhcps_dns_value));
    esp_netif_set_dns_info(wifi_ap_netif, ESP_NETIF_DNS_MAIN, &apply_dns);
    esp_netif_dhcps_start(wifi_ap_netif);
    s_last_dhcps_dns = apply_dns.ip.u_addr.ip4.addr;

    ESP_LOGI(TAG, "SoftAP DHCP DNS synced to " IPSTR, IP2STR(&apply_dns.ip.u_addr.ip4));
    enable_softap_napt();
}

static void wifi_init_softap(esp_netif_t *wifi_netif, const modem_wifi_config_t *config)
{
    if (strcmp(EXAMPLE_IP_ADDR, "192.168.4.1") != 0) {
        esp_netif_ip_info_t ip;
        memset(&ip, 0, sizeof(esp_netif_ip_info_t));
        ip.ip.addr = ipaddr_addr(EXAMPLE_IP_ADDR);
        ip.gw.addr = ipaddr_addr(EXAMPLE_IP_ADDR);
        ip.netmask.addr = ipaddr_addr("255.255.255.0");
        ESP_ERROR_CHECK(esp_netif_dhcps_stop(wifi_netif));
        ESP_ERROR_CHECK(esp_netif_set_ip_info(wifi_netif, &ip));
        ESP_ERROR_CHECK(esp_netif_dhcps_start(wifi_netif));
    }

    /* Configure initial DNS server to 8.8.8.8 (updated automatically when PPP connects) */
    app_wifi_sync_upstream_dns(NULL);

    wifi_config_t wifi_config;
    memset(&wifi_config, 0, sizeof(wifi_config_t));
    snprintf((char *)wifi_config.ap.ssid, sizeof(wifi_config.ap.ssid), "%s", config->ap_ssid);
    wifi_config.ap.ssid_len = strlen((char *)wifi_config.ap.ssid);
    snprintf((char *)wifi_config.ap.password, sizeof(wifi_config.ap.password), "%s", config->ap_password);
    wifi_config.ap.max_connection = config->max_connection > 0 ? config->max_connection : 10;
    wifi_config.ap.ssid_hidden = config->ssid_hidden ? 1 : 0;
    wifi_config.ap.channel = (config->channel >= 1 && config->channel <= 13) ? config->channel : 6;
    wifi_config.ap.authmode = config->authmode;
    if (strlen(config->ap_password) < 8) {
        wifi_config.ap.authmode = WIFI_AUTH_OPEN;
        wifi_config.ap.password[0] = '\0';
    } else if (wifi_config.ap.authmode == WIFI_AUTH_WPA2_PSK) {
        /* Pure WPA2-PSK (AES/CCMP) with PMF disabled avoids Windows 11 Intel Wi-Fi
         * 802.11w/SA-Query "connected, no data" issues after an ESP32 sleep/reboot. */
        wifi_config.ap.pairwise_cipher = WIFI_CIPHER_TYPE_CCMP;
        wifi_config.ap.pmf_cfg.capable = false;
        wifi_config.ap.pmf_cfg.required = false;
    }

    ESP_ERROR_CHECK(esp_wifi_set_config(ESP_IF_WIFI_AP, &wifi_config));
    esp_wifi_set_bandwidth(ESP_IF_WIFI_AP, config->bandwidth);

    ESP_LOGI(TAG, "SoftAP ready: SSID=\"%s\" ch=%d auth=%d hidden=%d",
             config->ap_ssid, wifi_config.ap.channel, wifi_config.ap.authmode, wifi_config.ap.ssid_hidden);
}

static void wifi_init_sta(esp_netif_t *wifi_netif, const modem_wifi_config_t *config)
{
    wifi_config_t wifi_config;
    memset(&wifi_config, 0, sizeof(wifi_config_t));
    snprintf((char *)wifi_config.sta.ssid, sizeof(wifi_config.sta.ssid), "%s", config->sta_ssid);
    snprintf((char *)wifi_config.sta.password, sizeof(wifi_config.sta.password), "%s", config->sta_password);
    ESP_ERROR_CHECK(esp_wifi_set_config(ESP_IF_WIFI_STA, &wifi_config));
    ESP_LOGI(TAG, "STA configured for SSID=\"%s\"", config->sta_ssid);
}

void app_wifi_main(const modem_wifi_config_t *config)
{
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    wifi_mode_t mode = WIFI_MODE_NULL;
    if (config->mode == WIFI_MODE_APSTA) {
        mode = WIFI_MODE_APSTA;
        wifi_ap_netif = esp_netif_create_default_wifi_ap();
        wifi_sta_netif = esp_netif_create_default_wifi_sta();
    } else if (config->mode == WIFI_MODE_AP) {
        mode = WIFI_MODE_AP;
        wifi_ap_netif = esp_netif_create_default_wifi_ap();
    } else if (config->mode == WIFI_MODE_STA) {
        mode = WIFI_MODE_STA;
        wifi_sta_netif = esp_netif_create_default_wifi_sta();
    }

    if (mode == WIFI_MODE_NULL) {
        ESP_LOGW(TAG, "Neither AP nor STA configured. Wi-Fi will remain off.");
        return;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, ESP_EVENT_ANY_ID, &event_handler, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(mode));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));

    if (mode & WIFI_MODE_AP) {
        wifi_init_softap(wifi_ap_netif, config);
    }
    if (mode & WIFI_MODE_STA) {
        wifi_init_sta(wifi_sta_netif, config);
    }

    ESP_ERROR_CHECK(esp_wifi_start());
    enable_softap_napt();
}

esp_netif_t *app_wifi_get_sta_netif(void)
{
    return wifi_sta_netif;
}

esp_netif_t *app_wifi_get_ap_netif(void)
{
    return wifi_ap_netif;
}
