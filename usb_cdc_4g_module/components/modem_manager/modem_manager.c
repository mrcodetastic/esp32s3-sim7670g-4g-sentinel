/*
 * Modem Manager Implementation
 *
 * Dedicated UART1 (TX=GPIO18, RX=GPIO17) for continuous AT management & GNSS
 * Native USB Host (GPIO19/20) for persistent 4G RNDIS Ethernet/DHCP data connectivity
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <sys/socket.h>
#include <netdb.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

#include "driver/uart.h"
#include "driver/gpio.h"
#include "esp_check.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "lwip/ip_addr.h"
#include "lwip/netif.h"
#include "lwip/stats.h"
#include "lwip/tcpip.h"
#include "ping/ping_sock.h"

#include "iot_eth.h"
#include "iot_eth_netif_glue.h"
#include "iot_usbh_cdc.h"
#include "iot_usbh_rndis.h"

#include "modem_manager.h"
#include "status_led.h"

static const char *TAG = "modem_mgr";

#define NVS_NAMESPACE_MODEM "modem_cfg"

#define UART_RX_BUF_SIZE    2048
#define UART_TX_BUF_SIZE    512

#define WATCHDOG_RECONNECT_BIT  BIT0
#define WATCHDOG_GOT_IP_BIT     BIT1
#define WATCHDOG_LOST_IP_BIT    BIT2
#define WATCHDOG_USB_DISC_BIT   BIT4

/* USB IAD descriptor constants for RNDIS auto-detection (matches iot_usbh_rndis_descriptor.c) */
#define RNDIS_IAD_SUBCLASS_COMMON  0x04
#define RNDIS_IAD_PROTO_RNDIS      0x01
#define RNDIS_WL_SUBCLASS_RF       0x01
#define RNDIS_WL_PROTO_RNDIS       0x03

/* Known SIMCom / Qualcomm RNDIS USB IDs for Web UI identification.
 * iot_usbh_rndis itself matches any attached USB device exposing a valid RNDIS IAD. */
typedef struct {
    uint16_t vid;
    uint16_t pid;
    const char *name;
} rndis_known_usb_id_t;

static const rndis_known_usb_id_t s_known_usb_id_list[] = {
    {0x05C6, 0x9330, "SIMCOM SIM7670G-MNGV RNDIS (05C6:9330)"},
    {0x1E0E, 0x9011, "SIMCOM SIM7670G / A7670 RNDIS (9011)"},
    {0x1E0E, 0x9001, "SIMCOM SIM7600 / SIM7670 (9001)"},
    {0x1E0E, 0x901E, "SIMCOM SIM7670G / A7670 (901E)"},
    {0x1E0E, 0x9018, "SIMCOM SIM7670G / A7670 (9018)"},
    {0, 0, NULL},
};

/* Wildcard match list for iot_usbh_rndis (auto-detects RNDIS IAD on any SIM7670G revision) */
static const usb_device_match_id_t s_rndis_match_id_list[] = {
    {
        .match_flags = USB_DEVICE_ID_MATCH_VENDOR | USB_DEVICE_ID_MATCH_PRODUCT,
        .idVendor = USB_DEVICE_VENDOR_ANY,
        .idProduct = USB_DEVICE_PRODUCT_ANY,
    },
    {0},
};

static SemaphoreHandle_t s_uart_mutex = NULL;
static SemaphoreHandle_t s_state_mutex = NULL;
static EventGroupHandle_t s_watchdog_evg = NULL;

static modem_settings_t s_settings;
static modem_status_t s_status;
static int64_t s_ppp_connected_since_us = 0;
static iot_eth_driver_t *s_rndis_drv = NULL;
static iot_eth_handle_t s_eth_handle = NULL;
static iot_eth_netif_glue_handle_t s_eth_glue = NULL;
static esp_netif_t *s_rndis_netif = NULL;
static bool s_gnss_powered = false;
static modem_ppp_ip_cb_t s_ip_cb = NULL;

/* GNSS Location Ring Buffer (placed in PSRAM when available) */
static modem_location_t s_current_loc = {0};
EXT_RAM_BSS_ATTR static modem_location_t s_loc_history[MODEM_MAX_LOCATION_HISTORY];
static size_t s_loc_head = 0;   /* next write index */
static size_t s_loc_count = 0;  /* number of stored items */

/* Enumerated USB Host devices (captured via wildcard usbh_cdc event callback) */
static modem_usb_dev_info_t s_usb_devices[MODEM_MAX_USB_DEVICES];

static void usb_enum_event_cb(usbh_cdc_device_event_t event, usbh_cdc_device_event_data_t *event_data, void *user_ctx)
{
    (void)user_ctx;
    if (!event_data || !s_state_mutex) {
        return;
    }

    if (event == CDC_HOST_DEVICE_EVENT_CONNECTED) {
        const usb_device_desc_t *dd = event_data->new_dev.device_desc;
        const usb_config_desc_t *cd = event_data->new_dev.active_config_desc;
        uint8_t addr = event_data->new_dev.dev_addr;

        modem_usb_dev_info_t info;
        memset(&info, 0, sizeof(info));
        info.connected = true;
        info.dev_addr = addr;
        info.matched_ppp_itf = -1;

        if (dd) {
            info.vid = dd->idVendor;
            info.pid = dd->idProduct;
            info.bcd_usb = dd->bcdUSB;
            info.bcd_device = dd->bcdDevice;
            info.dev_class = dd->bDeviceClass;
            info.dev_subclass = dd->bDeviceSubClass;
            info.dev_protocol = dd->bDeviceProtocol;
            info.num_configs = dd->bNumConfigurations;

            for (size_t i = 0; s_known_usb_id_list[i].name != NULL; i++) {
                if (s_known_usb_id_list[i].vid == dd->idVendor &&
                    s_known_usb_id_list[i].pid == dd->idProduct) {
                    strlcpy(info.matched_name, s_known_usb_id_list[i].name, sizeof(info.matched_name));
                    break;
                }
            }
        }

        if (cd && cd->wTotalLength >= sizeof(usb_config_desc_t)) {
            const uint8_t *buf = (const uint8_t *)cd;
            size_t total_len = cd->wTotalLength;
            size_t offset = 0;
            int cur_intf = -1;

            while (offset + 2 <= total_len) {
                uint8_t bLength = buf[offset];
                uint8_t bDescType = buf[offset + 1];
                if (bLength < 2 || offset + bLength > total_len) {
                    break;
                }
                if (bDescType == USB_B_DESCRIPTOR_TYPE_INTERFACE_ASSOCIATION && bLength >= sizeof(usb_iad_desc_t)) {
                    const usb_iad_desc_t *iad = (const usb_iad_desc_t *)(buf + offset);
                    if (iad->bInterfaceCount == 2 &&
                        (((iad->bFunctionClass == USB_CLASS_WIRELESS_CONTROLLER) &&
                          (iad->bFunctionSubClass == RNDIS_WL_SUBCLASS_RF) &&
                          (iad->bFunctionProtocol == RNDIS_WL_PROTO_RNDIS)) ||
                         ((iad->bFunctionClass == USB_CLASS_MISC) &&
                          (iad->bFunctionSubClass == RNDIS_IAD_SUBCLASS_COMMON) &&
                          (iad->bFunctionProtocol == RNDIS_IAD_PROTO_RNDIS)))) {
                        info.matched_modem = true;
                        info.matched_ppp_itf = iad->bFirstInterface;
                        if (info.matched_name[0] == '\0') {
                            strlcpy(info.matched_name, "Generic USB RNDIS Device", sizeof(info.matched_name));
                        }
                    }
                } else if (bDescType == USB_B_DESCRIPTOR_TYPE_INTERFACE && bLength >= sizeof(usb_intf_desc_t)) {
                    const usb_intf_desc_t *id = (const usb_intf_desc_t *)(buf + offset);
                    if (info.num_interfaces < MODEM_MAX_USB_INTERFACES) {
                        cur_intf = info.num_interfaces++;
                        modem_usb_intf_info_t *dst = &info.interfaces[cur_intf];
                        dst->intf_num = id->bInterfaceNumber;
                        dst->alt_setting = id->bAlternateSetting;
                        dst->intf_class = id->bInterfaceClass;
                        dst->intf_subclass = id->bInterfaceSubClass;
                        dst->intf_protocol = id->bInterfaceProtocol;
                        dst->num_endpoints = 0;
                    } else {
                        cur_intf = -1;
                    }
                } else if (bDescType == USB_B_DESCRIPTOR_TYPE_ENDPOINT && bLength >= sizeof(usb_ep_desc_t) && cur_intf >= 0) {
                    const usb_ep_desc_t *ep = (const usb_ep_desc_t *)(buf + offset);
                    modem_usb_intf_info_t *dst = &info.interfaces[cur_intf];
                    if (dst->num_endpoints < MODEM_MAX_USB_ENDPOINTS) {
                        modem_usb_ep_info_t *ep_dst = &dst->endpoints[dst->num_endpoints++];
                        ep_dst->addr = ep->bEndpointAddress;
                        ep_dst->attr = ep->bmAttributes;
                        ep_dst->max_pkt_size = ep->wMaxPacketSize;
                    }
                }
                offset += bLength;
            }
        }

        if (!info.matched_modem) {
            ESP_LOGW(TAG, "USB device 0x%04X:0x%04X has no RNDIS IAD interface — ensure modem USB mode is set to RNDIS",
                     info.vid, info.pid);
        }

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        int slot = -1;
        for (int i = 0; i < MODEM_MAX_USB_DEVICES; i++) {
            if (s_usb_devices[i].connected && s_usb_devices[i].dev_addr == addr) {
                slot = i;
                break;
            }
            if (!s_usb_devices[i].connected && slot < 0) {
                slot = i;
            }
        }
        if (slot >= 0) {
            s_usb_devices[slot] = info;
        }
        xSemaphoreGive(s_state_mutex);

        ESP_LOGI(TAG, "USB Host enumerated addr=%u VID=0x%04X PID=0x%04X (%u interfaces, %s)",
                 info.dev_addr, info.vid, info.pid, info.num_interfaces,
                 info.matched_modem ? info.matched_name : "UNMATCHED");
    } else if (event == CDC_HOST_DEVICE_EVENT_DISCONNECTED) {
        uint8_t addr = event_data->dev_gone.dev_addr;
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        for (int i = 0; i < MODEM_MAX_USB_DEVICES; i++) {
            if (s_usb_devices[i].connected && s_usb_devices[i].dev_addr == addr) {
                memset(&s_usb_devices[i], 0, sizeof(s_usb_devices[i]));
            }
        }
        xSemaphoreGive(s_state_mutex);
    }
}

/* --------------------------------------------------------------------------
 * Utility Helpers
 * -------------------------------------------------------------------------- */
const char *modem_manager_ppp_state_str(modem_ppp_state_t state)
{
    switch (state) {
    case MODEM_PPP_STATE_DISCONNECTED: return "disconnected";
    case MODEM_PPP_STATE_CONNECTING:   return "connecting";
    case MODEM_PPP_STATE_CONNECTED:    return "connected";
    case MODEM_PPP_STATE_RECONNECTING: return "reconnecting";
    case MODEM_PPP_STATE_ERROR:        return "error";
    default:                           return "unknown";
    }
}

const char *modem_manager_reg_stat_str(int stat)
{
    switch (stat) {
    case 0:  return "Not registered";
    case 1:  return "Registered (home)";
    case 2:  return "Searching";
    case 3:  return "Denied";
    case 4:  return "Unknown";
    case 5:  return "Registered (roaming)";
    case 6:  return "SMS only (home)";
    case 11: return "Emergency only";
    default: return "Unknown";
    }
}

static const char *cnsmod_mode_str(int mode)
{
    switch (mode) {
    case 0:  return "No Service";
    case 1:  return "GSM";
    case 2:  return "GPRS";
    case 3:  return "EGPRS (EDGE)";
    case 4:  return "WCDMA";
    case 5:  return "HSDPA";
    case 6:  return "HSUPA";
    case 7:  return "HSPA";
    case 8:  return "LTE";
    case 9:  return "TDS-CDMA";
    case 10: return "TDS-HSDPA";
    case 11: return "TDS-HSUPA";
    case 12: return "TDS-HSPA";
    case 13: return "CDMA";
    case 14: return "EVDO";
    case 15: return "HYBRID";
    case 23: return "eMTC";
    case 24: return "NB-IoT";
    default: return "Unknown";
    }
}

/* Must be called with s_state_mutex held */
static void sync_status_led_locked(void)
{
    status_led_state_t led_st = STATUS_LED_DISCONNECTED;
    switch (s_status.ppp_state) {
    case MODEM_PPP_STATE_CONNECTED:
        led_st = s_current_loc.valid ? STATUS_LED_4G_AND_GPS : STATUS_LED_4G_NO_GPS;
        break;
    case MODEM_PPP_STATE_CONNECTING:
    case MODEM_PPP_STATE_RECONNECTING:
        led_st = STATUS_LED_CONNECTING;
        break;
    case MODEM_PPP_STATE_ERROR:
        led_st = STATUS_LED_ERROR;
        break;
    case MODEM_PPP_STATE_DISCONNECTED:
    default:
        led_st = STATUS_LED_DISCONNECTED;
        break;
    }
    status_led_set_state(led_st);
}

static void trim_whitespace(char *s)
{
    if (!s || !*s) {
        return;
    }
    char *start = s;
    while (*start && (*start == ' ' || *start == '\t' || *start == '\r' || *start == '\n')) {
        start++;
    }
    if (start != s) {
        memmove(s, start, strlen(start) + 1);
    }
    size_t len = strlen(s);
    while (len > 0 && (s[len - 1] == ' ' || s[len - 1] == '\t' || s[len - 1] == '\r' || s[len - 1] == '\n')) {
        s[--len] = '\0';
    }
}

static double nmea_to_decimal_degrees(const char *coord_str, char hemi)
{
    double raw = strtod(coord_str, NULL);
    int degrees = (int)(raw / 100.0);
    double minutes = raw - ((double)degrees * 100.0);
    double decimal = (double)degrees + (minutes / 60.0);
    if (hemi == 'S' || hemi == 'W') {
        decimal = -decimal;
    }
    return decimal;
}

static int split_csv_fields(char *str, char *fields[], int max_fields)
{
    int count = 0;
    char *p = str;
    while (count < max_fields) {
        fields[count++] = p;
        char *comma = strchr(p, ',');
        if (!comma) {
            break;
        }
        *comma = '\0';
        p = comma + 1;
    }
    return count;
}

/* --------------------------------------------------------------------------
 * NVS Settings Persistence
 * -------------------------------------------------------------------------- */
static void load_settings_from_nvs(void)
{
    memset(&s_settings, 0, sizeof(s_settings));
#ifdef CONFIG_MODEM_DEFAULT_ENABLE_PDP
    s_settings.pdp_enable = true;
#else
    s_settings.pdp_enable = false;
#endif
    strlcpy(s_settings.apn, CONFIG_MODEM_DEFAULT_APN, sizeof(s_settings.apn));
    s_settings.auto_reconnect = true;
    s_settings.gnss_enable = true;
    s_settings.gps_poll_interval_sec = CONFIG_MODEM_DEFAULT_GPS_POLL_SEC;
    s_settings.gps_history_limit = CONFIG_MODEM_DEFAULT_GPS_HISTORY_MAX;

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE_MODEM, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint8_t u8 = 0;
    uint32_t u32 = 0;
    size_t len = sizeof(s_settings.apn);

    if (nvs_get_u8(h, "pdp_en", &u8) == ESP_OK) {
        s_settings.pdp_enable = (u8 != 0);
    }
    if (nvs_get_str(h, "apn", s_settings.apn, &len) != ESP_OK) {
        strlcpy(s_settings.apn, CONFIG_MODEM_DEFAULT_APN, sizeof(s_settings.apn));
    }
    if (nvs_get_u8(h, "apn_auth", &u8) == ESP_OK && u8 <= 2) {
        s_settings.apn_auth = u8;
    }
    len = sizeof(s_settings.apn_user);
    nvs_get_str(h, "apn_user", s_settings.apn_user, &len);
    len = sizeof(s_settings.apn_pass);
    nvs_get_str(h, "apn_pass", s_settings.apn_pass, &len);
    if (nvs_get_u8(h, "auto_reconn", &u8) == ESP_OK) {
        s_settings.auto_reconnect = (u8 != 0);
    }
    if (nvs_get_u8(h, "gnss_en", &u8) == ESP_OK) {
        s_settings.gnss_enable = (u8 != 0);
    }
    if (nvs_get_u32(h, "gps_poll", &u32) == ESP_OK && u32 >= 2 && u32 <= 3600) {
        s_settings.gps_poll_interval_sec = u32;
    }
    if (nvs_get_u32(h, "gps_hist", &u32) == ESP_OK && u32 >= 1 && u32 <= MODEM_MAX_LOCATION_HISTORY) {
        s_settings.gps_history_limit = u32;
    }
    nvs_close(h);
}

static esp_err_t save_settings_to_nvs(const modem_settings_t *cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE_MODEM, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    nvs_set_u8(h, "pdp_en", cfg->pdp_enable ? 1 : 0);
    nvs_set_str(h, "apn", cfg->apn);
    nvs_set_u8(h, "apn_auth", cfg->apn_auth);
    nvs_set_str(h, "apn_user", cfg->apn_user);
    nvs_set_str(h, "apn_pass", cfg->apn_pass);
    nvs_set_u8(h, "auto_reconn", cfg->auto_reconnect ? 1 : 0);
    nvs_set_u8(h, "gnss_en", cfg->gnss_enable ? 1 : 0);
    nvs_set_u32(h, "gps_poll", cfg->gps_poll_interval_sec);
    nvs_set_u32(h, "gps_hist", cfg->gps_history_limit);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

/* --------------------------------------------------------------------------
 * Hardware Power & Dedicated UART1 AT Interface
 * -------------------------------------------------------------------------- */
static void board_modem_power_set(bool on)
{
#if CONFIG_MODEM_POWER_GPIO >= 0
    /* On Waveshare ESP32-S3-SIM7670G-4G, GPIO33 drives N-MOS M2A -> P-MOS M2B (HIGH = VVBAT ON, LOW = OFF) */
    gpio_set_level(CONFIG_MODEM_POWER_GPIO, on ? 1 : 0);
    ESP_LOGI(TAG, "Modem VVBAT power GPIO%d -> %s", CONFIG_MODEM_POWER_GPIO, on ? "ON (HIGH)" : "OFF (LOW)");
#endif
}

static void board_modem_gpio_init(bool initial_power_on)
{
#if CONFIG_MODEM_POWER_GPIO >= 0
    gpio_config_t pwr_conf = {
        .pin_bit_mask = BIT64(CONFIG_MODEM_POWER_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&pwr_conf));
    board_modem_power_set(initial_power_on);
#endif

#if CONFIG_MODEM_UART_DTR_GPIO >= 0
    /* Keep DTR LOW so SIM7670G UART stays active (does not enter sleep) */
    gpio_config_t dtr_conf = {
        .pin_bit_mask = BIT64(CONFIG_MODEM_UART_DTR_GPIO),
        .mode = GPIO_MODE_OUTPUT,
        .pull_up_en = GPIO_PULLUP_DISABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&dtr_conf));
    gpio_set_level(CONFIG_MODEM_UART_DTR_GPIO, 0);
#endif

#if CONFIG_MODEM_UART_RI_GPIO >= 0
    gpio_config_t ri_conf = {
        .pin_bit_mask = BIT64(CONFIG_MODEM_UART_RI_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    ESP_ERROR_CHECK(gpio_config(&ri_conf));
#endif
}

static esp_err_t modem_uart_init(void)
{
    uart_config_t uart_cfg = {
        .baud_rate = CONFIG_MODEM_UART_BAUD_RATE,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    ESP_RETURN_ON_ERROR(uart_driver_install(CONFIG_MODEM_UART_NUM, UART_RX_BUF_SIZE, UART_TX_BUF_SIZE, 0, NULL, 0),
                        TAG, "UART%d driver install failed", CONFIG_MODEM_UART_NUM);
    ESP_RETURN_ON_ERROR(uart_param_config(CONFIG_MODEM_UART_NUM, &uart_cfg),
                        TAG, "UART%d param config failed", CONFIG_MODEM_UART_NUM);
    ESP_RETURN_ON_ERROR(uart_set_pin(CONFIG_MODEM_UART_NUM,
                                     CONFIG_MODEM_UART_TX_GPIO,
                                     CONFIG_MODEM_UART_RX_GPIO,
                                     UART_PIN_NO_CHANGE,
                                     UART_PIN_NO_CHANGE),
                        TAG, "UART%d set pin failed", CONFIG_MODEM_UART_NUM);

    ESP_LOGI(TAG, "Dedicated Modem AT UART%d initialized (TX=GPIO%d, RX=GPIO%d, %d baud)",
             CONFIG_MODEM_UART_NUM, CONFIG_MODEM_UART_TX_GPIO, CONFIG_MODEM_UART_RX_GPIO, CONFIG_MODEM_UART_BAUD_RATE);
    return ESP_OK;
}

static bool buffer_has_final_result(const char *buf, esp_err_t *out_res)
{
    /* Check standard 3GPP AT final result codes on line boundaries */
    const char *p = buf;
    while (p && *p) {
        while (*p == '\r' || *p == '\n') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        const char *eol = p;
        while (*eol && *eol != '\r' && *eol != '\n') {
            eol++;
        }
        size_t line_len = (size_t)(eol - p);
        if (*eol == '\r' || *eol == '\n') {
            if (line_len == 2 && strncmp(p, "OK", 2) == 0) {
                *out_res = ESP_OK;
                return true;
            }
            if ((line_len == 5 && strncmp(p, "ERROR", 5) == 0) ||
                strncmp(p, "+CME ERROR:", 11) == 0 ||
                strncmp(p, "+CMS ERROR:", 11) == 0 ||
                (line_len == 10 && strncmp(p, "NO CARRIER", 10) == 0)) {
                *out_res = ESP_FAIL;
                return true;
            }
        }
        p = eol;
    }
    return false;
}

esp_err_t modem_manager_send_at(const char *cmd, char *resp_buf, size_t resp_buf_len,
                                uint32_t timeout_ms, uint32_t *elapsed_ms)
{
    if (!cmd || !s_uart_mutex) {
        return ESP_ERR_INVALID_ARG;
    }
    if (timeout_ms == 0) {
        timeout_ms = 2000;
    }
    if (resp_buf && resp_buf_len > 0) {
        resp_buf[0] = '\0';
    }

    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(timeout_ms + 2000)) != pdTRUE) {
        return ESP_ERR_TIMEOUT;
    }

    int64_t start_us = esp_timer_get_time();

    /* Drain any unsolicited URC bytes before issuing the command */
    uart_flush_input(CONFIG_MODEM_UART_NUM);

    uart_write_bytes(CONFIG_MODEM_UART_NUM, cmd, strlen(cmd));
    uart_write_bytes(CONFIG_MODEM_UART_NUM, "\r\n", 2);

    /* Static discard buffer protected by s_uart_mutex (avoids 1 KB stack allocation per caller) */
    static char s_discard_buf[1024];
    char *dst = (resp_buf && resp_buf_len > 1) ? resp_buf : s_discard_buf;
    size_t dst_cap = (resp_buf && resp_buf_len > 1) ? resp_buf_len : sizeof(s_discard_buf);
    size_t total = 0;
    dst[0] = '\0';

    esp_err_t final_res = ESP_ERR_TIMEOUT;
    int64_t deadline_us = start_us + ((int64_t)timeout_ms * 1000LL);

    while (esp_timer_get_time() < deadline_us) {
        size_t avail = dst_cap - 1 - total;
        if (avail == 0) {
            break;
        }
        int r = uart_read_bytes(CONFIG_MODEM_UART_NUM, (uint8_t *)(dst + total), avail, pdMS_TO_TICKS(40));
        if (r > 0) {
            total += (size_t)r;
            dst[total] = '\0';
            if (buffer_has_final_result(dst, &final_res)) {
                break;
            }
        }
    }

    int64_t end_us = esp_timer_get_time();
    if (elapsed_ms) {
        *elapsed_ms = (uint32_t)((end_us - start_us) / 1000LL);
    }

    /* Strip leading echoed command line if echo was on */
    size_t cmd_len = strlen(cmd);
    if (cmd_len > 0 && strncmp(dst, cmd, cmd_len) == 0 &&
        (dst[cmd_len] == '\r' || dst[cmd_len] == '\n')) {
        char *after = dst + cmd_len;
        while (*after == '\r' || *after == '\n') {
            after++;
        }
        memmove(dst, after, strlen(after) + 1);
    }
    trim_whitespace(dst);

    xSemaphoreGive(s_uart_mutex);
    return final_res;
}

/* --------------------------------------------------------------------------
 * AT Response Parsers (run over UART1)
 * -------------------------------------------------------------------------- */
static void extract_first_data_line(const char *resp, char *out, size_t out_len)
{
    out[0] = '\0';
    const char *p = resp;
    while (p && *p) {
        while (*p == '\r' || *p == '\n' || *p == ' ') {
            p++;
        }
        if (*p == '\0') {
            break;
        }
        const char *eol = p;
        while (*eol && *eol != '\r' && *eol != '\n') {
            eol++;
        }
        size_t len = (size_t)(eol - p);
        if (len > 0 && !(len == 2 && strncmp(p, "OK", 2) == 0) &&
            !(len == 5 && strncmp(p, "ERROR", 5) == 0)) {
            size_t copy_len = (len < out_len - 1) ? len : (out_len - 1);
            memcpy(out, p, copy_len);
            out[copy_len] = '\0';
            trim_whitespace(out);
            return;
        }
        p = eol;
    }
}

static void query_modem_static_info(void)
{
    char resp[256];
    char line[64];

    if (modem_manager_send_at("AT+CGMI", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        extract_first_data_line(resp, line, sizeof(line));
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.manufacturer, line, sizeof(s_status.manufacturer));
        xSemaphoreGive(s_state_mutex);
    }
    if (modem_manager_send_at("AT+CGMM", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        extract_first_data_line(resp, line, sizeof(line));
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.model, line, sizeof(s_status.model));
        xSemaphoreGive(s_state_mutex);
    }
    if (modem_manager_send_at("AT+CGMR", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        extract_first_data_line(resp, line, sizeof(line));
        const char *p = strstr(line, "+CGMR:");
        if (p) {
            p += 6;
            while (*p == ' ') p++;
        } else {
            p = line;
        }
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.revision, p, sizeof(s_status.revision));
        xSemaphoreGive(s_state_mutex);
    }
    if (modem_manager_send_at("AT+CGSN", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        extract_first_data_line(resp, line, sizeof(line));
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.imei, line, sizeof(s_status.imei));
        xSemaphoreGive(s_state_mutex);
    }
    if (modem_manager_send_at("AT+CIMI", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        extract_first_data_line(resp, line, sizeof(line));
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.imsi, line, sizeof(s_status.imsi));
        xSemaphoreGive(s_state_mutex);
    }
    if (modem_manager_send_at("AT+CICCID", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+ICCID:");
        if (p) {
            p += 7;
            while (*p == ' ') p++;
            char iccid[24] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && p[i] != ' ' && i < sizeof(iccid) - 1) {
                iccid[i] = p[i];
                i++;
            }
            iccid[i] = '\0';
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.iccid, iccid, sizeof(s_status.iccid));
            xSemaphoreGive(s_state_mutex);
        }
    }
    /* Ensure SMS text mode is configured on UART1 */
    modem_manager_send_at("AT+CMGF=1", resp, sizeof(resp), 2000, NULL);

    ESP_LOGI(TAG, "Modem info (UART1): %s %s | Rev: %s | IMEI: %s | ICCID: %s",
             s_status.manufacturer, s_status.model, s_status.revision, s_status.imei, s_status.iccid);
}

static void poll_cellular_telemetry(void)
{
    char resp[256];

    /* 1. Signal quality: AT+CSQ -> +CSQ: <rssi>,<ber> */
    if (modem_manager_send_at("AT+CSQ", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CSQ:");
        if (p) {
            int rssi = 99, ber = 99;
            if (sscanf(p + 5, " %d,%d", &rssi, &ber) == 2) {
                int dbm = (rssi >= 0 && rssi <= 31) ? (-113 + 2 * rssi) : 0;
                int pct = (rssi >= 0 && rssi <= 31) ? ((rssi * 100) / 31) : 0;
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.rssi = rssi;
                s_status.ber = ber;
                s_status.rssi_dbm = dbm;
                s_status.signal_pct = pct;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2. EPS Registration: AT+CEREG? -> +CEREG: <n>,<stat> */
    if (modem_manager_send_at("AT+CEREG?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CEREG:");
        if (p) {
            int n = 0, stat = 0;
            if (sscanf(p + 7, " %d,%d", &n, &stat) == 2) {
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.cereg_stat = stat;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2b. GPRS Network Registration (Section 5.2.1): AT+CGREG? -> +CGREG: <n>,<stat> */
    if (modem_manager_send_at("AT+CGREG?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGREG:");
        if (p) {
            int n = 0, stat = 0;
            if (sscanf(p + 7, " %d,%d", &n, &stat) == 2) {
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.cgreg_stat = stat;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2c. Packet Domain Attach (Section 5.2.3): AT+CGATT? -> +CGATT: <state> */
    if (modem_manager_send_at("AT+CGATT?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGATT:");
        if (p) {
            int st = 0;
            if (sscanf(p + 7, " %d", &st) == 1) {
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.cgatt_state = st;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2d. PDP Context Activate State (Section 5.2.4): AT+CGACT? -> +CGACT: 1,<state> */
    if (modem_manager_send_at("AT+CGACT?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGACT: 1,");
        if (!p) p = strstr(resp, "+CGACT:1,");
        if (p) {
            const char *comma = strchr(p, ',');
            if (comma) {
                int st = atoi(comma + 1);
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.pdp_active = st;
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2e. Active APN: prefer dynamic network-assigned APN via AT+CGCONTRDP=1, fallback to AT+CGDCONT? */
    bool got_dynamic_apn = false;
    if (modem_manager_send_at("AT+CGCONTRDP=1", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGCONTRDP:");
        if (p) {
            char line[160] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
                line[i] = p[i];
                i++;
            }
            line[i] = '\0';
            char *fields[8] = {0};
            int nf = split_csv_fields(line, fields, 8);
            if (nf >= 3 && fields[2][0]) {
                char *apn = fields[2];
                if (*apn == '"') apn++;
                size_t len = strlen(apn);
                if (len > 0 && apn[len - 1] == '"') apn[len - 1] = '\0';
                if (apn[0]) {
                    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                    strlcpy(s_status.active_apn, apn, sizeof(s_status.active_apn));
                    xSemaphoreGive(s_state_mutex);
                    got_dynamic_apn = true;
                }
            }
        }
    }
    if (!got_dynamic_apn && modem_manager_send_at("AT+CGDCONT?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGDCONT: 1,");
        if (!p) p = strstr(resp, "+CGDCONT:1,");
        if (p) {
            char line[128] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
                line[i] = p[i];
                i++;
            }
            line[i] = '\0';
            char *fields[6] = {0};
            int nf = split_csv_fields(line, fields, 6);
            if (nf >= 3) {
                char *apn = fields[2];
                if (*apn == '"') apn++;
                size_t len = strlen(apn);
                if (len > 0 && apn[len - 1] == '"') apn[len - 1] = '\0';
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                strlcpy(s_status.active_apn, apn[0] ? apn : "(auto)", sizeof(s_status.active_apn));
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2f. Modem PDP IP Address (Section 5.2.13): AT+CGPADDR -> +CGPADDR: 1,<ip> */
    if (modem_manager_send_at("AT+CGPADDR", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGPADDR:");
        if (p) {
            const char *comma = strchr(p, ',');
            if (comma) {
                comma++;
                while (*comma == ' ' || *comma == '"') comma++;
                char ip[40] = {0};
                size_t i = 0;
                while (comma[i] && comma[i] != '\r' && comma[i] != '\n' &&
                       comma[i] != '"' && comma[i] != ',' && i < sizeof(ip) - 1) {
                    ip[i] = comma[i];
                    i++;
                }
                ip[i] = '\0';
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                strlcpy(s_status.pdp_ip, ip, sizeof(s_status.pdp_ip));
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 2g. Network System Mode (Section 4.2.11): AT+CNSMOD? -> +CNSMOD: <n>,<stat> */
    if (modem_manager_send_at("AT+CNSMOD?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CNSMOD:");
        if (p) {
            int n = 0, mode = 0;
            if (sscanf(p + 8, " %d,%d", &n, &mode) == 2) {
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                strlcpy(s_status.cnsmod_mode, cnsmod_mode_str(mode), sizeof(s_status.cnsmod_mode));
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 3. Operator: AT+COPS? -> +COPS: <mode>,<format>,"<oper>",<AcT> */
    if (modem_manager_send_at("AT+COPS?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+COPS:");
        if (p) {
            const char *q1 = strchr(p, '"');
            const char *q2 = q1 ? strchr(q1 + 1, '"') : NULL;
            if (q1 && q2 && q2 > q1 + 1) {
                char oper[48] = {0};
                size_t len = (size_t)(q2 - q1 - 1);
                if (len >= sizeof(oper)) len = sizeof(oper) - 1;
                memcpy(oper, q1 + 1, len);
                oper[len] = '\0';
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                strlcpy(s_status.operator_name, oper, sizeof(s_status.operator_name));
                xSemaphoreGive(s_state_mutex);
            }
        }
    }

    /* 4. UE System Info: AT+CPSI? -> +CPSI: LTE,Online,MCC-MNC,TAC,SCellID,PCellID,Band,earfcn,dlbw,ulbw,RSRQ,RSRP,RSSI,RSSNR */
    if (modem_manager_send_at("AT+CPSI?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CPSI:");
        if (p) {
            p += 6;
            while (*p == ' ') p++;
            char line[128] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
                line[i] = p[i];
                i++;
            }
            line[i] = '\0';

            char raw_copy[128];
            strlcpy(raw_copy, line, sizeof(raw_copy));

            char *fields[14] = {0};
            int nf = split_csv_fields(line, fields, 14);
            char summary[48] = {0};
            char band[32] = {0};
            bool has_lte = false;
            int rsrp_dbm = 0;
            float rsrq_db = 0.0f;

            if (nf >= 7 && fields[6][0]) {
                strlcpy(band, fields[6], sizeof(band));
                snprintf(summary, sizeof(summary), "%s (%s)", fields[0], fields[6]);
            } else if (nf >= 2) {
                snprintf(summary, sizeof(summary), "%s %s", fields[0], fields[1]);
            } else if (nf >= 1) {
                strlcpy(summary, fields[0], sizeof(summary));
            }

            if (nf >= 12 && strncasecmp(fields[0], "LTE", 3) == 0 && fields[10][0] && fields[11][0]) {
                int raw_rsrq = atoi(fields[10]);
                int raw_rsrp = atoi(fields[11]);
                /* A76XX reports LTE RSRP/RSRQ in 0.1 dB/dBm units (e.g. -950 = -95.0 dBm, -110 = -11.0 dB) */
                rsrp_dbm = (raw_rsrp < -200) ? (raw_rsrp / 10) : raw_rsrp;
                rsrq_db = (raw_rsrq < -40) ? ((float)raw_rsrq / 10.0f) : (float)raw_rsrq;
                has_lte = true;
            }

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.access_tech, summary, sizeof(s_status.access_tech));
            strlcpy(s_status.band, band, sizeof(s_status.band));
            strlcpy(s_status.cpsi_raw, raw_copy, sizeof(s_status.cpsi_raw));
            s_status.has_lte_metrics = has_lte;
            s_status.rsrp_dbm = rsrp_dbm;
            s_status.rsrq_db = rsrq_db;
            xSemaphoreGive(s_state_mutex);
        }
    }

    /* 5. SIM status: AT+CPIN? */
    if (modem_manager_send_at("AT+CPIN?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CPIN:");
        if (p) {
            p += 6;
            while (*p == ' ') p++;
            char sim[32] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(sim) - 1) {
                sim[i] = p[i];
                i++;
            }
            sim[i] = '\0';
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.sim_status, sim, sizeof(s_status.sim_status));
            xSemaphoreGive(s_state_mutex);
        }
    }
}

static double parse_gnss_coord(const char *coord_str, char hemi)
{
    double raw = strtod(coord_str, NULL);
    double decimal;
    /* A76XX AT+CGNSSINFO may return ddmm.mmmm (|raw| > 180) or decimal degrees */
    if (fabs(raw) > 180.0) {
        int degrees = (int)(raw / 100.0);
        double minutes = raw - ((double)degrees * 100.0);
        decimal = (double)degrees + (minutes / 60.0);
    } else {
        decimal = raw;
    }
    if (hemi == 'S' || hemi == 'W') {
        decimal = -fabs(decimal);
    }
    return decimal;
}

static void poll_gnss_location(void)
{
    char resp[256];
    modem_location_t loc = {0};
    bool parsed = false;

    /* Prefer AT+CGNSSINFO for full fix mode, per-constellation SVs, and PDOP/HDOP/VDOP */
    if (modem_manager_send_at("AT+CGNSSINFO", resp, sizeof(resp), 3000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+CGNSSINFO:");
        if (p) {
            p += 11;
            while (*p == ' ') p++;
            char line[200] = {0};
            size_t i = 0;
            while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
                line[i] = p[i];
                i++;
            }
            line[i] = '\0';

            char *fields[20] = {0};
            int n = split_csv_fields(line, fields, 20);
            if (n >= 10) {
                loc.fix_mode = fields[0][0] ? atoi(fields[0]) : 0;
                loc.gps_svs = fields[1][0] ? atoi(fields[1]) : 0;
                loc.glonass_svs = fields[2][0] ? atoi(fields[2]) : 0;
                loc.beidou_svs = fields[3][0] ? atoi(fields[3]) : 0;

                /* Auto-detect 16-field (N/S at idx 5) vs 17-field with Galileo (N/S at idx 6) */
                int ns_idx = -1;
                if (n > 5 && (fields[5][0] == 'N' || fields[5][0] == 'S')) {
                    ns_idx = 5;
                } else if (n > 6 && (fields[6][0] == 'N' || fields[6][0] == 'S')) {
                    ns_idx = 6;
                    loc.galileo_svs = fields[4][0] ? atoi(fields[4]) : 0;
                }

                if (ns_idx > 0 && fields[ns_idx - 1][0] != '\0' && n > ns_idx + 2 && fields[ns_idx + 1][0] != '\0') {
                    loc.valid = true;
                    loc.latitude = parse_gnss_coord(fields[ns_idx - 1], fields[ns_idx][0]);
                    loc.longitude = parse_gnss_coord(fields[ns_idx + 1], fields[ns_idx + 2][0]);
                    if (n > ns_idx + 3 && fields[ns_idx + 3][0]) strlcpy(loc.date, fields[ns_idx + 3], sizeof(loc.date));
                    if (n > ns_idx + 4 && fields[ns_idx + 4][0]) strlcpy(loc.utc_time, fields[ns_idx + 4], sizeof(loc.utc_time));
                    if (n > ns_idx + 5 && fields[ns_idx + 5][0]) loc.altitude_m = strtof(fields[ns_idx + 5], NULL);
                    if (n > ns_idx + 6 && fields[ns_idx + 6][0]) loc.speed_knots = strtof(fields[ns_idx + 6], NULL);
                    if (n > ns_idx + 7 && fields[ns_idx + 7][0]) loc.course_deg = strtof(fields[ns_idx + 7], NULL);
                    if (n > ns_idx + 8 && fields[ns_idx + 8][0]) loc.pdop = strtof(fields[ns_idx + 8], NULL);
                    if (n > ns_idx + 9 && fields[ns_idx + 9][0]) loc.hdop = strtof(fields[ns_idx + 9], NULL);
                    if (n > ns_idx + 10 && fields[ns_idx + 10][0]) loc.vdop = strtof(fields[ns_idx + 10], NULL);
                    parsed = true;
                } else {
                    /* No fix yet — still update satellite counts & fix_mode=0 for UI visibility */
                    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                    s_current_loc.fix_mode = 0;
                    s_current_loc.gps_svs = loc.gps_svs;
                    s_current_loc.glonass_svs = loc.glonass_svs;
                    s_current_loc.beidou_svs = loc.beidou_svs;
                    s_current_loc.galileo_svs = loc.galileo_svs;
                    xSemaphoreGive(s_state_mutex);
                    return;
                }
            }
        }
    }

    /* Fallback to AT+CGPSINFO if AT+CGNSSINFO was unsupported */
    if (!parsed) {
        if (modem_manager_send_at("AT+CGPSINFO", resp, sizeof(resp), 3000, NULL) != ESP_OK) {
            return;
        }
        const char *p = strstr(resp, "+CGPSINFO:");
        if (!p) {
            return;
        }
        p += 10;
        while (*p == ' ') p++;

        char line[160] = {0};
        size_t i = 0;
        while (p[i] && p[i] != '\r' && p[i] != '\n' && i < sizeof(line) - 1) {
            line[i] = p[i];
            i++;
        }
        line[i] = '\0';

        char *fields[9] = {0};
        int n = split_csv_fields(line, fields, 9);
        if (n < 4 || fields[0][0] == '\0' || fields[2][0] == '\0') {
            return;
        }

        loc.valid = true;
        loc.fix_mode = 3;
        loc.latitude = nmea_to_decimal_degrees(fields[0], fields[1][0]);
        loc.longitude = nmea_to_decimal_degrees(fields[2], fields[3][0]);
        if (n > 4 && fields[4][0]) strlcpy(loc.date, fields[4], sizeof(loc.date));
        if (n > 5 && fields[5][0]) strlcpy(loc.utc_time, fields[5], sizeof(loc.utc_time));
        if (n > 6 && fields[6][0]) loc.altitude_m = strtof(fields[6], NULL);
        if (n > 7 && fields[7][0]) loc.speed_knots = strtof(fields[7], NULL);
        if (n > 8 && fields[8][0]) loc.course_deg = strtof(fields[8], NULL);
    }
    loc.uptime_sec = (uint32_t)(esp_timer_get_time() / 1000000LL);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool is_duplicate_utc = (s_current_loc.valid && loc.utc_time[0] != '\0' &&
                             strcmp(s_current_loc.utc_time, loc.utc_time) == 0 &&
                             strcmp(s_current_loc.date, loc.date) == 0);
    s_current_loc = loc;

    if (!is_duplicate_utc) {
        s_loc_history[s_loc_head] = loc;
        s_loc_head = (s_loc_head + 1) % MODEM_MAX_LOCATION_HISTORY;
        if (s_loc_count < MODEM_MAX_LOCATION_HISTORY) {
            s_loc_count++;
        }
    }
    sync_status_led_locked();
    xSemaphoreGive(s_state_mutex);

    ESP_LOGI(TAG, "[GPS] Fix: %.6f, %.6f | Alt=%.1fm | Spd=%.1fkn | UTC=%s",
             loc.latitude, loc.longitude, loc.altitude_m, loc.speed_knots, loc.utc_time);
}

/* --------------------------------------------------------------------------
 * Background UART1 Telemetry & GNSS Task (Never interrupts USB PPP)
 * -------------------------------------------------------------------------- */
/* Apply custom APN & PAP/CHAP credentials via clean LTE detach/re-attach (AT+CFUN=0 -> CGDCONT -> CGAUTH -> CFUN=1).
 * ONLY invoked when the user has explicitly enabled Custom PDP Context with a non-empty APN. */
static void apply_custom_pdp_reattach(const modem_settings_t *cfg)
{
    if (!cfg || !cfg->pdp_enable || !cfg->apn[0]) {
        return;
    }
    char cmd[160];
    char resp[128];

    ESP_LOGI(TAG, "Applying custom PDP via LTE re-attach: APN=\"%s\" auth=%u user=\"%s\"",
             cfg->apn, (unsigned)cfg->apn_auth, cfg->apn_user);

    modem_manager_send_at("AT+CFUN=0", resp, sizeof(resp), 5000, NULL);
    vTaskDelay(pdMS_TO_TICKS(500));

    snprintf(cmd, sizeof(cmd), "AT+CGDCONT=1,\"IP\",\"%s\"", cfg->apn);
    modem_manager_send_at(cmd, resp, sizeof(resp), 3000, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));

    if ((cfg->apn_auth == 1 || cfg->apn_auth == 2) && cfg->apn_user[0]) {
        snprintf(cmd, sizeof(cmd), "AT+CGAUTH=1,%u,\"%s\",\"%s\"",
                 (unsigned)cfg->apn_auth, cfg->apn_user, cfg->apn_pass);
    } else {
        strlcpy(cmd, "AT+CGAUTH=1,0", sizeof(cmd));
    }
    modem_manager_send_at(cmd, resp, sizeof(resp), 3000, NULL);
    vTaskDelay(pdMS_TO_TICKS(200));

    modem_manager_send_at("AT+CFUN=1", resp, sizeof(resp), 5000, NULL);
    ESP_LOGI(TAG, "Custom PDP re-attach complete (waiting for LTE registration)");
}

static bool s_pdp_reattach_requested = false;

/**
 * Verify and (if needed) configure the modem's USB network mode for RNDIS over UART1.
 *
 * Based on SIMCom A76XX/SIM7670X AT Command Manual (Section 35 - AT Commands for USB):
 *   1. AT$MYCONFIG? -> $MYCONFIG: "usbnetmode",<netmode>,<netport>
 *      netmode: 0 = RNDIS, 1 = ECM, 2 = AUTO.
 *      Writing AT$MYCONFIG="USBNETMODE",0 is AUTO_SAVE and resets the modem, so we ONLY
 *      write it when the queried netmode is != 0 (avoids a reboot loop).
 *   2. AT+DIALMODE? -> +DIALMODE:<mode>
 *      mode: 0 = Enable USBNET network, 1 = Disable USBNET network (factory default is 1).
 *      Writing AT+DIALMODE=0 is AUTO_SAVE and takes effect immediately without reboot.
 *
 * Commands that return ERROR/timeout (e.g. on firmware variants that do not implement
 * them) are silently skipped so normal operation is unaffected.
 *
 * @return true if AT$MYCONFIG="USBNETMODE",0 was issued (modem is rebooting and UART1
 *         must re-sync), false otherwise.
 */
static bool ensure_usb_rndis_mode(void)
{
    char resp[160];

    /* 1. Check USBNET protocol mode (RNDIS=0 vs ECM=1 / AUTO=2) */
    if (modem_manager_send_at("AT$MYCONFIG?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "$MYCONFIG:");
        if (p) {
            const char *comma = strchr(p, ',');
            int netmode = -1;
            if (comma && sscanf(comma + 1, " %d", &netmode) == 1) {
                if (netmode == 0) {
                    ESP_LOGI(TAG, "USBNET mode already RNDIS ($MYCONFIG netmode=0)");
                } else {
                    ESP_LOGW(TAG, "Modem USBNET mode is %d (expected RNDIS=0) — setting AT$MYCONFIG=\"USBNETMODE\",0 (modem will reset)",
                             netmode);
                    esp_err_t err = modem_manager_send_at("AT$MYCONFIG=\"USBNETMODE\",0", resp, sizeof(resp), 3000, NULL);
                    if (err == ESP_OK || err == ESP_ERR_TIMEOUT) {
                        ESP_LOGI(TAG, "AT$MYCONFIG=\"USBNETMODE\",0 sent (err=%s); waiting for modem reboot",
                                 esp_err_to_name(err));
                        return true;
                    }
                    ESP_LOGW(TAG, "AT$MYCONFIG=\"USBNETMODE\",0 rejected (err=%s)", esp_err_to_name(err));
                }
            }
        }
    } else {
        ESP_LOGD(TAG, "AT$MYCONFIG? not supported or timed out; skipping USBNETMODE check");
    }

    /* 2. Check USBNET dial mode (0 = Enable USBNET network, 1 = Disable [default]) */
    if (modem_manager_send_at("AT+DIALMODE?", resp, sizeof(resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(resp, "+DIALMODE:");
        if (p) {
            int mode = -1;
            if (sscanf(p + 10, " %d", &mode) == 1) {
                if (mode == 0) {
                    ESP_LOGI(TAG, "USBNET network already enabled (+DIALMODE=0)");
                } else {
                    ESP_LOGW(TAG, "USBNET network disabled (+DIALMODE=%d) — enabling via AT+DIALMODE=0", mode);
                    if (modem_manager_send_at("AT+DIALMODE=0", resp, sizeof(resp), 3000, NULL) == ESP_OK) {
                        ESP_LOGI(TAG, "USBNET network enabled (AT+DIALMODE=0 OK, auto-saved)");
                    } else {
                        ESP_LOGW(TAG, "AT+DIALMODE=0 failed");
                    }
                }
            }
        }
    } else {
        ESP_LOGD(TAG, "AT+DIALMODE? not supported or timed out; skipping DIALMODE check");
    }

    return false;
}

static void modem_telemetry_task(void *arg)
{
    char resp[128];
    bool static_info_loaded = false;
    bool usb_rndis_checked = false;
    bool boot_pdp_checked = false;
    bool startup_diag_logged = false;
    int64_t last_cell_poll_us = 0;
    int64_t last_gps_poll_us = 0;

    ESP_LOGI(TAG, "UART1 telemetry & GNSS task started");

    while (1) {
        /* Ensure UART1 AT link is synced */
        bool uart_ok = false;
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        uart_ok = s_status.uart_ready;
        xSemaphoreGive(s_state_mutex);

        if (!uart_ok) {
            if (modem_manager_send_at("AT", resp, sizeof(resp), 1500, NULL) == ESP_OK) {
                modem_manager_send_at("ATE0", resp, sizeof(resp), 1500, NULL);
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.uart_ready = true;
                xSemaphoreGive(s_state_mutex);
                ESP_LOGI(TAG, "Dedicated UART1 AT channel synced and ready");
                static_info_loaded = false;
                usb_rndis_checked = false;
                boot_pdp_checked = false;
                startup_diag_logged = false;
            } else {
                vTaskDelay(pdMS_TO_TICKS(2000));
                continue;
            }
        }

        if (!static_info_loaded) {
            query_modem_static_info();
            static_info_loaded = true;
        }

        if (!usb_rndis_checked) {
            usb_rndis_checked = true;
            if (ensure_usb_rndis_mode()) {
                /* Modem is resetting to apply USBNETMODE=0; wait for UART1 re-sync */
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.uart_ready = false;
                xSemaphoreGive(s_state_mutex);
                s_gnss_powered = false;
                vTaskDelay(pdMS_TO_TICKS(3000));
                continue;
            }
        }

        /* Manage GNSS power state & optional custom PDP/APN LTE re-attach */
        modem_settings_t cfg;
        modem_manager_get_settings(&cfg);

        if (s_pdp_reattach_requested) {
            s_pdp_reattach_requested = false;
            if (cfg.pdp_enable && cfg.apn[0]) {
                apply_custom_pdp_reattach(&cfg);
                boot_pdp_checked = true;
                modem_manager_request_ppp_reconnect();
            }
        } else if (!boot_pdp_checked) {
            boot_pdp_checked = true;
            if (cfg.pdp_enable && cfg.apn[0]) {
                /* Force clean CFUN=0 -> CGDCONT -> CGAUTH -> CFUN=1 on boot if active bearer APN != configured APN */
                char rdp[192] = {0};
                bool already_matching = false;
                if (modem_manager_send_at("AT+CGCONTRDP=1", rdp, sizeof(rdp), 2000, NULL) == ESP_OK) {
                    if (strstr(rdp, cfg.apn) != NULL) {
                        already_matching = true;
                    }
                }
                if (!already_matching) {
                    apply_custom_pdp_reattach(&cfg);
                }
            }
        }
        if (cfg.gnss_enable && !s_gnss_powered) {
            if (modem_manager_send_at("AT+CGNSSPWR=1", resp, sizeof(resp), 5000, NULL) == ESP_OK) {
                s_gnss_powered = true;
                ESP_LOGI(TAG, "GNSS powered ON via UART1");
            }
        } else if (!cfg.gnss_enable && s_gnss_powered) {
            if (modem_manager_send_at("AT+CGNSSPWR=0", resp, sizeof(resp), 3000, NULL) == ESP_OK) {
                s_gnss_powered = false;
                ESP_LOGI(TAG, "GNSS powered OFF via UART1");
            }
        }

        int64_t now_us = esp_timer_get_time();

        /* Poll cellular telemetry every 10 seconds */
        if (now_us - last_cell_poll_us >= 10000000LL) {
            last_cell_poll_us = now_us;
            poll_cellular_telemetry();

            /* One-time read-only startup diagnostic summary once SIM & network attach */
            if (!startup_diag_logged) {
                modem_status_t snap;
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                snap = s_status;
                xSemaphoreGive(s_state_mutex);
                if (snap.cgatt_state == 1 || snap.pdp_ip[0] != '\0') {
                    ESP_LOGI(TAG, "4G Startup Summary: SIM=%s | Oper=%s | CEREG=%d | CGACT=%d | APN=%s | PDP_IP=%s | CSQ=%d(%ddBm)",
                             snap.sim_status, snap.operator_name, snap.cereg_stat, snap.pdp_active,
                             snap.active_apn[0] ? snap.active_apn : "(empty)",
                             snap.pdp_ip[0] ? snap.pdp_ip : "(none)",
                             snap.rssi, snap.rssi_dbm);
                    startup_diag_logged = true;
                }
            }
        }

        /* Poll GNSS at configured interval */
        if (cfg.gnss_enable && s_gnss_powered &&
            (now_us - last_gps_poll_us >= (int64_t)cfg.gps_poll_interval_sec * 1000000LL)) {
            last_gps_poll_us = now_us;
            poll_gnss_location();
        }

        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

/* --------------------------------------------------------------------------
 * USB RNDIS Event Handling & Persistent Reconnection Watchdog
 * -------------------------------------------------------------------------- */
static void rndis_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == IOT_ETH_EVENT) {
        iot_eth_handle_t eth_hdl = event_data ? *(iot_eth_handle_t *)event_data : NULL;
        if (s_eth_handle && eth_hdl && eth_hdl != s_eth_handle) {
            return;
        }
        switch (event_id) {
        case IOT_ETH_EVENT_START:
            ESP_LOGI(TAG, "USB RNDIS Ethernet driver started");
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            if (s_status.ppp_state != MODEM_PPP_STATE_CONNECTED) {
                s_status.ppp_state = MODEM_PPP_STATE_CONNECTING;
            }
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);
            break;
        case IOT_ETH_EVENT_CONNECTED:
            ESP_LOGI(TAG, "USB RNDIS link UP — requesting DHCP lease");
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.usb_connected = true;
            if (s_status.ppp_state != MODEM_PPP_STATE_CONNECTED) {
                s_status.ppp_state = MODEM_PPP_STATE_CONNECTING;
            }
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);
            break;
        case IOT_ETH_EVENT_DISCONNECTED:
            ESP_LOGW(TAG, "USB RNDIS link disconnected");
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.usb_connected = false;
            s_status.ppp_state = MODEM_PPP_STATE_DISCONNECTED;
            s_ppp_connected_since_us = 0;
            s_status.ip[0] = '\0';
            strlcpy(s_status.last_disconnect_reason, "USB RNDIS link disconnected", sizeof(s_status.last_disconnect_reason));
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);
            xEventGroupClearBits(s_watchdog_evg, WATCHDOG_GOT_IP_BIT);
            xEventGroupSetBits(s_watchdog_evg, WATCHDOG_USB_DISC_BIT);
            if (s_ip_cb) {
                s_ip_cb(false, NULL, NULL);
            }
            break;
        case IOT_ETH_EVENT_STOP:
            ESP_LOGI(TAG, "USB RNDIS Ethernet driver stopped");
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.ppp_state = MODEM_PPP_STATE_DISCONNECTED;
            s_ppp_connected_since_us = 0;
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);
            xEventGroupClearBits(s_watchdog_evg, WATCHDOG_GOT_IP_BIT);
            break;
        default:
            break;
        }
    } else if (event_base == IP_EVENT) {
        if (event_id == IP_EVENT_ETH_GOT_IP) {
            ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
            esp_netif_t *netif = event ? event->esp_netif : NULL;
            if (!netif || (s_rndis_netif && netif != s_rndis_netif)) {
                return;
            }
            esp_netif_dns_info_t dns1 = {0}, dns2 = {0};
            esp_netif_get_dns_info(netif, ESP_NETIF_DNS_MAIN, &dns1);
            esp_netif_get_dns_info(netif, ESP_NETIF_DNS_BACKUP, &dns2);

            esp_netif_set_default_netif(netif);

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.ppp_state = MODEM_PPP_STATE_CONNECTED;
            s_status.usb_connected = true;
            s_ppp_connected_since_us = esp_timer_get_time();
            snprintf(s_status.ip, sizeof(s_status.ip), IPSTR, IP2STR(&event->ip_info.ip));
            snprintf(s_status.netmask, sizeof(s_status.netmask), IPSTR, IP2STR(&event->ip_info.netmask));
            snprintf(s_status.gateway, sizeof(s_status.gateway), IPSTR, IP2STR(&event->ip_info.gw));
            snprintf(s_status.dns1, sizeof(s_status.dns1), IPSTR, IP2STR(&dns1.ip.u_addr.ip4));
            snprintf(s_status.dns2, sizeof(s_status.dns2), IPSTR, IP2STR(&dns2.ip.u_addr.ip4));
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);

            ESP_LOGI(TAG, "4G RNDIS Connected! IP=%s MASK=%s GW=%s DNS1=%s",
                     s_status.ip, s_status.netmask, s_status.gateway, s_status.dns1);
            xEventGroupSetBits(s_watchdog_evg, WATCHDOG_GOT_IP_BIT);
            xEventGroupClearBits(s_watchdog_evg, WATCHDOG_LOST_IP_BIT | WATCHDOG_USB_DISC_BIT);

            if (s_ip_cb) {
                s_ip_cb(true, &event->ip_info, &dns1);
            }
        } else if (event_id == IP_EVENT_ETH_LOST_IP) {
            ESP_LOGW(TAG, "4G RNDIS Lost IP");
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.ppp_state = MODEM_PPP_STATE_DISCONNECTED;
            s_ppp_connected_since_us = 0;
            s_status.ip[0] = '\0';
            strlcpy(s_status.last_disconnect_reason, "RNDIS DHCP IP address lost", sizeof(s_status.last_disconnect_reason));
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);

            xEventGroupClearBits(s_watchdog_evg, WATCHDOG_GOT_IP_BIT);
            xEventGroupSetBits(s_watchdog_evg, WATCHDOG_LOST_IP_BIT);

            if (s_ip_cb) {
                s_ip_cb(false, NULL, NULL);
            }
        }
    }
}

static esp_err_t rndis_install_driver(void)
{
    if (s_eth_handle != NULL) {
        return ESP_OK;
    }

    iot_usbh_rndis_config_t rndis_cfg = {
        .match_id_list = s_rndis_match_id_list,
    };

    esp_err_t err = iot_eth_new_usb_rndis(&rndis_cfg, &s_rndis_drv);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "iot_eth_new_usb_rndis failed: %s", esp_err_to_name(err));
        goto fail;
    }

    iot_eth_config_t eth_cfg = {
        .driver = s_rndis_drv,
        .stack_input = NULL,
    };
    err = iot_eth_install(&eth_cfg, &s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "iot_eth_install failed: %s", esp_err_to_name(err));
        goto fail;
    }

    esp_netif_config_t netif_cfg = ESP_NETIF_DEFAULT_ETH();
    s_rndis_netif = esp_netif_new(&netif_cfg);
    if (!s_rndis_netif) {
        ESP_LOGE(TAG, "esp_netif_new(ESP_NETIF_DEFAULT_ETH) failed");
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    s_eth_glue = iot_eth_new_netif_glue(s_eth_handle);
    if (!s_eth_glue) {
        ESP_LOGE(TAG, "iot_eth_new_netif_glue failed");
        err = ESP_ERR_NO_MEM;
        goto fail;
    }

    err = esp_netif_attach(s_rndis_netif, s_eth_glue);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "esp_netif_attach failed: %s", esp_err_to_name(err));
        goto fail;
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.ppp_state = MODEM_PPP_STATE_CONNECTING;
    sync_status_led_locked();
    xSemaphoreGive(s_state_mutex);

    err = iot_eth_start(s_eth_handle);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "iot_eth_start failed: %s", esp_err_to_name(err));
        goto fail;
    }

    ESP_LOGI(TAG, "USB Host RNDIS driver installed and started (auto-detect IAD + DHCP client)");
    return ESP_OK;

fail:
    if (s_eth_glue) {
        iot_eth_del_netif_glue(s_eth_glue);
        s_eth_glue = NULL;
    }
    if (s_eth_handle) {
        iot_eth_uninstall(s_eth_handle);
        s_eth_handle = NULL;
        s_rndis_drv = NULL;
    } else if (s_rndis_drv) {
        s_rndis_drv->deinit(s_rndis_drv);
        s_rndis_drv = NULL;
    }
    if (s_rndis_netif) {
        esp_netif_destroy(s_rndis_netif);
        s_rndis_netif = NULL;
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.ppp_state = MODEM_PPP_STATE_ERROR;
    sync_status_led_locked();
    xSemaphoreGive(s_state_mutex);
    return err;
}

static void rndis_watchdog_task(void *arg)
{
    uint32_t consecutive_failures = 0;
    int64_t connect_attempt_start_us = esp_timer_get_time();

    ESP_LOGI(TAG, "RNDIS persistent connection watchdog started");

    while (1) {
        EventBits_t bits = xEventGroupWaitBits(
            s_watchdog_evg,
            WATCHDOG_RECONNECT_BIT | WATCHDOG_LOST_IP_BIT | WATCHDOG_USB_DISC_BIT,
            pdTRUE,
            pdFALSE,
            pdMS_TO_TICKS(5000)
        );

        modem_settings_t cfg;
        modem_manager_get_settings(&cfg);

        bool connected = (xEventGroupGetBits(s_watchdog_evg) & WATCHDOG_GOT_IP_BIT) != 0;
        if (connected && !(bits & WATCHDOG_RECONNECT_BIT)) {
            consecutive_failures = 0;
            continue;
        }

        bool manual_reconnect = (bits & WATCHDOG_RECONNECT_BIT) != 0;
        bool unexpected_drop = (bits & (WATCHDOG_LOST_IP_BIT | WATCHDOG_USB_DISC_BIT)) != 0;
        bool connect_timeout = (!connected && (esp_timer_get_time() - connect_attempt_start_us > 75000000LL));

        if (!manual_reconnect && !cfg.auto_reconnect) {
            continue;
        }

        if (manual_reconnect || unexpected_drop || connect_timeout) {
            if (connect_timeout && !unexpected_drop && !manual_reconnect) {
                ESP_LOGW(TAG, "RNDIS connection attempt timed out (75s), scheduling recovery...");
                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                strlcpy(s_status.last_disconnect_reason, "RNDIS DHCP/link timeout", sizeof(s_status.last_disconnect_reason));
                xSemaphoreGive(s_state_mutex);
            }

            consecutive_failures++;
            uint32_t backoff_sec = manual_reconnect ? 2 : (5U << (consecutive_failures > 3 ? 2 : (consecutive_failures - 1)));
            if (backoff_sec > 30) backoff_sec = 30;

            bool usb_up = false;
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            usb_up = s_status.usb_connected;
            s_status.ppp_state = MODEM_PPP_STATE_RECONNECTING;
            s_status.reconnect_count++;
            s_ppp_connected_since_us = 0;
            sync_status_led_locked();
            xSemaphoreGive(s_state_mutex);

            ESP_LOGW(TAG, "RNDIS recovery #%u (consecutive=%u, usb=%s): waiting %us...",
                     (unsigned)s_status.reconnect_count, (unsigned)consecutive_failures,
                     usb_up ? "UP" : "DOWN", (unsigned)backoff_sec);
            vTaskDelay(pdMS_TO_TICKS(backoff_sec * 1000));

            xEventGroupClearBits(s_watchdog_evg, WATCHDOG_LOST_IP_BIT | WATCHDOG_USB_DISC_BIT);

            /* Ensure iot_eth + RNDIS driver is installed and listening */
            if (!s_eth_handle) {
                rndis_install_driver();
            }

            /* Fast path: if USB RNDIS link is still UP on first retry, renew DHCP lease first */
            if (usb_up && s_rndis_netif && consecutive_failures == 1) {
                ESP_LOGI(TAG, "USB RNDIS link is UP — restarting DHCP client to acquire/renew IP");
                esp_netif_dhcpc_stop(s_rndis_netif);
                vTaskDelay(pdMS_TO_TICKS(300));
                esp_netif_dhcpc_start(s_rndis_netif);
            } else {
                /*
                 * Hard recovery: trigger clean USB re-enumeration while iot_usbh_rndis stays
                 * installed and listening on usbh_cdc. If hardware DIP switch SW2 (BAT_SET) is ON,
                 * GPIO33 LOW alone won't cut VVBAT, so fall back to AT+CFUN=1,1 over UART1.
                 */
                ESP_LOGW(TAG, "Power-cycling / resetting SIM7670G for clean USB RNDIS re-enumeration");
                board_modem_power_set(false);
                vTaskDelay(pdMS_TO_TICKS(1200));

                char resp[64];
                if (modem_manager_send_at("AT", resp, sizeof(resp), 800, NULL) == ESP_OK) {
                    ESP_LOGI(TAG, "Modem still powered (SW2 BAT_SET ON) — sending AT+CFUN=1,1 for clean USB re-enum");
                    modem_manager_send_at("AT+CFUN=1,1", resp, sizeof(resp), 3000, NULL);
                }
                board_modem_power_set(true);

                xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                s_status.usb_connected = false;
                s_status.uart_ready = false;
                s_gnss_powered = false;
                xSemaphoreGive(s_state_mutex);
            }

            connect_attempt_start_us = esp_timer_get_time();
        }
    }
}

/* --------------------------------------------------------------------------
 * LwIP Traffic Counter Snapshot
 * -------------------------------------------------------------------------- */
typedef struct {
    bool available;
    uint64_t rx_bytes;
    uint64_t tx_bytes;
    uint64_t rx_packets;
    uint64_t tx_packets;
    char default_netif[8];
    bool ap_napt_enabled;
    uint32_t ip_fw;
    uint32_t ip_rterr;
    uint32_t ip_drop;
} lwip_traffic_snap_t;

static void read_lwip_stats_cb(void *ctx)
{
    lwip_traffic_snap_t *snap = (lwip_traffic_snap_t *)ctx;
    memset(snap, 0, sizeof(*snap));

    if (netif_default != NULL) {
        snprintf(snap->default_netif, sizeof(snap->default_netif), "%c%c%u",
                 netif_default->name[0], netif_default->name[1], (unsigned)netif_default->num);
    } else {
        strlcpy(snap->default_netif, "none", sizeof(snap->default_netif));
    }

    struct netif *nf;
    NETIF_FOREACH(nf) {
#if IP_NAPT
        if (nf->name[0] == 'a' && nf->name[1] == 'p') {
            snap->ap_napt_enabled = (nf->napt != 0);
        }
#endif
#if MIB2_STATS
        if ((nf->name[0] == 'e' && nf->name[1] == 'n') ||
            (nf->name[0] == 'p' && nf->name[1] == 'p')) {
            snap->available = true;
            snap->rx_bytes = nf->mib2_counters.ifinoctets;
            snap->tx_bytes = nf->mib2_counters.ifoutoctets;
            snap->rx_packets = nf->mib2_counters.ifinucastpkts + nf->mib2_counters.ifinnucastpkts;
            snap->tx_packets = nf->mib2_counters.ifoutucastpkts + nf->mib2_counters.ifoutnucastpkts;
        }
#endif
    }
#if LWIP_STATS && IP_STATS
    snap->ip_fw = lwip_stats.ip.fw;
    snap->ip_rterr = lwip_stats.ip.rterr;
    snap->ip_drop = lwip_stats.ip.drop;
#endif
#if LWIP_STATS && LINK_STATS
    if (!snap->available) {
        snap->available = true;
        snap->rx_packets = lwip_stats.link.recv;
        snap->tx_packets = lwip_stats.link.xmit;
    }
#endif
}

/* --------------------------------------------------------------------------
 * Public API Implementation
 * -------------------------------------------------------------------------- */
esp_err_t modem_manager_init(void)
{
    s_uart_mutex = xSemaphoreCreateMutex();
    s_state_mutex = xSemaphoreCreateMutex();
    s_watchdog_evg = xEventGroupCreate();
    ESP_RETURN_ON_FALSE(s_uart_mutex && s_state_mutex && s_watchdog_evg, ESP_ERR_NO_MEM, TAG, "Failed to allocate sync primitives");

    memset(&s_status, 0, sizeof(s_status));
    s_status.rssi = 99;
    s_status.ber = 99;
    strlcpy(s_status.operator_name, "Unknown", sizeof(s_status.operator_name));
    strlcpy(s_status.access_tech, "Unknown", sizeof(s_status.access_tech));
    strlcpy(s_status.sim_status, "Unknown", sizeof(s_status.sim_status));

    load_settings_from_nvs();
    /* Keep modem OFF briefly while USB Host + usbh_modem register their callbacks,
     * preventing the high-priority usbh_cdc task from firing NEW_DEV before usbh_modem is ready. */
    board_modem_gpio_init(false);
    ESP_RETURN_ON_ERROR(modem_uart_init(), TAG, "Modem UART init failed");

    /* Register RNDIS ETH & IP events */
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_GOT_IP, rndis_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ETH_LOST_IP, rndis_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IOT_ETH_EVENT, ESP_EVENT_ANY_ID, rndis_event_handler, NULL));

    /* Install USB Host CDC driver (native USB on GPIO19/20) pinned to Core 1 @ prio 16
     * so USB RNDIS bulk transfers run in parallel with Wi-Fi SoftAP (Core 0) without starvation. */
    usbh_cdc_driver_config_t cdc_cfg = {
        .task_stack_size = 4096,
        .task_priority = 16,
        .task_coreid = 1,
        .skip_init_usb_host_driver = false,
    };
    ESP_RETURN_ON_ERROR(usbh_cdc_driver_install(&cdc_cfg), TAG, "usbh_cdc_driver_install failed");

    /* Register wildcard USB device enumerator (records VID/PID/interfaces for Web UI diagnostics) */
    esp_err_t enum_err = usbh_cdc_register_dev_event_cb(ESP_USB_DEVICE_MATCH_ID_ANY, usb_enum_event_cb, NULL);
    if (enum_err != ESP_OK) {
        ESP_LOGW(TAG, "Failed to register USB enumerator observer (%s)", esp_err_to_name(enum_err));
    }

    /* Register USB RNDIS driver & netif BEFORE powering on the SIM7670G */
    ESP_RETURN_ON_ERROR(rndis_install_driver(), TAG, "Initial RNDIS install failed");

    /* Brief discharge delay so a previously powered modem re-enumerates cleanly on USB */
    vTaskDelay(pdMS_TO_TICKS(1000));
    board_modem_power_set(true);

    /* Start background tasks */
    xTaskCreate(modem_telemetry_task, "modem_telem", 4096, NULL, 4, NULL);
    xTaskCreate(rndis_watchdog_task, "rndis_watchdog", 4096, NULL, 5, NULL);

    return ESP_OK;
}

void modem_manager_get_status(modem_status_t *out_status)
{
    if (!out_status) return;

    lwip_traffic_snap_t snap = {0};
    tcpip_callback_wait(read_lwip_stats_cb, &snap);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *out_status = s_status;
    if (s_status.ppp_state == MODEM_PPP_STATE_CONNECTED && s_ppp_connected_since_us > 0) {
        out_status->ppp_uptime_sec = (uint32_t)((esp_timer_get_time() - s_ppp_connected_since_us) / 1000000LL);
    } else {
        out_status->ppp_uptime_sec = 0;
    }
    out_status->stats_available = snap.available;
    out_status->rx_bytes = snap.rx_bytes;
    out_status->tx_bytes = snap.tx_bytes;
    out_status->rx_packets = snap.rx_packets;
    out_status->tx_packets = snap.tx_packets;
    strlcpy(out_status->default_netif, snap.default_netif, sizeof(out_status->default_netif));
    out_status->ap_napt_enabled = snap.ap_napt_enabled;
    out_status->ip_fw = snap.ip_fw;
    out_status->ip_rterr = snap.ip_rterr;
    out_status->ip_drop = snap.ip_drop;
    xSemaphoreGive(s_state_mutex);
}

void modem_manager_get_current_location(modem_location_t *out_loc, bool *out_gnss_powered)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (out_loc) *out_loc = s_current_loc;
    if (out_gnss_powered) *out_gnss_powered = s_gnss_powered;
    xSemaphoreGive(s_state_mutex);
}

size_t modem_manager_get_location_history(modem_location_t *out_array, size_t max_items)
{
    if (!out_array || max_items == 0) return 0;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    size_t limit = s_settings.gps_history_limit;
    if (limit > MODEM_MAX_LOCATION_HISTORY) limit = MODEM_MAX_LOCATION_HISTORY;
    size_t avail = (s_loc_count < limit) ? s_loc_count : limit;
    size_t to_copy = (avail < max_items) ? avail : max_items;

    /* Copy oldest -> newest among the most recent `to_copy` entries */
    size_t start_idx = (s_loc_head + MODEM_MAX_LOCATION_HISTORY - to_copy) % MODEM_MAX_LOCATION_HISTORY;
    for (size_t i = 0; i < to_copy; i++) {
        out_array[i] = s_loc_history[(start_idx + i) % MODEM_MAX_LOCATION_HISTORY];
    }
    xSemaphoreGive(s_state_mutex);
    return to_copy;
}

void modem_manager_clear_location_history(void)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_loc_head = 0;
    s_loc_count = 0;
    xSemaphoreGive(s_state_mutex);
}

void modem_manager_get_settings(modem_settings_t *out_settings)
{
    if (!out_settings) return;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *out_settings = s_settings;
    xSemaphoreGive(s_state_mutex);
}

esp_err_t modem_manager_set_settings(const modem_settings_t *settings)
{
    if (!settings) return ESP_ERR_INVALID_ARG;

    modem_settings_t clean = *settings;
    if (clean.gps_poll_interval_sec < 2) clean.gps_poll_interval_sec = 2;
    if (clean.gps_poll_interval_sec > 3600) clean.gps_poll_interval_sec = 3600;
    if (clean.gps_history_limit < 1) clean.gps_history_limit = 1;
    if (clean.gps_history_limit > MODEM_MAX_LOCATION_HISTORY) clean.gps_history_limit = MODEM_MAX_LOCATION_HISTORY;

    if (clean.apn_auth > 2) clean.apn_auth = 0;

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    bool pdp_changed = (s_settings.pdp_enable != clean.pdp_enable) ||
                       (strcmp(s_settings.apn, clean.apn) != 0) ||
                       (s_settings.apn_auth != clean.apn_auth) ||
                       (strcmp(s_settings.apn_user, clean.apn_user) != 0) ||
                       (strcmp(s_settings.apn_pass, clean.apn_pass) != 0);
    s_settings = clean;
    xSemaphoreGive(s_state_mutex);

    esp_err_t err = save_settings_to_nvs(&clean);
    if (pdp_changed) {
        if (clean.pdp_enable && clean.apn[0]) {
            s_pdp_reattach_requested = true;
        } else {
            modem_manager_request_ppp_reconnect();
        }
    }
    return err;
}

esp_err_t modem_manager_request_ppp_reconnect(void)
{
    if (!s_watchdog_evg) return ESP_ERR_INVALID_STATE;
    xEventGroupSetBits(s_watchdog_evg, WATCHDOG_RECONNECT_BIT);
    return ESP_OK;
}

esp_err_t modem_manager_reset_modem(bool hard_power_cycle)
{
    char resp[64];
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.uart_ready = false;
    s_gnss_powered = false;
    strlcpy(s_status.last_disconnect_reason, hard_power_cycle ? "Manual hardware reset" : "Manual AT+CFUN reset",
            sizeof(s_status.last_disconnect_reason));
    xSemaphoreGive(s_state_mutex);

    if (hard_power_cycle) {
        board_modem_power_set(false);
        vTaskDelay(pdMS_TO_TICKS(1500));
        board_modem_power_set(true);
    } else {
        esp_err_t err = modem_manager_send_at("AT+CFUN=1,1", resp, sizeof(resp), 3000, NULL);
        if (err != ESP_OK) {
            board_modem_power_set(false);
            vTaskDelay(pdMS_TO_TICKS(1500));
            board_modem_power_set(true);
        }
    }
    modem_manager_request_ppp_reconnect();
    return ESP_OK;
}

esp_err_t modem_manager_clear_stored_apn(void)
{
    char resp[128];
    ESP_LOGI(TAG, "Manual action: flushing stored CID 1 APN (AT+CFUN=0 -> AT+CGDCONT=1,\"IP\",\"\" -> AT+CFUN=1)");

    esp_err_t e1 = modem_manager_send_at("AT+CFUN=0", resp, sizeof(resp), 5000, NULL);
    vTaskDelay(pdMS_TO_TICKS(500));
    esp_err_t e2 = modem_manager_send_at("AT+CGDCONT=1,\"IP\",\"\"", resp, sizeof(resp), 3000, NULL);
    vTaskDelay(pdMS_TO_TICKS(300));
    esp_err_t e3 = modem_manager_send_at("AT+CFUN=1", resp, sizeof(resp), 5000, NULL);

    if (e1 != ESP_OK || e3 != ESP_OK) {
        ESP_LOGW(TAG, "CFUN transition warning during APN flush (cfun0=%s, cfun1=%s)",
                 esp_err_to_name(e1), esp_err_to_name(e3));
    }
    if (e2 == ESP_OK) {
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        strlcpy(s_status.active_apn, "(auto)", sizeof(s_status.active_apn));
        strlcpy(s_status.last_disconnect_reason, "Manual APN flush", sizeof(s_status.last_disconnect_reason));
        xSemaphoreGive(s_state_mutex);
        modem_manager_request_ppp_reconnect();
        return ESP_OK;
    }
    return e2;
}

size_t modem_manager_get_usb_devices(modem_usb_dev_info_t *out_devs, size_t max_devs)
{
    if (!out_devs || max_devs == 0 || !s_state_mutex) {
        return 0;
    }
    size_t count = 0;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    for (int i = 0; i < MODEM_MAX_USB_DEVICES && count < max_devs; i++) {
        if (s_usb_devices[i].connected) {
            out_devs[count++] = s_usb_devices[i];
        }
    }
    xSemaphoreGive(s_state_mutex);
    return count;
}

size_t modem_manager_get_supported_usb_ids(modem_usb_supported_id_t *out_ids, size_t max_ids)
{
    if (!out_ids || max_ids == 0) {
        return 0;
    }
    size_t count = 0;
    for (size_t i = 0; s_known_usb_id_list[i].name != NULL && count < max_ids; i++) {
        out_ids[count].vid = s_known_usb_id_list[i].vid;
        out_ids[count].pid = s_known_usb_id_list[i].pid;
        out_ids[count].modem_itf_num = 0; /* Auto-detected via RNDIS IAD */
        strlcpy(out_ids[count].name, s_known_usb_id_list[i].name, sizeof(out_ids[count].name));
        count++;
    }
    return count;
}

esp_netif_t *modem_manager_get_ppp_netif(void)
{
    return s_rndis_netif;
}

void modem_manager_register_ip_cb(modem_ppp_ip_cb_t cb)
{
    s_ip_cb = cb;
}

/* --------------------------------------------------------------------------
 * On-Demand ICMP Ping Diagnostic
 * -------------------------------------------------------------------------- */
typedef struct {
    SemaphoreHandle_t done_sem;
    uint32_t sent;
    uint32_t received;
    uint32_t min_ms;
    uint32_t max_ms;
    uint64_t sum_ms;
} ping_diag_ctx_t;

static void diag_ping_success(esp_ping_handle_t hdl, void *args)
{
    ping_diag_ctx_t *ctx = (ping_diag_ctx_t *)args;
    uint32_t elapsed = 0;
    esp_ping_get_profile(hdl, ESP_PING_PROF_TIMEGAP, &elapsed, sizeof(elapsed));
    ctx->received++;
    ctx->sum_ms += elapsed;
    if (ctx->received == 1 || elapsed < ctx->min_ms) ctx->min_ms = elapsed;
    if (elapsed > ctx->max_ms) ctx->max_ms = elapsed;
}

static void diag_ping_end(esp_ping_handle_t hdl, void *args)
{
    ping_diag_ctx_t *ctx = (ping_diag_ctx_t *)args;
    esp_ping_get_profile(hdl, ESP_PING_PROF_REQUEST, &ctx->sent, sizeof(ctx->sent));
    xSemaphoreGive(ctx->done_sem);
}

esp_err_t modem_manager_run_ping(const char *target, uint32_t count, modem_ping_result_t *out_result)
{
    if (!target || !target[0] || !out_result) {
        return ESP_ERR_INVALID_ARG;
    }
    if (count < 1) count = 1;
    if (count > 10) count = 10;

    memset(out_result, 0, sizeof(*out_result));
    strlcpy(out_result->target, target, sizeof(out_result->target));

    ip_addr_t target_addr;
    memset(&target_addr, 0, sizeof(target_addr));

    if (!ipaddr_aton(target, &target_addr)) {
        struct addrinfo hints = {.ai_family = AF_INET};
        struct addrinfo *res = NULL;
        if (getaddrinfo(target, NULL, &hints, &res) != 0 || !res) {
            out_result->loss_pct = 100.0f;
            return ESP_FAIL;
        }
        struct sockaddr_in *sin = (struct sockaddr_in *)res->ai_addr;
        ip_addr_set_ip4_u32(&target_addr, sin->sin_addr.s_addr);
        freeaddrinfo(res);
    }

    strlcpy(out_result->resolved_ip, ipaddr_ntoa(&target_addr), sizeof(out_result->resolved_ip));

    ping_diag_ctx_t ctx = {
        .done_sem = xSemaphoreCreateBinary(),
    };
    if (!ctx.done_sem) {
        return ESP_ERR_NO_MEM;
    }

    esp_ping_config_t ping_cfg = ESP_PING_DEFAULT_CONFIG();
    ping_cfg.target_addr = target_addr;
    ping_cfg.count = count;
    ping_cfg.interval_ms = 500;
    ping_cfg.timeout_ms = 2000;
    ping_cfg.task_stack_size = 3072;

    esp_ping_callbacks_t cbs = {
        .on_ping_success = diag_ping_success,
        .on_ping_timeout = NULL,
        .on_ping_end = diag_ping_end,
        .cb_args = &ctx,
    };

    esp_ping_handle_t ping_hdl = NULL;
    esp_err_t err = esp_ping_new_session(&ping_cfg, &cbs, &ping_hdl);
    if (err != ESP_OK) {
        vSemaphoreDelete(ctx.done_sem);
        return err;
    }

    esp_ping_start(ping_hdl);
    xSemaphoreTake(ctx.done_sem, pdMS_TO_TICKS(count * 3000 + 2000));
    esp_ping_stop(ping_hdl);
    esp_ping_delete_session(ping_hdl);
    vSemaphoreDelete(ctx.done_sem);

    out_result->sent = ctx.sent > 0 ? ctx.sent : count;
    out_result->received = ctx.received;
    out_result->min_ms = ctx.min_ms;
    out_result->max_ms = ctx.max_ms;
    out_result->avg_ms = (ctx.received > 0) ? (uint32_t)(ctx.sum_ms / ctx.received) : 0;
    out_result->loss_pct = (out_result->sent > 0) ? (100.0f * (float)(out_result->sent - out_result->received) / (float)out_result->sent) : 100.0f;
    out_result->success = (ctx.received > 0);
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * SMS Management over Dedicated UART1 (A76XX Manual Section 9)
 * -------------------------------------------------------------------------- */
static void unquote_copy(const char *src, char *dst, size_t dst_len)
{
    if (!src || !dst || dst_len == 0) return;
    while (*src == ' ' || *src == '"') src++;
    size_t n = strlcpy(dst, src, dst_len);
    size_t len = (n < dst_len) ? n : (dst_len - 1);
    while (len > 0 && (dst[len - 1] == '"' || dst[len - 1] == ' ' || dst[len - 1] == '\r' || dst[len - 1] == '\n')) {
        dst[--len] = '\0';
    }
}

esp_err_t modem_manager_sms_list(modem_sms_t *out_list, size_t max_count, size_t *out_count,
                                 modem_sms_storage_t *out_storage)
{
    if (out_count) *out_count = 0;
    if (out_storage) {
        memset(out_storage, 0, sizeof(*out_storage));
        strlcpy(out_storage->mem, "SM", sizeof(out_storage->mem));
    }

    char small_resp[256];
    /* Ensure text mode (Section 9.2.2) */
    if (modem_manager_send_at("AT+CMGF=1", small_resp, sizeof(small_resp), 2000, NULL) != ESP_OK) {
        return ESP_FAIL;
    }

    /* Query preferred SMS storage counts (Section 9.2.1: AT+CPMS?) */
    if (out_storage && modem_manager_send_at("AT+CPMS?", small_resp, sizeof(small_resp), 2000, NULL) == ESP_OK) {
        const char *p = strstr(small_resp, "+CPMS:");
        if (p) {
            char mem[8] = "SM";
            int used = 0, total = 0;
            if (sscanf(p + 6, " \"%7[^\"]\",%d,%d", mem, &used, &total) == 3) {
                strlcpy(out_storage->mem, mem, sizeof(out_storage->mem));
                out_storage->used = used;
                out_storage->total = total;
            }
        }
    }

    if (!out_list || max_count == 0) {
        return ESP_OK;
    }

    /* List all stored SMS (Section 9.2.6: AT+CMGL="ALL") */
    const size_t buf_sz = 8192;
    char *resp = heap_caps_calloc(1, buf_sz, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!resp) {
        resp = calloc(1, buf_sz);
    }
    if (!resp) {
        return ESP_ERR_NO_MEM;
    }

    esp_err_t err = modem_manager_send_at("AT+CMGL=\"ALL\"", resp, buf_sz, 6000, NULL);
    if (err != ESP_OK) {
        free(resp);
        return err;
    }

    size_t count = 0;
    char *p = resp;
    while (p && *p && count < max_count) {
        char *hdr = strstr(p, "+CMGL:");
        if (!hdr) {
            break;
        }
        char *hdr_eol = strpbrk(hdr, "\r\n");
        if (!hdr_eol) {
            break;
        }
        size_t hdr_len = (size_t)(hdr_eol - hdr);
        char hdr_line[160] = {0};
        if (hdr_len >= sizeof(hdr_line)) hdr_len = sizeof(hdr_line) - 1;
        memcpy(hdr_line, hdr, hdr_len);
        hdr_line[hdr_len] = '\0';

        /* Advance to start of message body line */
        char *body_start = hdr_eol;
        while (*body_start == '\r' || *body_start == '\n') {
            body_start++;
        }

        /* Find where body ends: next "+CMGL:" or "\nOK" or end of buffer */
        char *next_hdr = strstr(body_start, "+CMGL:");
        char *body_end = next_hdr ? next_hdr : (body_start + strlen(body_start));

        /* Trim trailing "OK" and CR/LF from body */
        while (body_end > body_start &&
               (body_end[-1] == '\r' || body_end[-1] == '\n' || body_end[-1] == ' ')) {
            body_end--;
        }
        if ((size_t)(body_end - body_start) >= 2 &&
            strncmp(body_end - 2, "OK", 2) == 0 &&
            (body_end - 2 == body_start || body_end[-3] == '\n' || body_end[-3] == '\r')) {
            body_end -= 2;
            while (body_end > body_start && (body_end[-1] == '\r' || body_end[-1] == '\n')) {
                body_end--;
            }
        }

        /* Parse header: +CMGL: <index>,"<stat>","<oa/da>","<alpha>","<scts>"
         * Note: scts itself contains a comma ("YY/MM/DD,HH:MM:SS+ZZ"), so we parse fields carefully. */
        modem_sms_t *sms = &out_list[count];
        memset(sms, 0, sizeof(*sms));

        char *hp = hdr_line + 6;
        while (*hp == ' ') hp++;
        sms->index = atoi(hp);

        char *c1 = strchr(hp, ',');
        if (c1) {
            char *q1 = strchr(c1 + 1, '"');
            char *q2 = q1 ? strchr(q1 + 1, '"') : NULL;
            if (q1 && q2) {
                char tmp[32] = {0};
                size_t l = (size_t)(q2 - q1 - 1);
                if (l >= sizeof(tmp)) l = sizeof(tmp) - 1;
                memcpy(tmp, q1 + 1, l);
                unquote_copy(tmp, sms->status, sizeof(sms->status));

                /* Next quoted field: sender/recipient */
                char *q3 = strchr(q2 + 1, '"');
                char *q4 = q3 ? strchr(q3 + 1, '"') : NULL;
                if (q3 && q4) {
                    size_t sl = (size_t)(q4 - q3 - 1);
                    if (sl >= sizeof(sms->sender)) sl = sizeof(sms->sender) - 1;
                    memcpy(sms->sender, q3 + 1, sl);
                    sms->sender[sl] = '\0';

                    /* Skip optional alpha field (q5..q6) and read timestamp (q7..q8) */
                    char *q5 = strchr(q4 + 1, '"');
                    char *q6 = q5 ? strchr(q5 + 1, '"') : NULL;
                    char *q7 = q6 ? strchr(q6 + 1, '"') : NULL;
                    char *q8 = q7 ? strchr(q7 + 1, '"') : NULL;
                    if (q7 && q8) {
                        size_t tl = (size_t)(q8 - q7 - 1);
                        if (tl >= sizeof(sms->timestamp)) tl = sizeof(sms->timestamp) - 1;
                        memcpy(sms->timestamp, q7 + 1, tl);
                        sms->timestamp[tl] = '\0';
                    }
                }
            }
        }

        size_t blen = (body_end > body_start) ? (size_t)(body_end - body_start) : 0;
        if (blen >= sizeof(sms->body)) blen = sizeof(sms->body) - 1;
        memcpy(sms->body, body_start, blen);
        sms->body[blen] = '\0';

        count++;
        p = next_hdr;
    }

    if (out_count) *out_count = count;
    free(resp);
    return ESP_OK;
}

esp_err_t modem_manager_sms_send(const char *recipient, const char *message, int *out_mr,
                                 char *err_buf, size_t err_len)
{
    if (!recipient || !recipient[0] || !message || !s_uart_mutex) {
        return ESP_ERR_INVALID_ARG;
    }
    if (out_mr) *out_mr = -1;
    if (err_buf && err_len > 0) err_buf[0] = '\0';

    /* Reject CR/LF/quotes in recipient to prevent AT injection */
    for (const char *c = recipient; *c; c++) {
        if (*c == '\r' || *c == '\n' || *c == '"') {
            if (err_buf) strlcpy(err_buf, "Invalid characters in recipient", err_len);
            return ESP_ERR_INVALID_ARG;
        }
    }

    char tmp[128];
    if (modem_manager_send_at("AT+CMGF=1", tmp, sizeof(tmp), 2000, NULL) != ESP_OK) {
        if (err_buf) strlcpy(err_buf, "Failed to set SMS text mode (AT+CMGF=1)", err_len);
        return ESP_FAIL;
    }

    if (xSemaphoreTake(s_uart_mutex, pdMS_TO_TICKS(10000)) != pdTRUE) {
        if (err_buf) strlcpy(err_buf, "Modem UART busy", err_len);
        return ESP_ERR_TIMEOUT;
    }

    status_led_flash(0, 255, 255, 450); /* Cyan flash on SMS TX */

    uart_flush_input(CONFIG_MODEM_UART_NUM);

    char cmd[96];
    snprintf(cmd, sizeof(cmd), "AT+CMGS=\"%s\"\r", recipient);
    uart_write_bytes(CONFIG_MODEM_UART_NUM, cmd, strlen(cmd));

    /* Wait up to 5 seconds for '>' prompt */
    char rx[512] = {0};
    size_t total = 0;
    bool got_prompt = false;
    int64_t deadline_us = esp_timer_get_time() + 5000000LL;
    while (esp_timer_get_time() < deadline_us && total < sizeof(rx) - 1) {
        int r = uart_read_bytes(CONFIG_MODEM_UART_NUM, (uint8_t *)(rx + total), sizeof(rx) - 1 - total, pdMS_TO_TICKS(50));
        if (r > 0) {
            total += (size_t)r;
            rx[total] = '\0';
            if (strchr(rx, '>') != NULL) {
                got_prompt = true;
                break;
            }
            esp_err_t early_res = ESP_OK;
            if (buffer_has_final_result(rx, &early_res) && early_res != ESP_OK) {
                break;
            }
        }
    }

    if (!got_prompt) {
        /* Send ESC (0x1B) to cancel any pending prompt */
        uint8_t esc = 0x1B;
        uart_write_bytes(CONFIG_MODEM_UART_NUM, (const char *)&esc, 1);
        xSemaphoreGive(s_uart_mutex);
        trim_whitespace(rx);
        if (err_buf) {
            snprintf(err_buf, err_len, "No '>' prompt from modem (%s)", rx[0] ? rx : "timeout");
        }
        return ESP_FAIL;
    }

    /* Write SMS body + Ctrl-Z (0x1A) */
    uart_write_bytes(CONFIG_MODEM_UART_NUM, message, strlen(message));
    uint8_t ctrl_z = 0x1A;
    uart_write_bytes(CONFIG_MODEM_UART_NUM, (const char *)&ctrl_z, 1);

    /* Wait up to 15 seconds for +CMGS: <mr> + OK or ERROR/+CMS ERROR */
    memset(rx, 0, sizeof(rx));
    total = 0;
    esp_err_t final_res = ESP_ERR_TIMEOUT;
    deadline_us = esp_timer_get_time() + 15000000LL;
    while (esp_timer_get_time() < deadline_us && total < sizeof(rx) - 1) {
        int r = uart_read_bytes(CONFIG_MODEM_UART_NUM, (uint8_t *)(rx + total), sizeof(rx) - 1 - total, pdMS_TO_TICKS(100));
        if (r > 0) {
            total += (size_t)r;
            rx[total] = '\0';
            if (buffer_has_final_result(rx, &final_res)) {
                break;
            }
        }
    }

    xSemaphoreGive(s_uart_mutex);

    if (final_res == ESP_OK) {
        const char *cmgs = strstr(rx, "+CMGS:");
        if (cmgs && out_mr) {
            *out_mr = atoi(cmgs + 6);
        }
        status_led_flash(0, 255, 180, 350);
        ESP_LOGI(TAG, "SMS sent to %s (mr=%d)", recipient, out_mr ? *out_mr : -1);
        return ESP_OK;
    }

    trim_whitespace(rx);
    if (err_buf) {
        snprintf(err_buf, err_len, "%s", rx[0] ? rx : "SMS send timed out");
    }
    ESP_LOGW(TAG, "SMS send to %s failed: %s", recipient, rx);
    return final_res;
}

esp_err_t modem_manager_sms_delete(int index, bool delete_all)
{
    char cmd[32];
    char resp[128];
    if (delete_all) {
        /* Section 9.2.10: AT+CMGD=1,4 deletes all messages from preferred storage */
        strlcpy(cmd, "AT+CMGD=1,4", sizeof(cmd));
    } else {
        if (index < 0) return ESP_ERR_INVALID_ARG;
        snprintf(cmd, sizeof(cmd), "AT+CMGD=%d", index);
    }
    return modem_manager_send_at(cmd, resp, sizeof(resp), 5000, NULL);
}
