/*
 * ESP32-S3 4G Gateway Web Administration Server
 *
 * Provides REST JSON APIs and SPIFFS static file hosting for:
 *  - System Overview (CPU, Memory, Uptime, Hardware, Wi-Fi Clients)
 *  - Network Statistics (PPP status, Signal, Carrier, Traffic, Ping Diagnostics)
 *  - Modem Administration (Dedicated UART1 AT Command Console & Reset)
 *  - Location (GNSS Current Fix + Configurable History Ring Buffer)
 *  - General Settings (Wi-Fi SoftAP, Cellular APN/PPP, GNSS, Admin Auth)
 */

#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/param.h>
#include <inttypes.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"

#include "cJSON.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_event.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_http_server.h"
#include "esp_idf_version.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_netif.h"
#include "esp_partition.h"
#include "esp_littlefs.h"
#include "esp_system.h"
#if CONFIG_SPIRAM
#include "esp_psram.h"
#endif
#include "esp_timer.h"
#include "esp_tls_crypto.h"
#include "esp_vfs.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "serial_log.h"

#include "app_wifi.h"
#include "battery_monitor.h"
#include "modem_http_config.h"
#include "modem_manager.h"
#include "mpu6050_sensor.h"
#include "status_led.h"
#include "trip_logger.h"

static const char *TAG = "4g_router_web";

#define HTTPD_401       "401 Unauthorized"
#define FILE_PATH_MAX   (ESP_VFS_PATH_MAX + 128)
#define SCRATCH_BUFSIZE 4096
#define MAX_POST_BODY   2048
#define NVS_NS_ROUTER   "memory"

#if ESP_IDF_VERSION < ESP_IDF_VERSION_VAL(6, 0, 0)
#define IP_EVENT_ASSIGNED_IP_TO_CLIENT IP_EVENT_AP_STAIPASSIGNED
#endif

#define CHECK_FILE_EXTENSION(filename, ext) \
    (strlen(filename) >= strlen(ext) && strcasecmp(&filename[strlen(filename) - strlen(ext)], ext) == 0)

typedef struct {
    char base_path[ESP_VFS_PATH_MAX + 1];
    char scratch[SCRATCH_BUFSIZE];
    char auth_user[32];
    char auth_pass[64];
} web_server_ctx_t;

static SemaphoreHandle_t s_sta_node_mutex = NULL;
static modem_wifi_config_t *s_modem_wifi_config = NULL;
static modem_http_list_head_t s_sta_list_head = SLIST_HEAD_INITIALIZER(s_sta_list_head);
static httpd_handle_t s_server = NULL;
static web_server_ctx_t *s_web_ctx = NULL;
static bool s_if_init = false;

static void *psram_calloc(size_t nmemb, size_t size)
{
    void *p = heap_caps_calloc(nmemb, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        p = calloc(nmemb, size);
    }
    return p;
}

/* --------------------------------------------------------------------------
 * NVS Helpers
 * -------------------------------------------------------------------------- */
static esp_err_t nvs_set_str_key(const char *key, const char *value)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_ROUTER, NVS_READWRITE, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_set_str(h, key, value);
    if (err == ESP_OK) {
        err = nvs_commit(h);
    }
    nvs_close(h);
    return err;
}

static esp_err_t nvs_get_str_key(const char *key, char *value, size_t *size)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NS_ROUTER, NVS_READONLY, &h);
    if (err != ESP_OK) {
        return err;
    }
    err = nvs_get_str(h, key, value, size);
    nvs_close(h);
    return err;
}

/* --------------------------------------------------------------------------
 * Delayed Reboot Helper
 * -------------------------------------------------------------------------- */
static void delayed_reboot_task(void *arg)
{
    vTaskDelay(pdMS_TO_TICKS(1000));
    ESP_LOGI(TAG, "Restarting ESP32...");
    fflush(stdout);
    esp_restart();
}

static void schedule_reboot(void)
{
    xTaskCreate(delayed_reboot_task, "reboot_task", 2048, NULL, 5, NULL);
}

/* --------------------------------------------------------------------------
 * CPU Usage Estimator (FreeRTOS Runtime Stats Delta)
 * -------------------------------------------------------------------------- */
static float compute_cpu_usage_pct(void)
{
#if configGENERATE_RUN_TIME_STATS && configUSE_TRACE_FACILITY
    static uint32_t s_prev_total = 0;
    static uint32_t s_prev_idle = 0;
    static float s_last_pct = 0.0f;

    UBaseType_t task_count = uxTaskGetNumberOfTasks();
    TaskStatus_t *tasks = calloc(task_count + 4, sizeof(TaskStatus_t));
    if (!tasks) {
        return s_last_pct;
    }

    uint32_t total_runtime = 0;
    UBaseType_t actual = uxTaskGetSystemState(tasks, task_count + 4, &total_runtime);

    uint32_t idle_runtime = 0;
    uint32_t idle_cores = 0;
    for (UBaseType_t i = 0; i < actual; i++) {
        if (strncmp(tasks[i].pcTaskName, "IDLE", 4) == 0) {
            idle_runtime += tasks[i].ulRunTimeCounter;
            idle_cores++;
        }
    }
    free(tasks);

    if (idle_cores == 0) {
        idle_cores = portNUM_PROCESSORS;
    }

    uint32_t delta_total = total_runtime - s_prev_total;
    uint32_t delta_idle = idle_runtime - s_prev_idle;

    if (s_prev_total != 0 && delta_total > 0) {
        /* total_runtime is wall-clock timer ticks; idle_runtime sums across all cores */
        float idle_ratio = (float)delta_idle / ((float)delta_total * (float)idle_cores);
        float usage = (1.0f - idle_ratio) * 100.0f;
        if (usage < 0.0f) usage = 0.0f;
        if (usage > 100.0f) usage = 100.0f;
        s_last_pct = usage;
    }

    s_prev_total = total_runtime;
    s_prev_idle = idle_runtime;
    return s_last_pct;
#else
    return -1.0f;
#endif
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:  return "Power-on";
    case ESP_RST_SW:       return "Software";
    case ESP_RST_PANIC:    return "Exception/Panic";
    case ESP_RST_INT_WDT:  return "Interrupt WDT";
    case ESP_RST_TASK_WDT: return "Task WDT";
    case ESP_RST_WDT:      return "Other WDT";
    case ESP_RST_BROWNOUT: return "Brownout";
    case ESP_RST_DEEPSLEEP:return "Deep Sleep";
    default:               return "Other";
    }
}

static const char *authmode_to_str(wifi_auth_mode_t m)
{
    return (m == WIFI_AUTH_OPEN) ? "OPEN" : "WPA2_PSK";
}

static wifi_auth_mode_t str_to_authmode(const char *s)
{
    if (s && strcmp(s, "OPEN") == 0) return WIFI_AUTH_OPEN;
    return WIFI_AUTH_WPA2_PSK;
}

/* --------------------------------------------------------------------------
 * HTTP Helpers & Basic Auth
 * -------------------------------------------------------------------------- */
static esp_err_t send_json_response(httpd_req_t *req, cJSON *root)
{
    char *json_str = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    if (!json_str) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "JSON serialization failed");
        return ESP_FAIL;
    }
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    esp_err_t err = httpd_resp_sendstr(req, json_str);
    free(json_str);
    return err;
}

static cJSON *read_json_body(httpd_req_t *req)
{
    int total_len = req->content_len;
    if (total_len <= 0 || total_len >= MAX_POST_BODY) {
        return NULL;
    }
    char *buf = calloc(1, total_len + 1);
    if (!buf) {
        return NULL;
    }
    int received = 0;
    int timeout_retries = 0;
    while (received < total_len) {
        int r = httpd_req_recv(req, buf + received, total_len - received);
        if (r <= 0) {
            if (r == HTTPD_SOCK_ERR_TIMEOUT && ++timeout_retries <= 3) {
                continue;
            }
            free(buf);
            return NULL;
        }
        timeout_retries = 0;
        received += r;
    }
    buf[received] = '\0';
    cJSON *root = cJSON_Parse(buf);
    free(buf);
    return root;
}

static char *make_basic_auth_header(const char *username, const char *password)
{
    char *user_info = NULL;
    if (asprintf(&user_info, "%s:%s", username, password) < 0 || !user_info) {
        return NULL;
    }
    size_t b64_len = 0;
    esp_crypto_base64_encode(NULL, 0, &b64_len, (const unsigned char *)user_info, strlen(user_info));

    char *digest = calloc(1, 6 + b64_len + 1);
    if (digest) {
        size_t out_len = 0;
        strcpy(digest, "Basic ");
        esp_crypto_base64_encode((unsigned char *)digest + 6, b64_len, &out_len,
                                 (const unsigned char *)user_info, strlen(user_info));
    }
    free(user_info);
    return digest;
}

static esp_err_t check_basic_auth(httpd_req_t *req)
{
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;
    size_t hdr_len = httpd_req_get_hdr_value_len(req, "Authorization");
    if (hdr_len == 0) {
        httpd_resp_set_status(req, HTTPD_401);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"ESP32 4G Gateway\"");
        httpd_resp_sendstr(req, "{\"error\":\"unauthorized\"}");
        return ESP_FAIL;
    }

    char *hdr_val = calloc(1, hdr_len + 1);
    if (!hdr_val) {
        return ESP_ERR_NO_MEM;
    }
    httpd_req_get_hdr_value_str(req, "Authorization", hdr_val, hdr_len + 1);

    char *expected = make_basic_auth_header(ctx->auth_user, ctx->auth_pass);
    bool ok = (expected != NULL && strcmp(expected, hdr_val) == 0);
    free(expected);
    free(hdr_val);

    if (!ok) {
        httpd_resp_set_status(req, HTTPD_401);
        httpd_resp_set_type(req, "application/json");
        httpd_resp_set_hdr(req, "WWW-Authenticate", "Basic realm=\"ESP32 4G Gateway\"");
        httpd_resp_sendstr(req, "{\"error\":\"invalid_credentials\"}");
        return ESP_FAIL;
    }
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Connected Wi-Fi Station List Management
 * -------------------------------------------------------------------------- */
esp_err_t modem_http_print_nodes(modem_http_list_head_t *head)
{
    struct modem_netif_sta_info *node;
    SLIST_FOREACH(node, head, field) {
        ESP_LOGD(TAG, "STA MAC=" MACSTR " IP=" IPSTR, MAC2STR(node->mac), IP2STR(&node->ip));
    }
    return ESP_OK;
}

modem_http_list_head_t *modem_http_get_stalist(void)
{
    return &s_sta_list_head;
}

static void stalist_update(void)
{
    if (!s_sta_node_mutex || xSemaphoreTake(s_sta_node_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        return;
    }
    struct modem_netif_sta_info *node;
    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    SLIST_FOREACH(node, &s_sta_list_head, field) {
        if (node->ip.addr == 0 && ap_netif) {
            esp_netif_pair_mac_ip_t pair = {0};
            memcpy(pair.mac, node->mac, 6);
            esp_netif_dhcps_get_clients_by_mac(ap_netif, 1, &pair);
            node->ip = pair.ip;
        }
    }
    xSemaphoreGive(s_sta_node_mutex);
}

static void stalist_add_node(const uint8_t mac[6])
{
    if (!s_sta_node_mutex) return;
    struct modem_netif_sta_info *node = calloc(1, sizeof(struct modem_netif_sta_info));
    if (!node) return;

    node->start_time = esp_timer_get_time();
    memcpy(node->mac, mac, 6);
    snprintf(node->name, sizeof(node->name), "%02X:%02X:%02X:%02X:%02X:%02X",
             mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);

    esp_netif_t *ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    if (ap_netif) {
        esp_netif_pair_mac_ip_t pair = {0};
        memcpy(pair.mac, mac, 6);
        esp_netif_dhcps_get_clients_by_mac(ap_netif, 1, &pair);
        node->ip = pair.ip;
    }

    if (xSemaphoreTake(s_sta_node_mutex, pdMS_TO_TICKS(200)) == pdTRUE) {
        SLIST_INSERT_HEAD(&s_sta_list_head, node, field);
        xSemaphoreGive(s_sta_node_mutex);
    } else {
        free(node);
    }
}

static void stalist_remove_node(const uint8_t mac[6])
{
    if (!s_sta_node_mutex || xSemaphoreTake(s_sta_node_mutex, pdMS_TO_TICKS(200)) != pdTRUE) {
        return;
    }
    struct modem_netif_sta_info *node;
    SLIST_FOREACH(node, &s_sta_list_head, field) {
        if (memcmp(node->mac, mac, 6) == 0) {
            SLIST_REMOVE(&s_sta_list_head, node, modem_netif_sta_info, field);
            free(node);
            break;
        }
    }
    xSemaphoreGive(s_sta_node_mutex);
}

static void wifi_sta_event_handler(void *arg, esp_event_base_t event_base, int32_t event_id, void *event_data)
{
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STACONNECTED) {
        wifi_event_ap_staconnected_t *ev = (wifi_event_ap_staconnected_t *)event_data;
        stalist_add_node(ev->mac);
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_AP_STADISCONNECTED) {
        wifi_event_ap_stadisconnected_t *ev = (wifi_event_ap_stadisconnected_t *)event_data;
        stalist_remove_node(ev->mac);
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_ASSIGNED_IP_TO_CLIENT) {
        stalist_update();
    }
}

/* --------------------------------------------------------------------------
 * REST API Handlers
 * -------------------------------------------------------------------------- */

static void populate_battery_json(cJSON *obj, const battery_status_t *bat)
{
    cJSON_AddBoolToObject(obj, "present", bat->present);
    cJSON_AddBoolToObject(obj, "usb_power", bat->usb_power);
    cJSON_AddNumberToObject(obj, "voltage_v", bat->voltage_v);
    cJSON_AddNumberToObject(obj, "percent", bat->percent);
    cJSON_AddNumberToObject(obj, "crate_pct_per_hr", bat->crate_pct_per_hr);
    cJSON_AddStringToObject(obj, "state", battery_monitor_state_str(bat->state));
    cJSON_AddNumberToObject(obj, "ic_version", bat->ic_version);
    cJSON_AddNumberToObject(obj, "status_flags", bat->status_flags);
    cJSON_AddBoolToObject(obj, "hibernating", bat->hibernating);
    cJSON_AddNumberToObject(obj, "last_read_uptime_sec", bat->last_read_uptime_sec);
}

static void populate_led_json(cJSON *obj, const status_led_info_t *led)
{
    char hex[10];
    snprintf(hex, sizeof(hex), "#%02x%02x%02x", led->r, led->g, led->b);
    cJSON_AddBoolToObject(obj, "enabled", led->enabled);
    cJSON_AddBoolToObject(obj, "manual_override", led->manual_override);
    cJSON_AddNumberToObject(obj, "brightness", led->brightness);
    cJSON_AddStringToObject(obj, "state", status_led_state_str(led->state));
    cJSON_AddStringToObject(obj, "color_hex", hex);
    cJSON_AddNumberToObject(obj, "r", led->r);
    cJSON_AddNumberToObject(obj, "g", led->g);
    cJSON_AddNumberToObject(obj, "b", led->b);
}

static void populate_imu_json(cJSON *obj, const mpu6050_status_t *imu)
{
    cJSON_AddBoolToObject(obj, "present", imu->present);
    cJSON_AddBoolToObject(obj, "calibrated", imu->calibrated);
    cJSON_AddBoolToObject(obj, "in_motion", imu->in_motion);
    cJSON_AddBoolToObject(obj, "woken_by_motion", imu->woken_by_motion);
    cJSON_AddBoolToObject(obj, "auto_sleep_enabled", imu->auto_sleep_enabled);
    cJSON_AddNumberToObject(obj, "idle_timeout_sec", imu->idle_timeout_sec);
    cJSON_AddNumberToObject(obj, "motion_threshold", imu->motion_threshold);
    cJSON_AddNumberToObject(obj, "roll_deg", imu->roll_deg);
    cJSON_AddNumberToObject(obj, "pitch_deg", imu->pitch_deg);
    cJSON_AddNumberToObject(obj, "linear_g", imu->linear_g);
    cJSON_AddNumberToObject(obj, "temp_c", imu->temp_c);
    cJSON_AddNumberToObject(obj, "still_sec", imu->still_sec);

    cJSON *acc = cJSON_AddObjectToObject(obj, "accel_ms2");
    cJSON_AddNumberToObject(acc, "x", imu->ax_ms2);
    cJSON_AddNumberToObject(acc, "y", imu->ay_ms2);
    cJSON_AddNumberToObject(acc, "z", imu->az_ms2);

    cJSON *lin = cJSON_AddObjectToObject(obj, "linear_accel_ms2");
    cJSON_AddNumberToObject(lin, "x", imu->lin_ax_ms2);
    cJSON_AddNumberToObject(lin, "y", imu->lin_ay_ms2);
    cJSON_AddNumberToObject(lin, "z", imu->lin_az_ms2);

    cJSON *gyro = cJSON_AddObjectToObject(obj, "gyro_dps");
    cJSON_AddNumberToObject(gyro, "x", imu->gx_dps);
    cJSON_AddNumberToObject(gyro, "y", imu->gy_dps);
    cJSON_AddNumberToObject(gyro, "z", imu->gz_dps);

    cJSON *gact = cJSON_AddObjectToObject(obj, "gyro_activity");
    cJSON_AddBoolToObject(gact, "active", imu->gyro_active);
    cJSON_AddNumberToObject(gact, "std_dps", imu->gyro_std_dps);
    cJSON_AddNumberToObject(gact, "dev_dps", imu->gyro_dev_dps);
    cJSON_AddNumberToObject(gact, "active_sec", imu->gyro_active_sec);
    cJSON_AddNumberToObject(gact, "still_sec", imu->gyro_still_sec);
}

static void format_sta_phy(const wifi_sta_info_t *sta, char *out, size_t out_len)
{
    if (sta->phy_11n)      strlcpy(out, "802.11n", out_len);
    else if (sta->phy_11g) strlcpy(out, "802.11g", out_len);
    else if (sta->phy_11b) strlcpy(out, "802.11b", out_len);
    else if (sta->phy_lr)  strlcpy(out, "802.11lr", out_len);
    else                   strlcpy(out, "Wi-Fi", out_len);
}

static cJSON *build_clients_json_array(int *out_count)
{
    cJSON *clients = cJSON_CreateArray();
    if (out_count) *out_count = 0;

    wifi_sta_list_t sta_list = {0};
    if (esp_wifi_ap_get_sta_list(&sta_list) != ESP_OK || sta_list.num <= 0) {
        return clients;
    }

    esp_netif_t *ap_netif = app_wifi_get_ap_netif();
    if (!ap_netif) {
        ap_netif = esp_netif_get_handle_from_ifkey("WIFI_AP_DEF");
    }

    int64_t now_us = esp_timer_get_time();

    for (int i = 0; i < sta_list.num; i++) {
        const wifi_sta_info_t *sta = &sta_list.sta[i];
        cJSON *item = cJSON_CreateObject();

        char mac_str[18];
        snprintf(mac_str, sizeof(mac_str), "%02X:%02X:%02X:%02X:%02X:%02X",
                 sta->mac[0], sta->mac[1], sta->mac[2], sta->mac[3], sta->mac[4], sta->mac[5]);

        esp_ip4_addr_t ip = {0};
        if (ap_netif) {
            esp_netif_pair_mac_ip_t pair = {0};
            memcpy(pair.mac, sta->mac, 6);
            if (esp_netif_dhcps_get_clients_by_mac(ap_netif, 1, &pair) == ESP_OK) {
                ip = pair.ip;
            }
        }

        int64_t connected_sec = 0;
        if (s_sta_node_mutex && xSemaphoreTake(s_sta_node_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            struct modem_netif_sta_info *node;
            SLIST_FOREACH(node, &s_sta_list_head, field) {
                if (memcmp(node->mac, sta->mac, 6) == 0) {
                    if (ip.addr == 0 && node->ip.addr != 0) {
                        ip = node->ip;
                    }
                    connected_sec = (now_us - node->start_time) / 1000000LL;
                    if (connected_sec < 0) connected_sec = 0;
                    break;
                }
            }
            xSemaphoreGive(s_sta_node_mutex);
        }

        char ip_str[20];
        if (ip.addr != 0) {
            snprintf(ip_str, sizeof(ip_str), IPSTR, IP2STR(&ip));
        } else {
            strlcpy(ip_str, "Pending DHCP", sizeof(ip_str));
        }

        char phy_str[16];
        format_sta_phy(sta, phy_str, sizeof(phy_str));

        uint16_t aid = 0;
        esp_wifi_ap_get_sta_aid(sta->mac, &aid);

        cJSON_AddStringToObject(item, "mac", mac_str);
        cJSON_AddStringToObject(item, "ip", ip_str);
        cJSON_AddNumberToObject(item, "rssi", sta->rssi);
        cJSON_AddStringToObject(item, "phy", phy_str);
        cJSON_AddNumberToObject(item, "aid", aid);
        cJSON_AddNumberToObject(item, "connected_sec", (double)connected_sec);
        cJSON_AddItemToArray(clients, item);
    }

    if (out_count) *out_count = sta_list.num;
    return clients;
}

/* POST /api/login */
static esp_err_t api_login_post_handler(httpd_req_t *req)
{
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;
    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *u = cJSON_GetObjectItem(body, "username");
    cJSON *p = cJSON_GetObjectItem(body, "password");
    bool ok = (cJSON_IsString(u) && cJSON_IsString(p) &&
               strcmp(u->valuestring, ctx->auth_user) == 0 &&
               strcmp(p->valuestring, ctx->auth_pass) == 0);
    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "authenticated", ok);
    if (!ok) {
        httpd_resp_set_status(req, HTTPD_401);
    }
    return send_json_response(req, resp);
}

/* GET /api/system */
static esp_err_t api_system_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    esp_chip_info_t chip = {0};
    esp_chip_info(&chip);

    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);

    size_t fs_total = 0, fs_used = 0;
    esp_littlefs_info("storage", &fs_total, &fs_used);

    const esp_app_desc_t *app_desc = esp_app_get_description();
    uint32_t uptime_sec = (uint32_t)(esp_timer_get_time() / 1000000LL);

    size_t free_heap = esp_get_free_heap_size();
    size_t min_heap = esp_get_minimum_free_heap_size();
    size_t total_internal = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
    size_t free_internal = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t total_psram = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    size_t free_psram = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);

    modem_status_t mstat = {0};
    modem_manager_get_status(&mstat);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "chip_model", "ESP32-S3");
    cJSON_AddNumberToObject(root, "cores", chip.cores);
    cJSON_AddNumberToObject(root, "revision", chip.revision);
    cJSON_AddNumberToObject(root, "cpu_freq_mhz", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    cJSON_AddNumberToObject(root, "cpu_usage_pct", compute_cpu_usage_pct());
    cJSON_AddNumberToObject(root, "uptime_sec", uptime_sec);
    cJSON_AddStringToObject(root, "idf_version", esp_get_idf_version());
    cJSON_AddStringToObject(root, "app_version", app_desc ? app_desc->version : "1.0.0");
    cJSON_AddStringToObject(root, "reset_reason", reset_reason_str(esp_reset_reason()));

    cJSON *mem = cJSON_AddObjectToObject(root, "memory");
    cJSON_AddNumberToObject(mem, "heap_free", free_heap);
    cJSON_AddNumberToObject(mem, "heap_min_free", min_heap);
    cJSON_AddNumberToObject(mem, "internal_total", total_internal);
    cJSON_AddNumberToObject(mem, "internal_free", free_internal);
    cJSON_AddNumberToObject(mem, "psram_total", total_psram);
    cJSON_AddNumberToObject(mem, "psram_free", free_psram);
    cJSON_AddNumberToObject(mem, "flash_size", flash_size);
    cJSON_AddStringToObject(mem, "fs_type", "LittleFS");
    cJSON_AddNumberToObject(mem, "fs_total", fs_total);
    cJSON_AddNumberToObject(mem, "fs_used", fs_used);
    cJSON_AddNumberToObject(mem, "spiffs_total", fs_total);
    cJSON_AddNumberToObject(mem, "spiffs_used", fs_used);

    /* Quick connection summary */
    cJSON *conn = cJSON_AddObjectToObject(root, "connection");
    cJSON_AddStringToObject(conn, "ppp_state", modem_manager_ppp_state_str(mstat.ppp_state));
    cJSON_AddStringToObject(conn, "ppp_ip", mstat.ip);
    cJSON_AddNumberToObject(conn, "ppp_uptime_sec", mstat.ppp_uptime_sec);
    cJSON_AddBoolToObject(conn, "usb_connected", mstat.usb_connected);
    cJSON_AddBoolToObject(conn, "uart_ready", mstat.uart_ready);
    cJSON_AddStringToObject(conn, "operator", mstat.operator_name);
    cJSON_AddNumberToObject(conn, "signal_pct", mstat.signal_pct);
    cJSON_AddNumberToObject(conn, "rssi_dbm", mstat.rssi_dbm);
    cJSON_AddBoolToObject(conn, "flight_mode", mstat.flight_mode);
    cJSON_AddNumberToObject(conn, "cfun_mode", mstat.cfun_mode);

    /* Wi-Fi AP summary & connected clients */
    cJSON *wifi = cJSON_AddObjectToObject(root, "wifi");
    if (s_modem_wifi_config) {
        cJSON_AddStringToObject(wifi, "ssid", s_modem_wifi_config->ap_ssid);
        cJSON_AddNumberToObject(wifi, "channel", s_modem_wifi_config->channel);
        cJSON_AddStringToObject(wifi, "authmode", authmode_to_str(s_modem_wifi_config->authmode));
    }
    char ap_ip_str[16] = CONFIG_SERVER_IP;
    esp_netif_t *ap_netif = app_wifi_get_ap_netif();
    if (ap_netif) {
        esp_netif_ip_info_t ip_info = {0};
        if (esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK) {
            snprintf(ap_ip_str, sizeof(ap_ip_str), IPSTR, IP2STR(&ip_info.ip));
        }
    }
    cJSON_AddStringToObject(wifi, "ip", ap_ip_str);

    stalist_update();
    int client_count = 0;
    cJSON *clients = build_clients_json_array(&client_count);
    cJSON_AddNumberToObject(wifi, "client_count", client_count);
    cJSON_AddItemToObject(root, "clients", clients);

    /* Battery (MAX17048) & WS2812B Status LED */
    battery_status_t bat = {0};
    battery_monitor_get_status(&bat);
    cJSON *bat_obj = cJSON_AddObjectToObject(root, "battery");
    populate_battery_json(bat_obj, &bat);

    status_led_info_t led = {0};
    status_led_get_info(&led);
    cJSON *led_obj = cJSON_AddObjectToObject(root, "led");
    populate_led_json(led_obj, &led);

    mpu6050_status_t imu = {0};
    mpu6050_get_status(&imu);
    cJSON *imu_obj = cJSON_AddObjectToObject(root, "imu");
    populate_imu_json(imu_obj, &imu);

    cJSON_AddStringToObject(root, "device_mode", trip_logger_device_mode_str(trip_logger_get_device_mode()));

    return send_json_response(req, root);
}

/* GET /api/system/hardware — detailed chip, PSRAM, flash & partition dump */
static esp_err_t api_system_hardware_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    esp_chip_info_t chip = {0};
    esp_chip_info(&chip);

    uint32_t flash_size = 0;
    esp_flash_get_size(NULL, &flash_size);

    size_t fs_total = 0, fs_used = 0;
    esp_littlefs_info("storage", &fs_total, &fs_used);

    size_t int_total = heap_caps_get_total_size(MALLOC_CAP_INTERNAL);
    size_t int_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    size_t int_min = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    size_t int_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);

    size_t ps_total = heap_caps_get_total_size(MALLOC_CAP_SPIRAM);
    size_t ps_free = heap_caps_get_free_size(MALLOC_CAP_SPIRAM);
    size_t ps_min = heap_caps_get_minimum_free_size(MALLOC_CAP_SPIRAM);
    size_t ps_largest = heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM);

    bool psram_detected = false;
    size_t psram_hw_size = 0;
#if CONFIG_SPIRAM
    psram_detected = esp_psram_is_initialized();
    if (psram_detected) {
        psram_hw_size = esp_psram_get_size();
    }
#endif

    const char *psram_mode = "Disabled";
    int psram_speed_mhz = 0;
#if CONFIG_SPIRAM
#if CONFIG_SPIRAM_MODE_OCT
    psram_mode = "OPI (Octal)";
#elif CONFIG_SPIRAM_MODE_QUAD
    psram_mode = "QSPI (Quad)";
#else
    psram_mode = "SPI";
#endif
    psram_speed_mhz = CONFIG_SPIRAM_SPEED;
#endif

    const char *flash_mode = "UNKNOWN";
#if CONFIG_ESPTOOLPY_FLASHMODE_QIO
    flash_mode = "QIO";
#elif CONFIG_ESPTOOLPY_FLASHMODE_QOUT
    flash_mode = "QOUT";
#elif CONFIG_ESPTOOLPY_FLASHMODE_DIO
    flash_mode = "DIO";
#elif CONFIG_ESPTOOLPY_FLASHMODE_DOUT
    flash_mode = "DOUT";
#endif

    cJSON *root = cJSON_CreateObject();

    cJSON *chip_obj = cJSON_AddObjectToObject(root, "chip");
    cJSON_AddStringToObject(chip_obj, "model", "ESP32-S3");
    cJSON_AddNumberToObject(chip_obj, "cores", chip.cores);
    cJSON_AddNumberToObject(chip_obj, "revision_major", chip.revision / 100);
    cJSON_AddNumberToObject(chip_obj, "revision_minor", chip.revision % 100);
    cJSON_AddNumberToObject(chip_obj, "cpu_freq_mhz", CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ);
    cJSON_AddBoolToObject(chip_obj, "wifi", (chip.features & CHIP_FEATURE_WIFI_BGN) != 0);
    cJSON_AddBoolToObject(chip_obj, "ble", (chip.features & CHIP_FEATURE_BLE) != 0);
    cJSON_AddBoolToObject(chip_obj, "emb_flash", (chip.features & CHIP_FEATURE_EMB_FLASH) != 0);
    cJSON_AddBoolToObject(chip_obj, "emb_psram", (chip.features & CHIP_FEATURE_EMB_PSRAM) != 0);
    cJSON_AddStringToObject(chip_obj, "idf_version", esp_get_idf_version());
    cJSON_AddStringToObject(chip_obj, "reset_reason", reset_reason_str(esp_reset_reason()));

    cJSON *int_obj = cJSON_AddObjectToObject(root, "internal_ram");
    cJSON_AddNumberToObject(int_obj, "total", int_total);
    cJSON_AddNumberToObject(int_obj, "free", int_free);
    cJSON_AddNumberToObject(int_obj, "used", int_total > int_free ? (int_total - int_free) : 0);
    cJSON_AddNumberToObject(int_obj, "min_free", int_min);
    cJSON_AddNumberToObject(int_obj, "largest_free_block", int_largest);

    cJSON *ps_obj = cJSON_AddObjectToObject(root, "psram");
    cJSON_AddBoolToObject(ps_obj, "detected", psram_detected);
    cJSON_AddStringToObject(ps_obj, "mode", psram_mode);
    cJSON_AddNumberToObject(ps_obj, "speed_mhz", psram_speed_mhz);
    cJSON_AddNumberToObject(ps_obj, "hw_size", psram_hw_size);
    cJSON_AddNumberToObject(ps_obj, "heap_total", ps_total);
    cJSON_AddNumberToObject(ps_obj, "heap_free", ps_free);
    cJSON_AddNumberToObject(ps_obj, "heap_used", ps_total > ps_free ? (ps_total - ps_free) : 0);
    cJSON_AddNumberToObject(ps_obj, "heap_min_free", ps_min);
    cJSON_AddNumberToObject(ps_obj, "largest_free_block", ps_largest);

    cJSON *fl_obj = cJSON_AddObjectToObject(root, "flash");
    cJSON_AddNumberToObject(fl_obj, "size_bytes", flash_size);
    cJSON_AddNumberToObject(fl_obj, "size_mb", (double)flash_size / (1024.0 * 1024.0));
    cJSON_AddStringToObject(fl_obj, "mode", flash_mode);
    cJSON_AddStringToObject(fl_obj, "freq", CONFIG_ESPTOOLPY_FLASHFREQ);
    cJSON_AddStringToObject(fl_obj, "fs_type", "LittleFS");
    cJSON_AddNumberToObject(fl_obj, "fs_total", fs_total);
    cJSON_AddNumberToObject(fl_obj, "fs_used", fs_used);

    cJSON *parts = cJSON_AddArrayToObject(root, "partitions");
    esp_partition_iterator_t it = esp_partition_find(ESP_PARTITION_TYPE_ANY, ESP_PARTITION_SUBTYPE_ANY, NULL);
    while (it != NULL) {
        const esp_partition_t *p = esp_partition_get(it);
        if (p) {
            cJSON *po = cJSON_CreateObject();
            char addr_hex[16];
            snprintf(addr_hex, sizeof(addr_hex), "0x%08" PRIx32, p->address);
            cJSON_AddStringToObject(po, "label", p->label);
            cJSON_AddNumberToObject(po, "type", p->type);
            cJSON_AddNumberToObject(po, "subtype", p->subtype);
            cJSON_AddStringToObject(po, "address", addr_hex);
            cJSON_AddNumberToObject(po, "size", p->size);
            cJSON_AddItemToArray(parts, po);
        }
        it = esp_partition_next(it);
    }
    esp_partition_iterator_release(it);

    return send_json_response(req, root);
}

/* POST /api/system/reboot */
static esp_err_t api_system_reboot_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", true);
    cJSON_AddStringToObject(resp, "message", "Rebooting ESP32...");
    send_json_response(req, resp);
    schedule_reboot();
    return ESP_OK;
}

/* POST /api/system/client_kick */
static esp_err_t api_client_kick_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *mac_j = cJSON_GetObjectItem(body, "mac");
    bool kicked = false;
    if (cJSON_IsString(mac_j)) {
        unsigned int m[6];
        if (sscanf(mac_j->valuestring, "%02x:%02x:%02x:%02x:%02x:%02x",
                   &m[0], &m[1], &m[2], &m[3], &m[4], &m[5]) == 6) {
            uint8_t mac[6] = {m[0], m[1], m[2], m[3], m[4], m[5]};
            uint16_t aid = 0;
            if (esp_wifi_ap_get_sta_aid(mac, &aid) == ESP_OK) {
                esp_wifi_deauth_sta(aid);
                kicked = true;
            }
        }
    }
    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", kicked);
    return send_json_response(req, resp);
}

/* GET /api/network */
static esp_err_t api_network_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    modem_status_t st = {0};
    modem_manager_get_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "ppp_state", modem_manager_ppp_state_str(st.ppp_state));
    cJSON_AddBoolToObject(root, "usb_connected", st.usb_connected);
    cJSON_AddBoolToObject(root, "uart_ready", st.uart_ready);
    cJSON_AddBoolToObject(root, "flight_mode", st.flight_mode);
    cJSON_AddNumberToObject(root, "cfun_mode", st.cfun_mode);
    cJSON_AddStringToObject(root, "ip", st.ip);
    cJSON_AddStringToObject(root, "netmask", st.netmask);
    cJSON_AddStringToObject(root, "gateway", st.gateway);
    cJSON_AddStringToObject(root, "dns1", st.dns1);
    cJSON_AddStringToObject(root, "dns2", st.dns2);
    cJSON_AddNumberToObject(root, "ppp_uptime_sec", st.ppp_uptime_sec);
    cJSON_AddNumberToObject(root, "reconnect_count", st.reconnect_count);
    cJSON_AddStringToObject(root, "last_disconnect_reason", st.last_disconnect_reason);

    cJSON *sig = cJSON_AddObjectToObject(root, "signal");
    cJSON_AddNumberToObject(sig, "rssi", st.rssi);
    cJSON_AddNumberToObject(sig, "rssi_dbm", st.rssi_dbm);
    cJSON_AddNumberToObject(sig, "ber", st.ber);
    cJSON_AddNumberToObject(sig, "percent", st.signal_pct);

    cJSON *cell = cJSON_AddObjectToObject(root, "cellular");
    cJSON_AddStringToObject(cell, "operator", st.operator_name);
    cJSON_AddNumberToObject(cell, "cereg_stat", st.cereg_stat);
    cJSON_AddStringToObject(cell, "registration", modem_manager_reg_stat_str(st.cereg_stat));
    cJSON_AddNumberToObject(cell, "cgreg_stat", st.cgreg_stat);
    cJSON_AddStringToObject(cell, "cgreg_text", modem_manager_reg_stat_str(st.cgreg_stat));
    cJSON_AddNumberToObject(cell, "cgatt", st.cgatt_state);
    cJSON_AddNumberToObject(cell, "pdp_active", st.pdp_active);
    cJSON_AddStringToObject(cell, "active_apn", st.active_apn);
    cJSON_AddStringToObject(cell, "pdp_ip", st.pdp_ip);
    cJSON_AddStringToObject(cell, "access_tech", st.access_tech);
    cJSON_AddStringToObject(cell, "cnsmod", st.cnsmod_mode);
    cJSON_AddStringToObject(cell, "band", st.band);
    cJSON_AddBoolToObject(cell, "has_lte_metrics", st.has_lte_metrics);
    cJSON_AddNumberToObject(cell, "rsrp_dbm", st.rsrp_dbm);
    cJSON_AddNumberToObject(cell, "rsrq_db", st.rsrq_db);
    cJSON_AddStringToObject(cell, "cpsi_raw", st.cpsi_raw);
    cJSON_AddStringToObject(cell, "sim_status", st.sim_status);
    cJSON_AddStringToObject(cell, "iccid", st.iccid);

    cJSON *traffic = cJSON_AddObjectToObject(root, "traffic");
    cJSON_AddBoolToObject(traffic, "available", st.stats_available);
    cJSON_AddNumberToObject(traffic, "rx_bytes", (double)st.rx_bytes);
    cJSON_AddNumberToObject(traffic, "tx_bytes", (double)st.tx_bytes);
    cJSON_AddNumberToObject(traffic, "rx_packets", (double)st.rx_packets);
    cJSON_AddNumberToObject(traffic, "tx_packets", (double)st.tx_packets);

    cJSON *rt = cJSON_AddObjectToObject(root, "routing");
    cJSON_AddStringToObject(rt, "default_netif", st.default_netif);
    cJSON_AddBoolToObject(rt, "ap_napt", st.ap_napt_enabled);
    cJSON_AddNumberToObject(rt, "ip_fw", st.ip_fw);
    cJSON_AddNumberToObject(rt, "ip_rterr", st.ip_rterr);
    cJSON_AddNumberToObject(rt, "ip_drop", st.ip_drop);

    int client_count = 0;
    cJSON *clients = build_clients_json_array(&client_count);
    cJSON_AddNumberToObject(root, "client_count", client_count);
    cJSON_AddItemToObject(root, "clients", clients);

    return send_json_response(req, root);
}

/* POST /api/network/ping */
static esp_err_t api_network_ping_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    char target[64] = "8.8.8.8";
    uint32_t count = 4;

    cJSON *body = read_json_body(req);
    if (body) {
        cJSON *t = cJSON_GetObjectItem(body, "target");
        cJSON *c = cJSON_GetObjectItem(body, "count");
        if (cJSON_IsString(t) && t->valuestring[0]) {
            strlcpy(target, t->valuestring, sizeof(target));
        }
        if (cJSON_IsNumber(c) && c->valueint >= 1 && c->valueint <= 10) {
            count = (uint32_t)c->valueint;
        }
        cJSON_Delete(body);
    }

    modem_ping_result_t res = {0};
    modem_manager_run_ping(target, count, &res);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "success", res.success);
    cJSON_AddStringToObject(root, "target", res.target);
    cJSON_AddStringToObject(root, "resolved_ip", res.resolved_ip);
    cJSON_AddNumberToObject(root, "sent", res.sent);
    cJSON_AddNumberToObject(root, "received", res.received);
    cJSON_AddNumberToObject(root, "min_ms", res.min_ms);
    cJSON_AddNumberToObject(root, "avg_ms", res.avg_ms);
    cJSON_AddNumberToObject(root, "max_ms", res.max_ms);
    cJSON_AddNumberToObject(root, "loss_pct", res.loss_pct);
    return send_json_response(req, root);
}

/* POST /api/network/reconnect */
static esp_err_t api_network_reconnect_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    modem_manager_request_ppp_reconnect();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    cJSON_AddStringToObject(root, "message", "PPP reconnection scheduled");
    return send_json_response(req, root);
}

/* GET /api/modem/info */
static esp_err_t api_modem_info_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    modem_status_t st = {0};
    modem_manager_get_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "uart_port", CONFIG_MODEM_UART_NUM);
    cJSON_AddNumberToObject(root, "uart_tx_gpio", CONFIG_MODEM_UART_TX_GPIO);
    cJSON_AddNumberToObject(root, "uart_rx_gpio", CONFIG_MODEM_UART_RX_GPIO);
    cJSON_AddNumberToObject(root, "uart_baud", CONFIG_MODEM_UART_BAUD_RATE);
    cJSON_AddBoolToObject(root, "uart_ready", st.uart_ready);
    cJSON_AddStringToObject(root, "ppp_state", modem_manager_ppp_state_str(st.ppp_state));
    cJSON_AddBoolToObject(root, "flight_mode", st.flight_mode);
    cJSON_AddNumberToObject(root, "cfun_mode", st.cfun_mode);
    cJSON_AddStringToObject(root, "manufacturer", st.manufacturer);
    cJSON_AddStringToObject(root, "model", st.model);
    cJSON_AddStringToObject(root, "revision", st.revision);
    cJSON_AddStringToObject(root, "imei", st.imei);
    cJSON_AddStringToObject(root, "imsi", st.imsi);
    cJSON_AddStringToObject(root, "iccid", st.iccid);
    cJSON_AddStringToObject(root, "sim_status", st.sim_status);
    return send_json_response(req, root);
}

/* POST /api/modem/at */
static esp_err_t api_modem_at_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *cmd_j = cJSON_GetObjectItem(body, "cmd");
    cJSON *to_j = cJSON_GetObjectItem(body, "timeout_ms");
    if (!cJSON_IsString(cmd_j) || cmd_j->valuestring[0] == '\0') {
        cJSON_Delete(body);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing 'cmd'");
        return ESP_FAIL;
    }

    char cmd[128];
    strlcpy(cmd, cmd_j->valuestring, sizeof(cmd));
    uint32_t timeout_ms = 3000;
    if (cJSON_IsNumber(to_j) && to_j->valueint >= 500 && to_j->valueint <= 15000) {
        timeout_ms = (uint32_t)to_j->valueint;
    }
    cJSON_Delete(body);

    char *resp_buf = psram_calloc(1, 2048);
    if (!resp_buf) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    uint32_t elapsed_ms = 0;
    status_led_flash(255, 255, 255, 160);
    esp_err_t err = modem_manager_send_at(cmd, resp_buf, 2048, timeout_ms, &elapsed_ms);

    const char *status_str = "error";
    if (err == ESP_OK) status_str = "ok";
    else if (err == ESP_ERR_TIMEOUT) status_str = "timeout";

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "cmd", cmd);
    cJSON_AddStringToObject(root, "status", status_str);
    cJSON_AddStringToObject(root, "response", resp_buf);
    cJSON_AddNumberToObject(root, "elapsed_ms", elapsed_ms);
    free(resp_buf);
    return send_json_response(req, root);
}

/* GET /api/modem/usb — USB Host device enumeration (VID, PID, interfaces & endpoints) */
static const char *usb_ep_type_str(uint8_t attr)
{
    switch (attr & 0x03) {
    case 0: return "Control";
    case 1: return "Iso";
    case 2: return "Bulk";
    case 3: return "Interrupt";
    default: return "Unknown";
    }
}

static esp_err_t api_modem_usb_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    modem_usb_dev_info_t *devs = psram_calloc(MODEM_MAX_USB_DEVICES, sizeof(modem_usb_dev_info_t));
    if (!devs) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }
    size_t dev_cnt = modem_manager_get_usb_devices(devs, MODEM_MAX_USB_DEVICES);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "count", (double)dev_cnt);

    cJSON *arr = cJSON_CreateArray();
    for (size_t i = 0; i < dev_cnt; i++) {
        const modem_usb_dev_info_t *d = &devs[i];
        cJSON *dj = cJSON_CreateObject();
        char buf[16];
        cJSON_AddNumberToObject(dj, "dev_addr", d->dev_addr);
        snprintf(buf, sizeof(buf), "0x%04X", d->vid);
        cJSON_AddStringToObject(dj, "vid", buf);
        snprintf(buf, sizeof(buf), "0x%04X", d->pid);
        cJSON_AddStringToObject(dj, "pid", buf);
        snprintf(buf, sizeof(buf), "%u.%02u", (d->bcd_usb >> 8) & 0xFF, d->bcd_usb & 0xFF);
        cJSON_AddStringToObject(dj, "usb_version", buf);
        snprintf(buf, sizeof(buf), "0x%04X", d->bcd_device);
        cJSON_AddStringToObject(dj, "bcd_device", buf);
        snprintf(buf, sizeof(buf), "0x%02X/0x%02X/0x%02X", d->dev_class, d->dev_subclass, d->dev_protocol);
        cJSON_AddStringToObject(dj, "device_class", buf);
        cJSON_AddBoolToObject(dj, "matched_modem", d->matched_modem);
        cJSON_AddStringToObject(dj, "matched_name", d->matched_name);
        cJSON_AddNumberToObject(dj, "matched_ppp_itf", d->matched_ppp_itf);

        cJSON *intfs = cJSON_CreateArray();
        for (uint8_t j = 0; j < d->num_interfaces; j++) {
            const modem_usb_intf_info_t *itf = &d->interfaces[j];
            cJSON *ij = cJSON_CreateObject();
            cJSON_AddNumberToObject(ij, "num", itf->intf_num);
            cJSON_AddNumberToObject(ij, "alt", itf->alt_setting);
            snprintf(buf, sizeof(buf), "0x%02X/0x%02X/0x%02X", itf->intf_class, itf->intf_subclass, itf->intf_protocol);
            cJSON_AddStringToObject(ij, "class", buf);

            cJSON *eps = cJSON_CreateArray();
            for (uint8_t k = 0; k < itf->num_endpoints; k++) {
                const modem_usb_ep_info_t *ep = &itf->endpoints[k];
                cJSON *ej = cJSON_CreateObject();
                snprintf(buf, sizeof(buf), "0x%02X", ep->addr);
                cJSON_AddStringToObject(ej, "addr", buf);
                cJSON_AddStringToObject(ej, "dir", (ep->addr & 0x80) ? "IN" : "OUT");
                cJSON_AddStringToObject(ej, "type", usb_ep_type_str(ep->attr));
                cJSON_AddNumberToObject(ej, "mps", ep->max_pkt_size);
                cJSON_AddItemToArray(eps, ej);
            }
            cJSON_AddItemToObject(ij, "endpoints", eps);
            cJSON_AddItemToArray(intfs, ij);
        }
        cJSON_AddItemToObject(dj, "interfaces", intfs);
        cJSON_AddItemToArray(arr, dj);
    }
    free(devs);
    cJSON_AddItemToObject(root, "devices", arr);

    modem_usb_supported_id_t sup[8];
    size_t sup_cnt = modem_manager_get_supported_usb_ids(sup, 8);
    cJSON *sup_arr = cJSON_CreateArray();
    for (size_t i = 0; i < sup_cnt; i++) {
        cJSON *sj = cJSON_CreateObject();
        char buf[16];
        snprintf(buf, sizeof(buf), "0x%04X", sup[i].vid);
        cJSON_AddStringToObject(sj, "vid", buf);
        snprintf(buf, sizeof(buf), "0x%04X", sup[i].pid);
        cJSON_AddStringToObject(sj, "pid", buf);
        cJSON_AddNumberToObject(sj, "ppp_itf", sup[i].modem_itf_num);
        cJSON_AddStringToObject(sj, "name", sup[i].name);
        cJSON_AddItemToArray(sup_arr, sj);
    }
    cJSON_AddItemToObject(root, "supported", sup_arr);

    return send_json_response(req, root);
}

/* POST /api/modem/reset */
static esp_err_t api_modem_reset_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    bool hard = false;
    cJSON *body = read_json_body(req);
    if (body) {
        cJSON *h = cJSON_GetObjectItem(body, "hard");
        if (cJSON_IsBool(h)) {
            hard = cJSON_IsTrue(h);
        }
        cJSON_Delete(body);
    }

    esp_err_t err = modem_manager_reset_modem(hard);
    cJSON *root = cJSON_CreateObject();
    if (err != ESP_OK) {
        cJSON_AddBoolToObject(root, "ok", false);
        cJSON_AddStringToObject(root, "message", "Modem reset already in progress or modem still booting — please wait");
    } else {
        cJSON_AddBoolToObject(root, "ok", true);
        cJSON_AddStringToObject(root, "message", hard ? "Modem hardware power-cycle scheduled" : "Modem soft reset scheduled");
    }
    return send_json_response(req, root);
}

/* POST /api/modem/clear_apn */
static esp_err_t api_modem_clear_apn_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    esp_err_t err = modem_manager_clear_stored_apn();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    cJSON_AddStringToObject(root, "message",
                            err == ESP_OK ? "Stored CID 1 APN flushed (AT+CFUN=0 -> AT+CGDCONT=1,\"IP\",\"\" -> AT+CFUN=1)"
                                          : "Failed to clear stored APN over UART1");
    return send_json_response(req, root);
}

/* POST /api/modem/flight_mode */
static esp_err_t api_modem_flight_mode_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *en_j = cJSON_GetObjectItem(body, "enable");
    if (!cJSON_IsBool(en_j)) {
        cJSON_Delete(body);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing boolean 'enable'");
        return ESP_FAIL;
    }
    bool enable = cJSON_IsTrue(en_j);
    cJSON_Delete(body);

    esp_err_t err = modem_manager_set_flight_mode(enable);

    modem_status_t st = {0};
    modem_manager_get_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    cJSON_AddBoolToObject(root, "flight_mode", st.flight_mode);
    cJSON_AddNumberToObject(root, "cfun_mode", st.cfun_mode);
    if (err == ESP_OK) {
        cJSON_AddStringToObject(root, "message",
                                enable ? "Flight mode enabled (AT+CFUN=4) — cellular RF & RNDIS off, GNSS remains active"
                                       : "Normal operation enabled (AT+CFUN=1) — cellular RF & RNDIS reconnecting");
    } else {
        cJSON_AddStringToObject(root, "message",
                                enable ? "Failed to enable flight mode (AT+CFUN=4)"
                                       : "Failed to restore normal mode (AT+CFUN=1)");
    }
    return send_json_response(req, root);
}

/* GET /api/location */
static esp_err_t api_location_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    modem_location_t cur = {0};
    bool gnss_powered = false;
    modem_manager_get_current_location(&cur, &gnss_powered);

    modem_settings_t cfg = {0};
    modem_manager_get_settings(&cfg);

    modem_location_t *hist = psram_calloc(MODEM_MAX_LOCATION_HISTORY, sizeof(modem_location_t));
    size_t count = 0;
    if (hist) {
        count = modem_manager_get_location_history(hist, MODEM_MAX_LOCATION_HISTORY);
    }

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "gnss_enabled", cfg.gnss_enable);
    cJSON_AddBoolToObject(root, "gnss_powered", gnss_powered);
    cJSON_AddNumberToObject(root, "poll_interval_sec", cfg.gps_poll_interval_sec);
    cJSON_AddNumberToObject(root, "history_limit", cfg.gps_history_limit);

    cJSON *cur_obj = cJSON_AddObjectToObject(root, "current");
    cJSON_AddBoolToObject(cur_obj, "valid", cur.valid);
    cJSON_AddNumberToObject(cur_obj, "lat", cur.latitude);
    cJSON_AddNumberToObject(cur_obj, "lon", cur.longitude);
    cJSON_AddNumberToObject(cur_obj, "alt", cur.altitude_m);
    cJSON_AddNumberToObject(cur_obj, "speed_kn", cur.speed_knots);
    cJSON_AddNumberToObject(cur_obj, "course", cur.course_deg);
    cJSON_AddStringToObject(cur_obj, "date", cur.date);
    cJSON_AddStringToObject(cur_obj, "utc", cur.utc_time);
    cJSON_AddNumberToObject(cur_obj, "uptime_sec", cur.uptime_sec);
    cJSON_AddNumberToObject(cur_obj, "fix_mode", cur.fix_mode);
    cJSON_AddNumberToObject(cur_obj, "gps_svs", cur.gps_svs);
    cJSON_AddNumberToObject(cur_obj, "glonass_svs", cur.glonass_svs);
    cJSON_AddNumberToObject(cur_obj, "beidou_svs", cur.beidou_svs);
    cJSON_AddNumberToObject(cur_obj, "galileo_svs", cur.galileo_svs);
    cJSON_AddNumberToObject(cur_obj, "total_svs", cur.gps_svs + cur.glonass_svs + cur.beidou_svs + cur.galileo_svs);
    cJSON_AddNumberToObject(cur_obj, "pdop", cur.pdop);
    cJSON_AddNumberToObject(cur_obj, "hdop", cur.hdop);
    cJSON_AddNumberToObject(cur_obj, "vdop", cur.vdop);

    cJSON *arr = cJSON_AddArrayToObject(root, "history");
    for (size_t i = 0; i < count; i++) {
        cJSON *pt = cJSON_CreateObject();
        cJSON_AddNumberToObject(pt, "lat", hist[i].latitude);
        cJSON_AddNumberToObject(pt, "lon", hist[i].longitude);
        cJSON_AddNumberToObject(pt, "alt", hist[i].altitude_m);
        cJSON_AddNumberToObject(pt, "speed_kn", hist[i].speed_knots);
        cJSON_AddStringToObject(pt, "date", hist[i].date);
        cJSON_AddStringToObject(pt, "utc", hist[i].utc_time);
        cJSON_AddNumberToObject(pt, "uptime_sec", hist[i].uptime_sec);
        cJSON_AddItemToArray(arr, pt);
    }
    free(hist);

    return send_json_response(req, root);
}

/* POST /api/location/clear */
static esp_err_t api_location_clear_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    modem_manager_clear_location_history();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    return send_json_response(req, root);
}

/* GET /api/settings */
static esp_err_t api_settings_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;

    modem_settings_t mcfg = {0};
    modem_manager_get_settings(&mcfg);

    cJSON *root = cJSON_CreateObject();

    cJSON *wifi = cJSON_AddObjectToObject(root, "wifi");
    if (s_modem_wifi_config) {
        cJSON_AddStringToObject(wifi, "ap_ssid", s_modem_wifi_config->ap_ssid);
        cJSON_AddStringToObject(wifi, "ap_password", s_modem_wifi_config->ap_password);
        cJSON_AddNumberToObject(wifi, "channel", s_modem_wifi_config->channel);
        cJSON_AddStringToObject(wifi, "authmode", authmode_to_str(s_modem_wifi_config->authmode));
        cJSON_AddNumberToObject(wifi, "bandwidth", (s_modem_wifi_config->bandwidth == WIFI_BW_HT40) ? 40 : 20);
        cJSON_AddNumberToObject(wifi, "max_connection", s_modem_wifi_config->max_connection);
        cJSON_AddBoolToObject(wifi, "ssid_hidden", s_modem_wifi_config->ssid_hidden != 0);
    }

    cJSON *cell = cJSON_AddObjectToObject(root, "cellular");
    cJSON_AddBoolToObject(cell, "pdp_enable", mcfg.pdp_enable);
    cJSON_AddStringToObject(cell, "apn", mcfg.apn);
    cJSON_AddNumberToObject(cell, "apn_auth", mcfg.apn_auth);
    cJSON_AddStringToObject(cell, "apn_user", mcfg.apn_user);
    cJSON_AddStringToObject(cell, "apn_pass", mcfg.apn_pass);
    cJSON_AddBoolToObject(cell, "auto_reconnect", mcfg.auto_reconnect);

    cJSON *gnss = cJSON_AddObjectToObject(root, "gnss");
    cJSON_AddBoolToObject(gnss, "enable", mcfg.gnss_enable);
    cJSON_AddNumberToObject(gnss, "poll_interval_sec", mcfg.gps_poll_interval_sec);
    cJSON_AddNumberToObject(gnss, "history_limit", mcfg.gps_history_limit);

    cJSON *auth = cJSON_AddObjectToObject(root, "auth");
    cJSON_AddStringToObject(auth, "username", ctx->auth_user);

    return send_json_response(req, root);
}

/* POST /api/settings */
static esp_err_t api_settings_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    bool reboot_needed = false;

    /* 1. Wi-Fi SoftAP Settings */
    cJSON *wifi = cJSON_GetObjectItem(body, "wifi");
    if (cJSON_IsObject(wifi) && s_modem_wifi_config) {
        cJSON *v;
        if ((v = cJSON_GetObjectItem(wifi, "ap_ssid")) && cJSON_IsString(v) && v->valuestring[0]) {
            strlcpy(s_modem_wifi_config->ap_ssid, v->valuestring, sizeof(s_modem_wifi_config->ap_ssid));
            nvs_set_str_key("ssid", s_modem_wifi_config->ap_ssid);
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "ap_password")) && cJSON_IsString(v)) {
            strlcpy(s_modem_wifi_config->ap_password, v->valuestring, sizeof(s_modem_wifi_config->ap_password));
            nvs_set_str_key("password", s_modem_wifi_config->ap_password);
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "authmode")) && cJSON_IsString(v)) {
            s_modem_wifi_config->authmode = str_to_authmode(v->valuestring);
            nvs_set_str_key("auth_mode", v->valuestring);
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "channel")) && cJSON_IsNumber(v) && v->valueint >= 1 && v->valueint <= 13) {
            char buf[8];
            s_modem_wifi_config->channel = v->valueint;
            snprintf(buf, sizeof(buf), "%d", v->valueint);
            nvs_set_str_key("channel", buf);
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "bandwidth")) && cJSON_IsNumber(v)) {
            s_modem_wifi_config->bandwidth = (v->valueint == 40) ? WIFI_BW_HT40 : WIFI_BW_HT20;
            nvs_set_str_key("bandwidth", (v->valueint == 40) ? "40" : "20");
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "max_connection")) && cJSON_IsNumber(v) && v->valueint >= 1 && v->valueint <= 10) {
            char buf[8];
            s_modem_wifi_config->max_connection = v->valueint;
            snprintf(buf, sizeof(buf), "%d", v->valueint);
            nvs_set_str_key("max_connection", buf);
            reboot_needed = true;
        }
        if ((v = cJSON_GetObjectItem(wifi, "ssid_hidden")) && cJSON_IsBool(v)) {
            s_modem_wifi_config->ssid_hidden = cJSON_IsTrue(v) ? 1 : 0;
            nvs_set_str_key("hide_ssid", s_modem_wifi_config->ssid_hidden ? "true" : "false");
            reboot_needed = true;
        }
    }

    /* 2. Cellular / PPP & GNSS Settings */
    modem_settings_t mcfg = {0};
    modem_manager_get_settings(&mcfg);
    bool modem_cfg_dirty = false;

    cJSON *cell = cJSON_GetObjectItem(body, "cellular");
    if (cJSON_IsObject(cell)) {
        cJSON *v;
        if ((v = cJSON_GetObjectItem(cell, "pdp_enable")) && cJSON_IsBool(v)) {
            mcfg.pdp_enable = cJSON_IsTrue(v);
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(cell, "apn")) && cJSON_IsString(v)) {
            strlcpy(mcfg.apn, v->valuestring, sizeof(mcfg.apn));
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(cell, "apn_auth")) && cJSON_IsNumber(v)) {
            mcfg.apn_auth = (uint8_t)v->valueint;
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(cell, "apn_user")) && cJSON_IsString(v)) {
            strlcpy(mcfg.apn_user, v->valuestring, sizeof(mcfg.apn_user));
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(cell, "apn_pass")) && cJSON_IsString(v)) {
            strlcpy(mcfg.apn_pass, v->valuestring, sizeof(mcfg.apn_pass));
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(cell, "auto_reconnect")) && cJSON_IsBool(v)) {
            mcfg.auto_reconnect = cJSON_IsTrue(v);
            modem_cfg_dirty = true;
        }
    }

    cJSON *gnss = cJSON_GetObjectItem(body, "gnss");
    if (cJSON_IsObject(gnss)) {
        cJSON *v;
        if ((v = cJSON_GetObjectItem(gnss, "enable")) && cJSON_IsBool(v)) {
            mcfg.gnss_enable = cJSON_IsTrue(v);
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(gnss, "poll_interval_sec")) && cJSON_IsNumber(v)) {
            mcfg.gps_poll_interval_sec = (uint32_t)v->valueint;
            modem_cfg_dirty = true;
        }
        if ((v = cJSON_GetObjectItem(gnss, "history_limit")) && cJSON_IsNumber(v)) {
            mcfg.gps_history_limit = (uint32_t)v->valueint;
            modem_cfg_dirty = true;
        }
    }

    if (modem_cfg_dirty) {
        modem_manager_set_settings(&mcfg);
    }

    /* 3. Web Admin Auth Credentials */
    cJSON *auth = cJSON_GetObjectItem(body, "auth");
    if (cJSON_IsObject(auth)) {
        cJSON *u = cJSON_GetObjectItem(auth, "username");
        cJSON *p = cJSON_GetObjectItem(auth, "password");
        if (cJSON_IsString(u) && u->valuestring[0]) {
            strlcpy(ctx->auth_user, u->valuestring, sizeof(ctx->auth_user));
            nvs_set_str_key("web_user", ctx->auth_user);
        }
        if (cJSON_IsString(p) && p->valuestring[0]) {
            strlcpy(ctx->auth_pass, p->valuestring, sizeof(ctx->auth_pass));
            nvs_set_str_key("web_pass", ctx->auth_pass);
        }
    }

    bool do_reboot = false;
    cJSON *rb = cJSON_GetObjectItem(body, "reboot");
    if (cJSON_IsBool(rb) && cJSON_IsTrue(rb)) {
        do_reboot = true;
    }

    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", true);
    cJSON_AddBoolToObject(resp, "reboot_recommended", reboot_needed);
    cJSON_AddBoolToObject(resp, "rebooting", do_reboot);
    send_json_response(req, resp);

    if (do_reboot) {
        schedule_reboot();
    }
    return ESP_OK;
}

/* GET /api/clients */
static esp_err_t api_clients_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    stalist_update();
    int count = 0;
    cJSON *clients = build_clients_json_array(&count);

    cJSON *root = cJSON_CreateObject();
    if (s_modem_wifi_config) {
        cJSON_AddStringToObject(root, "ap_ssid", s_modem_wifi_config->ap_ssid);
        cJSON_AddNumberToObject(root, "channel", s_modem_wifi_config->channel);
        cJSON_AddNumberToObject(root, "max_connection", s_modem_wifi_config->max_connection);
    }
    char ap_ip_str[16] = CONFIG_SERVER_IP;
    esp_netif_t *ap_netif = app_wifi_get_ap_netif();
    if (ap_netif) {
        esp_netif_ip_info_t ip_info = {0};
        if (esp_netif_get_ip_info(ap_netif, &ip_info) == ESP_OK) {
            snprintf(ap_ip_str, sizeof(ap_ip_str), IPSTR, IP2STR(&ip_info.ip));
        }
    }
    cJSON_AddStringToObject(root, "ap_ip", ap_ip_str);
    cJSON_AddNumberToObject(root, "count", count);
    cJSON_AddItemToObject(root, "clients", clients);
    return send_json_response(req, root);
}

/* GET /api/trip */
static esp_err_t api_trip_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    trip_logger_config_t cfg = {0};
    trip_logger_status_t st = {0};
    trip_logger_get_config(&cfg);
    trip_logger_get_status(&st);

    cJSON *root = cJSON_CreateObject();

    cJSON *cj = cJSON_AddObjectToObject(root, "config");
    cJSON_AddBoolToObject(cj, "enabled", cfg.enabled);
    cJSON_AddStringToObject(cj, "endpoint_url", cfg.endpoint_url);
    cJSON_AddStringToObject(cj, "api_key", cfg.api_key);
    cJSON_AddStringToObject(cj, "device_id", cfg.device_id);
    cJSON_AddNumberToObject(cj, "log_interval_sec", cfg.log_interval_sec);
    cJSON_AddNumberToObject(cj, "trip_timeout_sec", cfg.trip_timeout_sec);
    cJSON_AddNumberToObject(cj, "gps_drift_radius_m", cfg.gps_drift_radius_m);
    cJSON_AddNumberToObject(cj, "motion_g_threshold", cfg.motion_g_threshold);
    cJSON_AddBoolToObject(cj, "tls_skip_verify", cfg.tls_skip_verify);

    cJSON *sj = cJSON_AddObjectToObject(root, "status");
    cJSON_AddStringToObject(sj, "state", trip_logger_state_str(st.state));
    cJSON_AddNumberToObject(sj, "total_trips_completed", st.total_trips_completed);
    cJSON_AddNumberToObject(sj, "queued_records", st.queued_records);
    cJSON_AddNumberToObject(sj, "queue_bytes", st.queue_bytes);
    cJSON_AddNumberToObject(sj, "total_pushed_records", st.total_pushed_records);
    cJSON_AddNumberToObject(sj, "push_success_count", st.push_success_count);
    cJSON_AddNumberToObject(sj, "push_fail_count", st.push_fail_count);
    cJSON_AddNumberToObject(sj, "last_http_status", st.last_http_status);
    cJSON_AddNumberToObject(sj, "last_push_uptime_sec", st.last_push_uptime_sec);
    cJSON_AddStringToObject(sj, "last_push_error", st.last_push_error);

    cJSON *tj = cJSON_AddObjectToObject(sj, "active_trip");
    cJSON_AddStringToObject(tj, "trip_id", st.active_trip.trip_id);
    cJSON_AddNumberToObject(tj, "duration_sec", st.active_trip.duration_sec);
    cJSON_AddNumberToObject(tj, "still_sec", st.active_trip.still_sec);
    cJSON_AddNumberToObject(tj, "point_count", st.active_trip.point_count);
    cJSON_AddNumberToObject(tj, "distance_km", st.active_trip.distance_km);
    cJSON_AddNumberToObject(tj, "max_speed_kmh", st.active_trip.max_speed_kmh);
    cJSON_AddNumberToObject(tj, "peak_g", st.active_trip.peak_g);
    cJSON_AddNumberToObject(tj, "max_pitch_deg", st.active_trip.max_pitch_deg);
    cJSON_AddNumberToObject(tj, "max_roll_deg", st.active_trip.max_roll_deg);
    cJSON_AddBoolToObject(tj, "has_start_fix", st.active_trip.has_start_fix);
    cJSON_AddNumberToObject(tj, "start_lat", st.active_trip.start_lat);
    cJSON_AddNumberToObject(tj, "start_lon", st.active_trip.start_lon);
    cJSON_AddBoolToObject(tj, "has_end_fix", st.active_trip.has_end_fix);
    cJSON_AddNumberToObject(tj, "end_lat", st.active_trip.end_lat);
    cJSON_AddNumberToObject(tj, "end_lon", st.active_trip.end_lon);
    cJSON_AddStringToObject(tj, "started_utc", st.active_trip.started_utc);

    return send_json_response(req, root);
}

/* POST /api/trip/config */
static esp_err_t api_trip_config_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    trip_logger_config_t cfg = {0};
    trip_logger_get_config(&cfg);

    cJSON *v;
    if ((v = cJSON_GetObjectItem(body, "enabled")) && cJSON_IsBool(v)) cfg.enabled = cJSON_IsTrue(v);
    if ((v = cJSON_GetObjectItem(body, "endpoint_url")) && cJSON_IsString(v)) {
        strlcpy(cfg.endpoint_url, v->valuestring, sizeof(cfg.endpoint_url));
    }
    if ((v = cJSON_GetObjectItem(body, "api_key")) && cJSON_IsString(v)) {
        strlcpy(cfg.api_key, v->valuestring, sizeof(cfg.api_key));
    }
    if ((v = cJSON_GetObjectItem(body, "device_id")) && cJSON_IsString(v) && v->valuestring[0]) {
        strlcpy(cfg.device_id, v->valuestring, sizeof(cfg.device_id));
    }
    if ((v = cJSON_GetObjectItem(body, "log_interval_sec")) && cJSON_IsNumber(v)) cfg.log_interval_sec = (uint32_t)v->valueint;
    if ((v = cJSON_GetObjectItem(body, "trip_timeout_sec")) && cJSON_IsNumber(v)) cfg.trip_timeout_sec = (uint32_t)v->valueint;
    if ((v = cJSON_GetObjectItem(body, "gps_drift_radius_m")) && cJSON_IsNumber(v)) cfg.gps_drift_radius_m = (uint32_t)v->valueint;
    if ((v = cJSON_GetObjectItem(body, "motion_g_threshold")) && cJSON_IsNumber(v)) cfg.motion_g_threshold = (float)v->valuedouble;
    if ((v = cJSON_GetObjectItem(body, "tls_skip_verify")) && cJSON_IsBool(v)) cfg.tls_skip_verify = cJSON_IsTrue(v);

    cJSON_Delete(body);

    esp_err_t err = trip_logger_set_config(&cfg);
    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", err == ESP_OK);
    return send_json_response(req, resp);
}

/* POST /api/trip/action */
static esp_err_t api_trip_action_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *act = cJSON_GetObjectItem(body, "action");
    if (!cJSON_IsString(act) || !act->valuestring[0]) {
        cJSON_Delete(body);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing action");
        return ESP_FAIL;
    }

    esp_err_t err = ESP_OK;
    const char *msg = "OK";
    if (strcmp(act->valuestring, "start_trip") == 0) {
        err = trip_logger_manual_start();
        msg = "Trip started";
    } else if (strcmp(act->valuestring, "end_trip") == 0) {
        err = trip_logger_manual_end("manual");
        msg = "Trip finalized and queued for upload";
    } else if (strcmp(act->valuestring, "push_now") == 0) {
        err = trip_logger_push_now();
        msg = "Upload triggered";
    } else if (strcmp(act->valuestring, "clear_queue") == 0) {
        err = trip_logger_clear_queue();
        msg = "LittleFS queue cleared";
    } else {
        err = ESP_ERR_INVALID_ARG;
        msg = "Unknown action";
    }
    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", err == ESP_OK);
    cJSON_AddStringToObject(resp, "message", msg);
    return send_json_response(req, resp);
}

/* GET /api/sleep_test */
static esp_err_t api_sleep_test_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    sleep_test_status_t st = {0};
    trip_logger_sleep_test_get_status(&st);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddStringToObject(root, "phase", trip_logger_sleep_test_phase_str(st.phase));
    cJSON_AddNumberToObject(root, "wake_count", st.wake_count);
    cJSON_AddBoolToObject(root, "woken_by_mpu", st.woken_by_mpu);
    cJSON_AddBoolToObject(root, "gps_fix_acquired", st.gps_fix_acquired);
    cJSON_AddBoolToObject(root, "wifi_off_triggered", st.wifi_off_triggered);
    cJSON_AddNumberToObject(root, "wifi_idle_sec", st.wifi_idle_sec);
    cJSON_AddNumberToObject(root, "wifi_idle_timeout_sec", st.wifi_idle_timeout_sec);
    cJSON_AddNumberToObject(root, "ap_clients_connected", st.ap_clients_connected);
    cJSON_AddBoolToObject(root, "light_sleep_pulse", st.light_sleep_pulse);
    cJSON_AddStringToObject(root, "status_note", st.status_note);
    return send_json_response(req, root);
}

/* POST /api/sleep_test */
static esp_err_t api_sleep_test_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *lp = cJSON_GetObjectItem(body, "light_sleep_pulse");
    if (cJSON_IsBool(lp)) {
        trip_logger_sleep_test_set_mode(cJSON_IsTrue(lp));
    }

    cJSON *act = cJSON_GetObjectItem(body, "action");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    const char *msg = "Unknown action";
    if (cJSON_IsString(act)) {
        if (strcmp(act->valuestring, "start") == 0) {
            err = trip_logger_sleep_test_start();
            msg = (err == ESP_OK)
                ? "Entering sleep in <1s (GPIO33 OFF). Move the MPU-6050 to wake ESP32-S3, 4G & GPS."
                : "MPU-6050 not detected on I2C1 (cannot arm wake interrupt).";
        } else if (strcmp(act->valuestring, "reset") == 0) {
            err = trip_logger_sleep_test_reset();
            msg = "Sleep & Wake-Up test reset to IDLE.";
        } else if (strcmp(act->valuestring, "config") == 0) {
            err = ESP_OK;
            msg = "Parked sleep mode saved.";
        }
    } else if (cJSON_IsBool(lp)) {
        err = ESP_OK;
        msg = "Parked sleep mode saved.";
    }
    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", err == ESP_OK);
    cJSON_AddStringToObject(resp, "message", msg);
    return send_json_response(req, resp);
}

/* POST /api/mode — switch overarching device mode ("wifi_ap" | "car_tracker") */
static esp_err_t api_mode_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *m = cJSON_GetObjectItem(body, "mode");
    esp_err_t err = ESP_ERR_INVALID_ARG;
    device_mode_t new_mode = trip_logger_get_device_mode();
    if (cJSON_IsString(m)) {
        if (strcmp(m->valuestring, "wifi_ap") == 0) {
            new_mode = DEVICE_MODE_WIFI_AP;
            err = trip_logger_set_device_mode(new_mode);
        } else if (strcmp(m->valuestring, "car_tracker") == 0) {
            new_mode = DEVICE_MODE_CAR_TRACKER;
            err = trip_logger_set_device_mode(new_mode);
        }
    }
    cJSON_Delete(body);

    cJSON *resp = cJSON_CreateObject();
    cJSON_AddBoolToObject(resp, "ok", err == ESP_OK);
    cJSON_AddStringToObject(resp, "device_mode", trip_logger_device_mode_str(new_mode));
    cJSON_AddStringToObject(resp, "message",
                            (new_mode == DEVICE_MODE_CAR_TRACKER)
                                ? "Switched to Car Tracker mode (auto-log, upload on stop, parked sleep)."
                                : "Switched to WiFi Access Point mode (always-on AP, no auto-logging/sleep).");
    return send_json_response(req, resp);
}

/* GET /api/imu */
static esp_err_t api_imu_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    mpu6050_status_t imu = {0};
    mpu6050_get_status(&imu);
    cJSON *root = cJSON_CreateObject();
    populate_imu_json(root, &imu);
    return send_json_response(req, root);
}

/* POST /api/imu/calibrate */
static esp_err_t api_imu_calibrate_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    esp_err_t err = mpu6050_calibrate();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    return send_json_response(req, root);
}

/* GET /api/imu/config */
static esp_err_t api_imu_config_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    float mad_dps = 0.30f;
    uint32_t avg_sec = 5;
    mpu6050_get_gyro_wake_config(&mad_dps, &avg_sec);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "gyro_wake_dps", mad_dps);
    cJSON_AddNumberToObject(root, "gyro_wake_sec", avg_sec);
    return send_json_response(req, root);
}

/* POST /api/imu/config */
static esp_err_t api_imu_config_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    float mad_dps = 0.30f;
    uint32_t avg_sec = 5;
    mpu6050_get_gyro_wake_config(&mad_dps, &avg_sec);

    cJSON *j_dps = cJSON_GetObjectItem(body, "gyro_wake_dps");
    cJSON *j_sec = cJSON_GetObjectItem(body, "gyro_wake_sec");
    if (cJSON_IsNumber(j_dps)) mad_dps = (float)j_dps->valuedouble;
    if (cJSON_IsNumber(j_sec)) avg_sec = (uint32_t)j_sec->valueint;
    cJSON_Delete(body);

    esp_err_t err = mpu6050_set_gyro_wake_config(mad_dps, avg_sec);
    mpu6050_get_gyro_wake_config(&mad_dps, &avg_sec);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    cJSON_AddNumberToObject(root, "gyro_wake_dps", mad_dps);
    cJSON_AddNumberToObject(root, "gyro_wake_sec", avg_sec);
    return send_json_response(req, root);
}

/* GET /api/imu/log */
static esp_err_t api_imu_log_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    mpu6050_log_status_t st = {0};
    mpu6050_log_get_status(&st);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "active", st.active);
    cJSON_AddBoolToObject(root, "file_exists", st.file_exists);
    cJSON_AddNumberToObject(root, "samples_logged", st.samples_logged);
    cJSON_AddNumberToObject(root, "file_bytes", st.file_bytes);
    cJSON_AddNumberToObject(root, "max_bytes", st.max_bytes);
    return send_json_response(req, root);
}

/* POST /api/imu/log */
static esp_err_t api_imu_log_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }
    cJSON *act = cJSON_GetObjectItem(body, "action");
    const char *action = cJSON_IsString(act) ? act->valuestring : "";

    esp_err_t err = ESP_ERR_INVALID_ARG;
    if (strcmp(action, "start") == 0) {
        err = mpu6050_log_start();
    } else if (strcmp(action, "stop") == 0) {
        err = mpu6050_log_stop();
    } else if (strcmp(action, "clear") == 0) {
        err = mpu6050_log_clear();
    }
    cJSON_Delete(body);

    mpu6050_log_status_t st = {0};
    mpu6050_log_get_status(&st);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    cJSON_AddBoolToObject(root, "active", st.active);
    cJSON_AddBoolToObject(root, "file_exists", st.file_exists);
    cJSON_AddNumberToObject(root, "samples_logged", st.samples_logged);
    cJSON_AddNumberToObject(root, "file_bytes", st.file_bytes);
    cJSON_AddNumberToObject(root, "max_bytes", st.max_bytes);
    return send_json_response(req, root);
}

/* GET /api/imu/log/download */
static esp_err_t api_imu_log_download_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;
    int fd = open(mpu6050_log_file_path(), O_RDONLY, 0);
    if (fd == -1) {
        httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "No MPU log file recorded");
        return ESP_FAIL;
    }

    httpd_resp_set_type(req, "text/csv; charset=utf-8");
    httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"mpu_log.csv\"");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    ssize_t read_bytes;
    do {
        read_bytes = read(fd, ctx->scratch, SCRATCH_BUFSIZE);
        if (read_bytes == -1) {
            ESP_LOGE(TAG, "Failed to read MPU log file");
            break;
        } else if (read_bytes > 0) {
            if (httpd_resp_send_chunk(req, ctx->scratch, read_bytes) != ESP_OK) {
                close(fd);
                httpd_resp_sendstr_chunk(req, NULL);
                return ESP_FAIL;
            }
        }
    } while (read_bytes > 0);

    close(fd);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

static esp_err_t stream_serial_logs(httpd_req_t *req, uint64_t since_seq, bool as_attachment)
{
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;
    size_t cap = 0, used = 0;
    uint64_t total_seq = 0, oldest_seq = 0;
    serial_log_get_stats(&cap, &used, &total_seq, &oldest_seq);

    bool truncated = (since_seq > total_seq) || (since_seq < oldest_seq && oldest_seq > 0);
    uint64_t cur_seq = (since_seq > total_seq || since_seq < oldest_seq) ? oldest_seq : since_seq;

    char hdr_cap[24], hdr_used[24], hdr_total[24], hdr_oldest[24];
    snprintf(hdr_cap, sizeof(hdr_cap), "%zu", cap);
    snprintf(hdr_used, sizeof(hdr_used), "%zu", used);
    snprintf(hdr_total, sizeof(hdr_total), "%" PRIu64, total_seq);
    snprintf(hdr_oldest, sizeof(hdr_oldest), "%" PRIu64, oldest_seq);

    httpd_resp_set_type(req, "text/plain; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    httpd_resp_set_hdr(req, "X-Log-Capacity", hdr_cap);
    httpd_resp_set_hdr(req, "X-Log-Used", hdr_used);
    httpd_resp_set_hdr(req, "X-Log-Total", hdr_total);
    httpd_resp_set_hdr(req, "X-Log-Oldest", hdr_oldest);
    httpd_resp_set_hdr(req, "X-Log-Truncated", truncated ? "1" : "0");
    if (as_attachment) {
        httpd_resp_set_hdr(req, "Content-Disposition", "attachment; filename=\"esp32_serial.log\"");
    }

    while (cur_seq < total_seq) {
        size_t max_chunk = (size_t)MIN((uint64_t)SCRATCH_BUFSIZE, total_seq - cur_seq);
        size_t copied = 0;
        uint64_t next_seq = cur_seq;
        uint64_t latest_total = total_seq;
        bool chunk_trunc = false;

        serial_log_read_chunk(cur_seq, ctx->scratch, max_chunk, &copied, &next_seq, &latest_total, &chunk_trunc);
        if (copied == 0) {
            break;
        }
        if (httpd_resp_send_chunk(req, ctx->scratch, copied) != ESP_OK) {
            httpd_resp_sendstr_chunk(req, NULL);
            return ESP_FAIL;
        }
        cur_seq = next_seq;
    }

    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

/* GET /api/logs?since=<seq> */
static esp_err_t api_logs_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    uint64_t since_seq = 0;
    char qbuf[64];
    if (httpd_req_get_url_query_str(req, qbuf, sizeof(qbuf)) == ESP_OK) {
        char val[32];
        if (httpd_query_key_value(qbuf, "since", val, sizeof(val)) == ESP_OK) {
            since_seq = strtoull(val, NULL, 10);
        }
    }

    return stream_serial_logs(req, since_seq, false);
}

/* GET /api/logs/download */
static esp_err_t api_logs_download_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    return stream_serial_logs(req, 0, true);
}

/* POST /api/logs/clear */
static esp_err_t api_logs_clear_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    serial_log_clear();
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    return send_json_response(req, root);
}

/* GET /api/battery */
static esp_err_t api_battery_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    battery_status_t bat = {0};
    battery_monitor_get_status(&bat);
    cJSON *root = cJSON_CreateObject();
    populate_battery_json(root, &bat);
    return send_json_response(req, root);
}

/* GET /api/led */
static esp_err_t api_led_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    status_led_info_t led = {0};
    status_led_get_info(&led);
    cJSON *root = cJSON_CreateObject();
    populate_led_json(root, &led);
    return send_json_response(req, root);
}

/* POST /api/led */
static esp_err_t api_led_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;
    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    status_led_info_t cur = {0};
    status_led_get_info(&cur);

    bool enabled = cur.enabled;
    uint8_t brightness = cur.brightness;
    bool manual = cur.manual_override;
    uint8_t r = cur.r, g = cur.g, b = cur.b;

    cJSON *v;
    if ((v = cJSON_GetObjectItem(body, "enabled")) && cJSON_IsBool(v)) {
        enabled = cJSON_IsTrue(v);
    }
    if ((v = cJSON_GetObjectItem(body, "brightness")) && cJSON_IsNumber(v)) {
        int br = v->valueint;
        if (br < 0) br = 0;
        if (br > 100) br = 100;
        brightness = (uint8_t)br;
    }
    if ((v = cJSON_GetObjectItem(body, "manual_override")) && cJSON_IsBool(v)) {
        manual = cJSON_IsTrue(v);
    }
    if ((v = cJSON_GetObjectItem(body, "color_hex")) && cJSON_IsString(v) && v->valuestring[0] == '#' && strlen(v->valuestring) == 7) {
        unsigned int rv = 0, gv = 0, bv = 0;
        if (sscanf(v->valuestring + 1, "%02x%02x%02x", &rv, &gv, &bv) == 3) {
            r = (uint8_t)rv;
            g = (uint8_t)gv;
            b = (uint8_t)bv;
        }
    }
    cJSON *flash_j = cJSON_GetObjectItem(body, "flash");
    bool do_flash = (cJSON_IsBool(flash_j) && cJSON_IsTrue(flash_j));
    cJSON_Delete(body);

    status_led_configure(enabled, brightness, manual, r, g, b);
    if (do_flash) {
        status_led_flash(0, 255, 255, 450);
    }

    status_led_get_info(&cur);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", true);
    populate_led_json(root, &cur);
    return send_json_response(req, root);
}

/* GET /api/sms */
static esp_err_t api_sms_get_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    modem_sms_t *list = psram_calloc(MODEM_MAX_SMS_LIST, sizeof(modem_sms_t));
    if (!list) {
        httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "OOM");
        return ESP_FAIL;
    }

    size_t count = 0;
    modem_sms_storage_t storage = {0};
    esp_err_t err = modem_manager_sms_list(list, MODEM_MAX_SMS_LIST, &count, &storage);

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);

    cJSON *st_obj = cJSON_AddObjectToObject(root, "storage");
    cJSON_AddStringToObject(st_obj, "mem", storage.mem);
    cJSON_AddNumberToObject(st_obj, "used", storage.used);
    cJSON_AddNumberToObject(st_obj, "total", storage.total);

    cJSON *arr = cJSON_AddArrayToObject(root, "messages");
    for (size_t i = 0; i < count; i++) {
        cJSON *m = cJSON_CreateObject();
        cJSON_AddNumberToObject(m, "index", list[i].index);
        cJSON_AddStringToObject(m, "status", list[i].status);
        cJSON_AddStringToObject(m, "sender", list[i].sender);
        cJSON_AddStringToObject(m, "timestamp", list[i].timestamp);
        cJSON_AddStringToObject(m, "body", list[i].body);
        cJSON_AddItemToArray(arr, m);
    }
    free(list);
    return send_json_response(req, root);
}

/* POST /api/sms/send */
static esp_err_t api_sms_send_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *to_j = cJSON_GetObjectItem(body, "to");
    cJSON *text_j = cJSON_GetObjectItem(body, "text");
    if (!cJSON_IsString(to_j) || !to_j->valuestring[0] || !cJSON_IsString(text_j)) {
        cJSON_Delete(body);
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Missing 'to' or 'text'");
        return ESP_FAIL;
    }

    char recipient[40];
    char message[256];
    strlcpy(recipient, to_j->valuestring, sizeof(recipient));
    strlcpy(message, text_j->valuestring, sizeof(message));
    cJSON_Delete(body);

    int mr = -1;
    char err_buf[128] = {0};
    esp_err_t err = modem_manager_sms_send(recipient, message, &mr, err_buf, sizeof(err_buf));

    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    cJSON_AddNumberToObject(root, "mr", mr);
    if (err != ESP_OK) {
        cJSON_AddStringToObject(root, "error", err_buf[0] ? err_buf : esp_err_to_name(err));
    }
    return send_json_response(req, root);
}

/* POST /api/sms/delete */
static esp_err_t api_sms_delete_post_handler(httpd_req_t *req)
{
    if (check_basic_auth(req) != ESP_OK) return ESP_OK;

    cJSON *body = read_json_body(req);
    if (!body) {
        httpd_resp_send_err(req, HTTPD_400_BAD_REQUEST, "Invalid JSON");
        return ESP_FAIL;
    }

    cJSON *all_j = cJSON_GetObjectItem(body, "all");
    cJSON *idx_j = cJSON_GetObjectItem(body, "index");
    bool delete_all = (cJSON_IsBool(all_j) && cJSON_IsTrue(all_j));
    int index = cJSON_IsNumber(idx_j) ? idx_j->valueint : -1;
    cJSON_Delete(body);

    esp_err_t err = modem_manager_sms_delete(index, delete_all);
    cJSON *root = cJSON_CreateObject();
    cJSON_AddBoolToObject(root, "ok", err == ESP_OK);
    return send_json_response(req, root);
}

/* --------------------------------------------------------------------------
 * Static File Handler (SPIFFS)
 * -------------------------------------------------------------------------- */
static esp_err_t set_content_type_from_file(httpd_req_t *req, const char *filepath)
{
    const char *type = "application/octet-stream";
    if (CHECK_FILE_EXTENSION(filepath, ".html"))      type = "text/html; charset=utf-8";
    else if (CHECK_FILE_EXTENSION(filepath, ".js"))   type = "application/javascript; charset=utf-8";
    else if (CHECK_FILE_EXTENSION(filepath, ".css"))  type = "text/css; charset=utf-8";
    else if (CHECK_FILE_EXTENSION(filepath, ".png"))  type = "image/png";
    else if (CHECK_FILE_EXTENSION(filepath, ".ico"))  type = "image/x-icon";
    else if (CHECK_FILE_EXTENSION(filepath, ".svg"))  type = "image/svg+xml";
    else if (CHECK_FILE_EXTENSION(filepath, ".json")) type = "application/json";
    return httpd_resp_set_type(req, type);
}

static esp_err_t static_file_get_handler(httpd_req_t *req)
{
    web_server_ctx_t *ctx = (web_server_ctx_t *)req->user_ctx;
    char filepath[FILE_PATH_MAX];

    /* Strip query string if present */
    char clean_uri[128];
    strlcpy(clean_uri, req->uri, sizeof(clean_uri));
    char *q = strchr(clean_uri, '?');
    if (q) *q = '\0';

    if (strcmp(clean_uri, "/") == 0) {
        snprintf(filepath, sizeof(filepath), "%s/index.html", ctx->base_path);
    } else {
        snprintf(filepath, sizeof(filepath), "%s%s", ctx->base_path, clean_uri);
    }

    int fd = open(filepath, O_RDONLY, 0);
    if (fd == -1) {
        /* SPA fallback to index.html for unknown non-asset paths */
        if (strchr(clean_uri, '.') == NULL) {
            snprintf(filepath, sizeof(filepath), "%s/index.html", ctx->base_path);
            fd = open(filepath, O_RDONLY, 0);
        }
        if (fd == -1) {
            httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "File not found");
            return ESP_FAIL;
        }
    }

    set_content_type_from_file(req, filepath);
    ssize_t read_bytes;
    do {
        read_bytes = read(fd, ctx->scratch, SCRATCH_BUFSIZE);
        if (read_bytes == -1) {
            ESP_LOGE(TAG, "Failed to read file: %s", filepath);
            break;
        } else if (read_bytes > 0) {
            if (httpd_resp_send_chunk(req, ctx->scratch, read_bytes) != ESP_OK) {
                close(fd);
                httpd_resp_sendstr_chunk(req, NULL);
                return ESP_FAIL;
            }
        }
    } while (read_bytes > 0);

    close(fd);
    httpd_resp_send_chunk(req, NULL, 0);
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Server Startup & NVS Wi-Fi Config Loader
 * -------------------------------------------------------------------------- */
esp_err_t modem_http_get_nvs_wifi_config(modem_wifi_config_t *wifi_config)
{
    if (!wifi_config) return ESP_ERR_INVALID_ARG;

    char str[64] = {0};
    size_t sz = sizeof(str);
    if (nvs_get_str_key("ssid", str, &sz) == ESP_OK && str[0]) {
        strlcpy(wifi_config->ap_ssid, str, sizeof(wifi_config->ap_ssid));
    }

    sz = sizeof(str);
    if (nvs_get_str_key("password", str, &sz) == ESP_OK) {
        strlcpy(wifi_config->ap_password, str, sizeof(wifi_config->ap_password));
    }

    sz = sizeof(str);
    if (nvs_get_str_key("auth_mode", str, &sz) == ESP_OK) {
        wifi_config->authmode = str_to_authmode(str);
    }

    sz = sizeof(str);
    if (nvs_get_str_key("channel", str, &sz) == ESP_OK) {
        int ch = atoi(str);
        if (ch >= 1 && ch <= 13) wifi_config->channel = ch;
    }

    sz = sizeof(str);
    if (nvs_get_str_key("hide_ssid", str, &sz) == ESP_OK) {
        wifi_config->ssid_hidden = (strcmp(str, "true") == 0) ? 1 : 0;
    }

    sz = sizeof(str);
    if (nvs_get_str_key("bandwidth", str, &sz) == ESP_OK) {
        wifi_config->bandwidth = (strcmp(str, "40") == 0) ? WIFI_BW_HT40 : WIFI_BW_HT20;
    }

    sz = sizeof(str);
    if (nvs_get_str_key("max_connection", str, &sz) == ESP_OK) {
        int mc = atoi(str);
        if (mc >= 1 && mc <= 10) wifi_config->max_connection = mc;
    }

    return ESP_OK;
}

static esp_err_t init_fs(void)
{
    esp_vfs_littlefs_conf_t conf = {
        .base_path = CONFIG_EXAMPLE_WEB_MOUNT_POINT,
        .partition_label = "storage",
        .format_if_mount_failed = true,
        .dont_mount = false,
    };
    esp_err_t ret = esp_vfs_littlefs_register(&conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to mount LittleFS (%s)", esp_err_to_name(ret));
        return ret;
    }
    size_t total = 0, used = 0;
    if (esp_littlefs_info("storage", &total, &used) == ESP_OK) {
        ESP_LOGI(TAG, "LittleFS mounted: total=%zu bytes, used=%zu bytes", total, used);
    }
    return ESP_OK;
}

static httpd_handle_t start_webserver(const char *base_path)
{
    s_web_ctx = psram_calloc(1, sizeof(web_server_ctx_t));
    if (!s_web_ctx) {
        return NULL;
    }
    strlcpy(s_web_ctx->base_path, base_path, sizeof(s_web_ctx->base_path));
    strlcpy(s_web_ctx->auth_user, CONFIG_EXAMPLE_WEB_USERNAME, sizeof(s_web_ctx->auth_user));
    strlcpy(s_web_ctx->auth_pass, CONFIG_EXAMPLE_WEB_PASSWORD, sizeof(s_web_ctx->auth_pass));

    /* Load persisted admin credentials if customized */
    size_t sz = sizeof(s_web_ctx->auth_user);
    nvs_get_str_key("web_user", s_web_ctx->auth_user, &sz);
    sz = sizeof(s_web_ctx->auth_pass);
    nvs_get_str_key("web_pass", s_web_ctx->auth_pass, &sz);

    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.max_uri_handlers = 48;
    config.max_open_sockets = 5;    /* Fits comfortably inside CONFIG_LWIP_MAX_SOCKETS=10 */
    config.stack_size = 8192;
    config.lru_purge_enable = true;
    config.recv_wait_timeout = 3;
    config.send_wait_timeout = 3;
    config.keep_alive_enable = true;
    config.keep_alive_idle = 5;
    config.keep_alive_interval = 2;
    config.keep_alive_count = 2;
    config.uri_match_fn = httpd_uri_match_wildcard;

    httpd_handle_t server = NULL;
    ESP_LOGI(TAG, "Starting Web Admin Server on port %d", config.server_port);
    if (httpd_start(&server, &config) != ESP_OK) {
        ESP_LOGE(TAG, "Failed to start HTTP server");
        free(s_web_ctx);
        s_web_ctx = NULL;
        return NULL;
    }

    const httpd_uri_t uris[] = {
        { .uri = "/api/login",              .method = HTTP_POST, .handler = api_login_post_handler,            .user_ctx = s_web_ctx },
        { .uri = "/api/system",             .method = HTTP_GET,  .handler = api_system_get_handler,            .user_ctx = s_web_ctx },
        { .uri = "/api/system/hardware",    .method = HTTP_GET,  .handler = api_system_hardware_get_handler,   .user_ctx = s_web_ctx },
        { .uri = "/api/system/reboot",      .method = HTTP_POST, .handler = api_system_reboot_post_handler,    .user_ctx = s_web_ctx },
        { .uri = "/api/system/client_kick", .method = HTTP_POST, .handler = api_client_kick_post_handler,      .user_ctx = s_web_ctx },
        { .uri = "/api/network",            .method = HTTP_GET,  .handler = api_network_get_handler,           .user_ctx = s_web_ctx },
        { .uri = "/api/network/ping",       .method = HTTP_POST, .handler = api_network_ping_post_handler,     .user_ctx = s_web_ctx },
        { .uri = "/api/network/reconnect",  .method = HTTP_POST, .handler = api_network_reconnect_post_handler,.user_ctx = s_web_ctx },
        { .uri = "/api/modem/info",         .method = HTTP_GET,  .handler = api_modem_info_get_handler,        .user_ctx = s_web_ctx },
        { .uri = "/api/modem/usb",          .method = HTTP_GET,  .handler = api_modem_usb_get_handler,         .user_ctx = s_web_ctx },
        { .uri = "/api/modem/at",           .method = HTTP_POST, .handler = api_modem_at_post_handler,         .user_ctx = s_web_ctx },
        { .uri = "/api/modem/reset",        .method = HTTP_POST, .handler = api_modem_reset_post_handler,      .user_ctx = s_web_ctx },
        { .uri = "/api/modem/clear_apn",    .method = HTTP_POST, .handler = api_modem_clear_apn_post_handler,  .user_ctx = s_web_ctx },
        { .uri = "/api/modem/flight_mode",  .method = HTTP_POST, .handler = api_modem_flight_mode_post_handler,.user_ctx = s_web_ctx },
        { .uri = "/api/location",           .method = HTTP_GET,  .handler = api_location_get_handler,          .user_ctx = s_web_ctx },
        { .uri = "/api/location/clear",     .method = HTTP_POST, .handler = api_location_clear_post_handler,   .user_ctx = s_web_ctx },
        { .uri = "/api/settings",           .method = HTTP_GET,  .handler = api_settings_get_handler,          .user_ctx = s_web_ctx },
        { .uri = "/api/settings",           .method = HTTP_POST, .handler = api_settings_post_handler,         .user_ctx = s_web_ctx },
        { .uri = "/api/battery",            .method = HTTP_GET,  .handler = api_battery_get_handler,           .user_ctx = s_web_ctx },
        { .uri = "/api/imu",                .method = HTTP_GET,  .handler = api_imu_get_handler,               .user_ctx = s_web_ctx },
        { .uri = "/api/imu/config",         .method = HTTP_GET,  .handler = api_imu_config_get_handler,        .user_ctx = s_web_ctx },
        { .uri = "/api/imu/config",         .method = HTTP_POST, .handler = api_imu_config_post_handler,       .user_ctx = s_web_ctx },
        { .uri = "/api/imu/calibrate",      .method = HTTP_POST, .handler = api_imu_calibrate_post_handler,    .user_ctx = s_web_ctx },
        { .uri = "/api/imu/log",            .method = HTTP_GET,  .handler = api_imu_log_get_handler,           .user_ctx = s_web_ctx },
        { .uri = "/api/imu/log",            .method = HTTP_POST, .handler = api_imu_log_post_handler,          .user_ctx = s_web_ctx },
        { .uri = "/api/imu/log/download",   .method = HTTP_GET,  .handler = api_imu_log_download_get_handler,  .user_ctx = s_web_ctx },
        { .uri = "/api/logs",               .method = HTTP_GET,  .handler = api_logs_get_handler,              .user_ctx = s_web_ctx },
        { .uri = "/api/logs/download",      .method = HTTP_GET,  .handler = api_logs_download_get_handler,     .user_ctx = s_web_ctx },
        { .uri = "/api/logs/clear",         .method = HTTP_POST, .handler = api_logs_clear_post_handler,       .user_ctx = s_web_ctx },
        { .uri = "/api/clients",            .method = HTTP_GET,  .handler = api_clients_get_handler,           .user_ctx = s_web_ctx },
        { .uri = "/api/led",                .method = HTTP_GET,  .handler = api_led_get_handler,               .user_ctx = s_web_ctx },
        { .uri = "/api/led",                .method = HTTP_POST, .handler = api_led_post_handler,              .user_ctx = s_web_ctx },
        { .uri = "/api/sms",                .method = HTTP_GET,  .handler = api_sms_get_handler,               .user_ctx = s_web_ctx },
        { .uri = "/api/sms/send",           .method = HTTP_POST, .handler = api_sms_send_post_handler,         .user_ctx = s_web_ctx },
        { .uri = "/api/sms/delete",         .method = HTTP_POST, .handler = api_sms_delete_post_handler,       .user_ctx = s_web_ctx },
        { .uri = "/api/trip",               .method = HTTP_GET,  .handler = api_trip_get_handler,              .user_ctx = s_web_ctx },
        { .uri = "/api/trip/config",        .method = HTTP_POST, .handler = api_trip_config_post_handler,      .user_ctx = s_web_ctx },
        { .uri = "/api/trip/action",        .method = HTTP_POST, .handler = api_trip_action_post_handler,      .user_ctx = s_web_ctx },
        { .uri = "/api/sleep_test",         .method = HTTP_GET,  .handler = api_sleep_test_get_handler,        .user_ctx = s_web_ctx },
        { .uri = "/api/sleep_test",         .method = HTTP_POST, .handler = api_sleep_test_post_handler,       .user_ctx = s_web_ctx },
        { .uri = "/api/mode",               .method = HTTP_POST, .handler = api_mode_post_handler,             .user_ctx = s_web_ctx },
        { .uri = "/*",                      .method = HTTP_GET,  .handler = static_file_get_handler,           .user_ctx = s_web_ctx },
    };

    for (size_t i = 0; i < sizeof(uris) / sizeof(uris[0]); i++) {
        httpd_register_uri_handler(server, &uris[i]);
    }

    return server;
}

esp_err_t modem_http_deinit(httpd_handle_t server)
{
    if (!s_if_init) return ESP_FAIL;
    s_modem_wifi_config = NULL;
    if (server) {
        httpd_stop(server);
    } else if (s_server) {
        httpd_stop(s_server);
    }
    s_server = NULL;
    free(s_web_ctx);
    s_web_ctx = NULL;
    s_if_init = false;
    return ESP_OK;
}

esp_err_t modem_http_init(modem_wifi_config_t *wifi_config)
{
    if (s_if_init) {
        ESP_LOGW(TAG, "HTTP server already initialized");
        return ESP_OK;
    }

    s_modem_wifi_config = wifi_config;
    SLIST_INIT(&s_sta_list_head);
    s_sta_node_mutex = xSemaphoreCreateMutex();
    if (!s_sta_node_mutex) {
        return ESP_ERR_NO_MEM;
    }

    ESP_ERROR_CHECK(init_fs());
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_ASSIGNED_IP_TO_CLIENT, &wifi_sta_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_sta_event_handler, NULL));

    s_server = start_webserver(CONFIG_EXAMPLE_WEB_MOUNT_POINT);
    if (!s_server) {
        return ESP_FAIL;
    }

    s_if_init = true;
    return ESP_OK;
}
