/*
 * Trip & Telemetry Logger Implementation
 *
 * - On-device vehicle trip detection (MPU-6050 linear G + GNSS speed)
 * - Incremental MPU-6050 + GNSS + Battery aggregation
 * - Persistent JSONL queue on LittleFS (/spiffs/trip_queue.jsonl)
 * - Periodic & on-demand batched HTTP/HTTPS push via esp_http_client
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <math.h>
#include <sys/stat.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"

#include "cJSON.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_crt_bundle.h"
#include "esp_heap_caps.h"
#include "esp_http_client.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "esp_sleep.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"

#include "battery_monitor.h"
#include "modem_manager.h"
#include "mpu6050_sensor.h"
#include "status_led.h"
#include "trip_logger.h"

static const char *TAG = "trip_logger";

#define NVS_NAMESPACE_TRIP      "trip_cfg"
#define QUEUE_FILE_PATH         "/spiffs/trip_queue.jsonl"
#define QUEUE_TMP_PATH          "/spiffs/trip_queue.tmp"
#define QUEUE_MAX_BYTES         (2 * 1024 * 1024)   /* 2 MB cap inside 7 MB LittleFS */
#define PUSH_BATCH_MAX_RECORDS  8
#define PUSH_PAYLOAD_BUF_SIZE   20480
#define MOTION_START_TICKS      10                  /* 10 * 200ms = 2.0s sustained motion to start trip */
#define MOTION_KEEP_TICKS       3                   /* 3 * 200ms = 0.6s sustained MPU motion to reset stillness timer */
#define GYRO_MOVING_SEC         3                   /* No GPS lock: >= 3 consecutive active 1 s gyro windows = vehicle moving */
#define GYRO_TRIP_START_SEC     5                   /* No GPS lock: >= 5 s sustained gyro activity starts a trip */
#define GPS_FIX_MAX_AGE_MIN_S   15                  /* GPS fix older than max(15 s, 3 x poll interval) = no lock */
#define TRIP_TIMEOUT_DEFAULT_S  900                 /* 15 min stillness (GPS, or gyro/accel when no GPS lock) */
#define TRIP_TIMEOUT_LEGACY_S   1200                /* Previous 20 min default — migrated once to 15 min */
#define TRIP_CFG_VERSION        2
#define CAR_TRACKER_WIFI_IDLE_S 30                  /* Car Tracker: 30 seconds with no Wi-Fi clients -> Wi-Fi OFF */
#define SLEEP_TEST_IDLE_TIMEOUT_S 40                /* Sleep Test: 40s with no motion & no Wi-Fi clients -> back to sleep */

#define EV_PUSH_NOW_BIT         BIT0

/* Sleep & Wake-Up Test state preserved in RTC Slow RAM across deep sleep */
RTC_DATA_ATTR static volatile uint32_t s_rtc_sleep_test_phase = SLEEP_TEST_IDLE;
RTC_DATA_ATTR static uint32_t s_rtc_sleep_test_wakes = 0;
RTC_DATA_ATTR static bool s_rtc_sleep_test_gps_fixed = false;
RTC_DATA_ATTR static bool s_rtc_sleep_test_wifi_off = false;
RTC_DATA_ATTR static bool s_rtc_light_sleep_mpu_wake = false;

static SemaphoreHandle_t s_state_mutex = NULL;
static SemaphoreHandle_t s_queue_mutex = NULL;
static EventGroupHandle_t s_push_evg = NULL;

static trip_logger_config_t s_cfg;
static trip_logger_status_t s_status;
static volatile uint32_t s_sleep_test_wifi_idle_sec = 0;
static volatile int s_sleep_test_ap_clients = 0;
static bool s_sleep_test_woken_by_mpu = false;
static volatile bool s_entering_sleep = false;

/* In-memory queue accounting (protected by s_queue_mutex) */
static uint32_t s_queue_records = 0;
static uint32_t s_queue_bytes = 0;
static uint32_t s_queue_generation = 0;

/* Active trip runtime tracking */
static uint32_t s_trip_counter = 0;
static uint32_t s_trip_seq = 0;
static int64_t s_trip_start_us = 0;
static int64_t s_last_motion_us = 0;
static int64_t s_last_log_us = 0;
static double s_last_dist_lat = 0.0;
static double s_last_dist_lon = 0.0;
static bool s_has_dist_fix = false;
static double s_anchor_lat = 0.0;
static double s_anchor_lon = 0.0;
static bool s_has_anchor = false;
static int s_motion_start_streak = 0;
static int s_imu_keep_streak = 0;
static int s_gps_speed_streak = 0;

/* Interval MPU aggregation accumulators */
typedef struct {
    uint32_t samples;
    float sum_g;
    float peak_g;
    float max_lin_ax;
    float max_lin_ay;
    float max_lin_az;
    float last_raw_ax;
    float last_raw_ay;
    float last_raw_az;
    float last_pitch;
    float last_roll;
    float last_temp;
} mpu_agg_t;

static mpu_agg_t s_agg;

static void *psram_alloc(size_t size)
{
    void *p = heap_caps_calloc(1, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!p) {
        p = calloc(1, size);
    }
    return p;
}

const char *trip_logger_state_str(trip_state_t state)
{
    return (state == TRIP_STATE_ACTIVE) ? "active" : "idle";
}

/* --------------------------------------------------------------------------
 * Geometry & Time Helpers
 * -------------------------------------------------------------------------- */
static double haversine_km(double lat1, double lon1, double lat2, double lon2)
{
    const double R = 6371.0;
    const double d2r = 0.017453292519943295;
    double dlat = (lat2 - lat1) * d2r;
    double dlon = (lon2 - lon1) * d2r;
    double a = sin(dlat * 0.5) * sin(dlat * 0.5) +
               cos(lat1 * d2r) * cos(lat2 * d2r) *
               sin(dlon * 0.5) * sin(dlon * 0.5);
    double c = 2.0 * atan2(sqrt(a), sqrt(1.0 - a));
    return R * c;
}

/* Convert SIM7670G ddmmyy + hhmmss.s to ISO-8601 UTC (YYYY-MM-DDTHH:MM:SSZ) */
static void format_gps_iso_utc(const modem_location_t *loc, char *out, size_t out_len)
{
    if (!out || out_len == 0) return;
    out[0] = '\0';
    if (!loc || !loc->valid || strlen(loc->date) < 6 || strlen(loc->utc_time) < 6) {
        return;
    }
    char dd[3] = { loc->date[0], loc->date[1], '\0' };
    char mm[3] = { loc->date[2], loc->date[3], '\0' };
    char yy[3] = { loc->date[4], loc->date[5], '\0' };
    char hh[3] = { loc->utc_time[0], loc->utc_time[1], '\0' };
    char mi[3] = { loc->utc_time[2], loc->utc_time[3], '\0' };
    char ss[3] = { loc->utc_time[4], loc->utc_time[5], '\0' };
    snprintf(out, out_len, "20%s-%s-%sT%s:%s:%sZ", yy, mm, dd, hh, mi, ss);
}

static void agg_reset(void)
{
    memset(&s_agg, 0, sizeof(s_agg));
}

static void agg_add_sample(const mpu6050_status_t *imu)
{
    if (!imu || !imu->present) return;
    s_agg.samples++;
    s_agg.sum_g += imu->linear_g;
    if (imu->linear_g > s_agg.peak_g) s_agg.peak_g = imu->linear_g;
    if (fabsf(imu->lin_ax_ms2) > fabsf(s_agg.max_lin_ax)) s_agg.max_lin_ax = imu->lin_ax_ms2;
    if (fabsf(imu->lin_ay_ms2) > fabsf(s_agg.max_lin_ay)) s_agg.max_lin_ay = imu->lin_ay_ms2;
    if (fabsf(imu->lin_az_ms2) > fabsf(s_agg.max_lin_az)) s_agg.max_lin_az = imu->lin_az_ms2;
    s_agg.last_raw_ax = imu->ax_ms2;
    s_agg.last_raw_ay = imu->ay_ms2;
    s_agg.last_raw_az = imu->az_ms2;
    s_agg.last_pitch = imu->pitch_deg;
    s_agg.last_roll = imu->roll_deg;
    s_agg.last_temp = imu->temp_c;
}

/* --------------------------------------------------------------------------
 * NVS Persistence
 * -------------------------------------------------------------------------- */
static esp_err_t save_config_to_nvs(const trip_logger_config_t *cfg);

static void load_config_from_nvs(void)
{
    memset(&s_cfg, 0, sizeof(s_cfg));
    s_cfg.device_mode = DEVICE_MODE_WIFI_AP; /* Default: always-on WiFi Access Point */
    s_cfg.enabled = false;
    s_cfg.endpoint_url[0] = '\0';
    s_cfg.api_key[0] = '\0';

    uint8_t mac[6] = {0};
    esp_read_mac(mac, ESP_MAC_WIFI_SOFTAP);
    snprintf(s_cfg.device_id, sizeof(s_cfg.device_id), "esp32-%02x%02x%02x", mac[3], mac[4], mac[5]);

    s_cfg.log_interval_sec = 10;
    s_cfg.trip_timeout_sec = TRIP_TIMEOUT_DEFAULT_S;  /* 15 minutes default */
    s_cfg.gps_drift_radius_m = 35;  /* Ignore <=35 m GPS wander when stationary */
    s_cfg.motion_g_threshold = 0.15f;
    s_cfg.tls_skip_verify = false;
    s_cfg.sleep_light_pulse = true; /* Default: Light Sleep + 7s 33% orange LED pulse */

    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE_TRIP, NVS_READONLY, &h) != ESP_OK) {
        return;
    }

    uint8_t u8 = 0;
    uint32_t u32 = 0;
    size_t sz = 0;

    if (nvs_get_u8(h, "dev_mode", &u8) == ESP_OK) {
        s_cfg.device_mode = (u8 == DEVICE_MODE_CAR_TRACKER) ? DEVICE_MODE_CAR_TRACKER : DEVICE_MODE_WIFI_AP;
    }
    if (nvs_get_u8(h, "enabled", &u8) == ESP_OK) s_cfg.enabled = (u8 != 0);
    if (nvs_get_u8(h, "tls_skip", &u8) == ESP_OK) s_cfg.tls_skip_verify = (u8 != 0);
    if (nvs_get_u8(h, "slp_lp", &u8) == ESP_OK) s_cfg.sleep_light_pulse = (u8 != 0);

    sz = sizeof(s_cfg.endpoint_url);
    nvs_get_str(h, "endpoint", s_cfg.endpoint_url, &sz);

    sz = sizeof(s_cfg.api_key);
    nvs_get_str(h, "api_key", s_cfg.api_key, &sz);

    sz = sizeof(s_cfg.device_id);
    char dev_tmp[32] = {0};
    if (nvs_get_str(h, "dev_id", dev_tmp, &sz) == ESP_OK && dev_tmp[0]) {
        strlcpy(s_cfg.device_id, dev_tmp, sizeof(s_cfg.device_id));
    }

    if (nvs_get_u32(h, "log_int", &u32) == ESP_OK && u32 >= 2 && u32 <= 300) s_cfg.log_interval_sec = u32;
    if (nvs_get_u32(h, "trip_to", &u32) == ESP_OK && u32 >= 30 && u32 <= 7200) s_cfg.trip_timeout_sec = u32;
    if (nvs_get_u32(h, "gps_rad", &u32) == ESP_OK && u32 >= 10 && u32 <= 200) s_cfg.gps_drift_radius_m = u32;
    if (nvs_get_u32(h, "mot_mg", &u32) == ESP_OK && u32 >= 50 && u32 <= 2000) {
        s_cfg.motion_g_threshold = (float)u32 / 1000.0f;
    }
    if (nvs_get_u32(h, "trip_cnt", &u32) == ESP_OK) {
        s_trip_counter = u32;
    }

    /* One-time migration: configs saved with the old 20 min default move to the new 15 min default.
     * Custom (non-1200 s) user values are preserved. */
    uint8_t cfg_ver = 0;
    nvs_get_u8(h, "cfg_ver", &cfg_ver);
    bool need_migrate_save = false;
    if (cfg_ver < TRIP_CFG_VERSION) {
        if (s_cfg.trip_timeout_sec == TRIP_TIMEOUT_LEGACY_S) {
            ESP_LOGI(TAG, "Migrating stillness timeout %us -> %us (new default)",
                     (unsigned)TRIP_TIMEOUT_LEGACY_S, (unsigned)TRIP_TIMEOUT_DEFAULT_S);
            s_cfg.trip_timeout_sec = TRIP_TIMEOUT_DEFAULT_S;
        }
        need_migrate_save = true;
    }

    nvs_close(h);

    if (need_migrate_save) {
        save_config_to_nvs(&s_cfg);
    }
}

static esp_err_t save_config_to_nvs(const trip_logger_config_t *cfg)
{
    nvs_handle_t h;
    esp_err_t err = nvs_open(NVS_NAMESPACE_TRIP, NVS_READWRITE, &h);
    if (err != ESP_OK) return err;

    nvs_set_u8(h, "dev_mode", (uint8_t)cfg->device_mode);
    nvs_set_u8(h, "enabled", cfg->enabled ? 1 : 0);
    nvs_set_u8(h, "tls_skip", cfg->tls_skip_verify ? 1 : 0);
    nvs_set_u8(h, "slp_lp", cfg->sleep_light_pulse ? 1 : 0);
    nvs_set_str(h, "endpoint", cfg->endpoint_url);
    nvs_set_str(h, "api_key", cfg->api_key);
    nvs_set_str(h, "dev_id", cfg->device_id);
    nvs_set_u32(h, "log_int", cfg->log_interval_sec);
    nvs_set_u32(h, "trip_to", cfg->trip_timeout_sec);
    nvs_set_u32(h, "gps_rad", cfg->gps_drift_radius_m);
    nvs_set_u32(h, "mot_mg", (uint32_t)(cfg->motion_g_threshold * 1000.0f + 0.5f));
    nvs_set_u8(h, "cfg_ver", TRIP_CFG_VERSION);
    err = nvs_commit(h);
    nvs_close(h);
    return err;
}

static void persist_trip_counter(uint32_t cnt)
{
    nvs_handle_t h;
    if (nvs_open(NVS_NAMESPACE_TRIP, NVS_READWRITE, &h) == ESP_OK) {
        nvs_set_u32(h, "trip_cnt", cnt);
        nvs_commit(h);
        nvs_close(h);
    }
}

/* --------------------------------------------------------------------------
 * LittleFS Persistent Queue (/spiffs/trip_queue.jsonl)
 * -------------------------------------------------------------------------- */
static void sync_queue_stats_to_status(uint32_t lines, uint32_t bytes)
{
    s_queue_records = lines;
    s_queue_bytes = bytes;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.queued_records = lines;
    s_status.queue_bytes = bytes;
    xSemaphoreGive(s_state_mutex);
}

/* Full scan used only once at boot (and recovery) to initialize in-memory counters */
static void refresh_queue_stats_locked(void)
{
    uint32_t lines = 0;
    uint32_t bytes = 0;
    struct stat st;
    if (stat(QUEUE_FILE_PATH, &st) == 0 && st.st_size > 0) {
        bytes = (uint32_t)st.st_size;
        FILE *f = fopen(QUEUE_FILE_PATH, "r");
        if (f) {
            uint8_t buf[512];
            size_t n;
            while ((n = fread(buf, 1, sizeof(buf), f)) > 0) {
                for (size_t i = 0; i < n; i++) {
                    if (buf[i] == '\n') lines++;
                }
            }
            fclose(f);
        }
    }
    sync_queue_stats_to_status(lines, bytes);
}

static esp_err_t queue_append_json_line(const char *json_line)
{
    if (!json_line || !json_line[0]) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);

    size_t len = strlen(json_line);
    if (s_queue_bytes + len + 1 >= QUEUE_MAX_BYTES) {
        ESP_LOGW(TAG, "LittleFS trip queue reached %u byte cap — skipping append",
                 (unsigned)QUEUE_MAX_BYTES);
        xSemaphoreGive(s_queue_mutex);
        return ESP_ERR_NO_MEM;
    }

    FILE *f = fopen(QUEUE_FILE_PATH, "a");
    if (!f) {
        ESP_LOGE(TAG, "Failed to open %s for append", QUEUE_FILE_PATH);
        xSemaphoreGive(s_queue_mutex);
        return ESP_FAIL;
    }
    bool write_ok = (fwrite(json_line, 1, len, f) == len) && (fputc('\n', f) != EOF);
    int close_res = fclose(f);
    if (!write_ok || close_res != 0) {
        ESP_LOGE(TAG, "Failed writing record to %s (write_ok=%d, close=%d)",
                 QUEUE_FILE_PATH, write_ok ? 1 : 0, close_res);
        refresh_queue_stats_locked();
        xSemaphoreGive(s_queue_mutex);
        return ESP_FAIL;
    }

    sync_queue_stats_to_status(s_queue_records + 1, s_queue_bytes + (uint32_t)(len + 1));
    xSemaphoreGive(s_queue_mutex);
    return ESP_OK;
}

/* Remove the first `lines_to_drop` newline-terminated records from QUEUE_FILE_PATH */
static esp_err_t queue_drop_first_lines(uint32_t lines_to_drop, uint32_t expected_gen)
{
    if (lines_to_drop == 0) return ESP_OK;

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);

    if (s_queue_generation != expected_gen) {
        ESP_LOGW(TAG, "Queue was cleared while upload was in flight — skipping drop of %u lines",
                 (unsigned)lines_to_drop);
        xSemaphoreGive(s_queue_mutex);
        return ESP_OK;
    }

    FILE *in = fopen(QUEUE_FILE_PATH, "r");
    if (!in) {
        sync_queue_stats_to_status(0, 0);
        xSemaphoreGive(s_queue_mutex);
        return ESP_OK;
    }

    FILE *out = fopen(QUEUE_TMP_PATH, "w");
    if (!out) {
        fclose(in);
        xSemaphoreGive(s_queue_mutex);
        return ESP_FAIL;
    }

    const size_t line_buf_sz = 2048;
    char *line = psram_alloc(line_buf_sz);
    if (!line) {
        fclose(in);
        fclose(out);
        unlink(QUEUE_TMP_PATH);
        xSemaphoreGive(s_queue_mutex);
        return ESP_ERR_NO_MEM;
    }

    uint32_t skipped = 0;
    uint32_t kept = 0;
    uint32_t kept_bytes = 0;
    bool io_err = false;
    while (fgets(line, (int)line_buf_sz, in) != NULL) {
        size_t chunk_len = strlen(line);
        bool ends_nl = (chunk_len > 0 && line[chunk_len - 1] == '\n');
        if (skipped < lines_to_drop) {
            if (ends_nl) {
                skipped++;
            }
            continue;
        }
        if (fwrite(line, 1, chunk_len, out) != chunk_len) {
            io_err = true;
            break;
        }
        kept_bytes += (uint32_t)chunk_len;
        if (ends_nl) {
            kept++;
        }
    }
    if (ferror(in)) {
        io_err = true;
    }
    free(line);
    fclose(in);
    if (fclose(out) != 0) {
        io_err = true;
    }

    if (io_err) {
        ESP_LOGE(TAG, "Error compacting %s — keeping original queue intact", QUEUE_FILE_PATH);
        unlink(QUEUE_TMP_PATH);
        xSemaphoreGive(s_queue_mutex);
        return ESP_FAIL;
    }

    if (kept > 0) {
        unlink(QUEUE_FILE_PATH);
        if (rename(QUEUE_TMP_PATH, QUEUE_FILE_PATH) != 0) {
            ESP_LOGE(TAG, "Failed to rename %s -> %s", QUEUE_TMP_PATH, QUEUE_FILE_PATH);
            xSemaphoreGive(s_queue_mutex);
            return ESP_FAIL;
        }
        sync_queue_stats_to_status(kept, kept_bytes);
    } else {
        unlink(QUEUE_FILE_PATH);
        unlink(QUEUE_TMP_PATH);
        sync_queue_stats_to_status(0, 0);
    }

    xSemaphoreGive(s_queue_mutex);
    return ESP_OK;
}

/* --------------------------------------------------------------------------
 * Record Serialization & Trip State Transitions
 * -------------------------------------------------------------------------- */
static void enqueue_record(const char *event_name, const char *end_reason,
                           const modem_location_t *loc, const mpu_agg_t *agg,
                           const battery_status_t *bat, const trip_summary_t *summary)
{
    cJSON *rec = cJSON_CreateObject();
    if (!rec) return;

    char iso_utc[32] = {0};
    format_gps_iso_utc(loc, iso_utc, sizeof(iso_utc));

    cJSON_AddStringToObject(rec, "trip_id", summary->trip_id);
    cJSON_AddStringToObject(rec, "event", event_name);
    cJSON_AddNumberToObject(rec, "seq", ++s_trip_seq);
    cJSON_AddNumberToObject(rec, "uptime_ms", (double)(esp_timer_get_time() / 1000LL));
    cJSON_AddStringToObject(rec, "recorded_at", iso_utc);

    /* GPS block */
    cJSON *gps = cJSON_AddObjectToObject(rec, "gps");
    cJSON_AddBoolToObject(gps, "valid", loc ? loc->valid : false);
    cJSON_AddNumberToObject(gps, "lat", loc ? loc->latitude : 0.0);
    cJSON_AddNumberToObject(gps, "lon", loc ? loc->longitude : 0.0);
    cJSON_AddNumberToObject(gps, "alt_m", loc ? loc->altitude_m : 0.0);
    cJSON_AddNumberToObject(gps, "speed_kmh", loc ? (loc->speed_knots * 1.852f) : 0.0);
    cJSON_AddNumberToObject(gps, "course_deg", loc ? loc->course_deg : 0.0);

    /* Aggregated MPU-6050 block */
    cJSON *mpu = cJSON_AddObjectToObject(rec, "mpu");
    float avg_g = (agg && agg->samples > 0) ? (agg->sum_g / (float)agg->samples) : 0.0f;
    cJSON_AddNumberToObject(mpu, "samples", agg ? agg->samples : 0);
    cJSON_AddNumberToObject(mpu, "peak_g", agg ? agg->peak_g : 0.0f);
    cJSON_AddNumberToObject(mpu, "avg_g", avg_g);
    cJSON_AddNumberToObject(mpu, "max_lin_ax", agg ? agg->max_lin_ax : 0.0f);
    cJSON_AddNumberToObject(mpu, "max_lin_ay", agg ? agg->max_lin_ay : 0.0f);
    cJSON_AddNumberToObject(mpu, "max_lin_az", agg ? agg->max_lin_az : 0.0f);
    cJSON_AddNumberToObject(mpu, "raw_ax", agg ? agg->last_raw_ax : 0.0f);
    cJSON_AddNumberToObject(mpu, "raw_ay", agg ? agg->last_raw_ay : 0.0f);
    cJSON_AddNumberToObject(mpu, "raw_az", agg ? agg->last_raw_az : 0.0f);
    cJSON_AddNumberToObject(mpu, "pitch_deg", agg ? agg->last_pitch : 0.0f);
    cJSON_AddNumberToObject(mpu, "roll_deg", agg ? agg->last_roll : 0.0f);
    cJSON_AddNumberToObject(mpu, "temp_c", agg ? agg->last_temp : 0.0f);

    /* Battery block */
    cJSON *bj = cJSON_AddObjectToObject(rec, "battery");
    cJSON_AddNumberToObject(bj, "voltage_v", bat ? bat->voltage_v : 0.0f);
    cJSON_AddNumberToObject(bj, "soc_pct", bat ? bat->percent : 0.0f);
    cJSON_AddStringToObject(bj, "state", bat ? battery_monitor_state_str(bat->state) : "unavailable");
    cJSON_AddBoolToObject(bj, "usb_power", bat ? bat->usb_power : false);

    /* Running / final trip summary */
    cJSON *ts = cJSON_AddObjectToObject(rec, "trip");
    cJSON_AddStringToObject(ts, "status", (strcmp(event_name, "trip_end") == 0) ? "completed" : "active");
    cJSON_AddNumberToObject(ts, "duration_sec", summary->duration_sec);
    cJSON_AddNumberToObject(ts, "distance_km", summary->distance_km);
    cJSON_AddNumberToObject(ts, "max_speed_kmh", summary->max_speed_kmh);
    cJSON_AddNumberToObject(ts, "peak_g", summary->peak_g);
    cJSON_AddNumberToObject(ts, "max_pitch_deg", summary->max_pitch_deg);
    cJSON_AddNumberToObject(ts, "max_roll_deg", summary->max_roll_deg);
    cJSON_AddNumberToObject(ts, "point_count", summary->point_count);
    if (summary->has_start_fix) {
        cJSON_AddNumberToObject(ts, "start_lat", summary->start_lat);
        cJSON_AddNumberToObject(ts, "start_lon", summary->start_lon);
    }
    if (summary->has_end_fix) {
        cJSON_AddNumberToObject(ts, "end_lat", summary->end_lat);
        cJSON_AddNumberToObject(ts, "end_lon", summary->end_lon);
    }
    if (end_reason && end_reason[0]) {
        cJSON_AddStringToObject(ts, "end_reason", end_reason);
    }

    char *line = cJSON_PrintUnformatted(rec);
    cJSON_Delete(rec);
    if (line) {
        queue_append_json_line(line);
        free(line);
    }
}

static void start_new_trip_internal(const char *trigger_reason)
{
    int64_t now_us = esp_timer_get_time();
    modem_location_t loc = {0};
    modem_manager_get_current_location(&loc, NULL);
    mpu6050_status_t imu = {0};
    mpu6050_get_status(&imu);
    battery_status_t bat = {0};
    battery_monitor_get_status(&bat);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_status.state == TRIP_STATE_ACTIVE) {
        xSemaphoreGive(s_state_mutex);
        return;
    }

    s_trip_counter++;
    persist_trip_counter(s_trip_counter);
    s_trip_seq = 0;
    s_trip_start_us = now_us;
    s_last_motion_us = now_us;
    s_last_log_us = now_us;
    s_has_dist_fix = false;

    memset(&s_status.active_trip, 0, sizeof(s_status.active_trip));
    snprintf(s_status.active_trip.trip_id, sizeof(s_status.active_trip.trip_id),
             "%s-%" PRIu32 "-%" PRIu32, s_cfg.device_id, s_trip_counter, (uint32_t)(now_us / 1000000LL));
    s_status.active_trip.state = TRIP_STATE_ACTIVE;
    s_status.active_trip.point_count = 1;
    format_gps_iso_utc(&loc, s_status.active_trip.started_utc, sizeof(s_status.active_trip.started_utc));
    if (loc.valid) {
        s_status.active_trip.has_start_fix = true;
        s_status.active_trip.start_lat = loc.latitude;
        s_status.active_trip.start_lon = loc.longitude;
        s_status.active_trip.has_end_fix = true;
        s_status.active_trip.end_lat = loc.latitude;
        s_status.active_trip.end_lon = loc.longitude;
        s_last_dist_lat = loc.latitude;
        s_last_dist_lon = loc.longitude;
        s_has_dist_fix = true;
    }
    s_status.state = TRIP_STATE_ACTIVE;
    trip_summary_t snap = s_status.active_trip;
    xSemaphoreGive(s_state_mutex);

    agg_reset();
    agg_add_sample(&imu);
    enqueue_record("trip_start", NULL, &loc, &s_agg, &bat, &snap);
    agg_reset();

    ESP_LOGI(TAG, "Trip STARTED: %s (trigger=%s)", snap.trip_id, trigger_reason);
}

static void end_active_trip_internal(const char *reason)
{
    int64_t now_us = esp_timer_get_time();
    modem_location_t loc = {0};
    modem_manager_get_current_location(&loc, NULL);
    mpu6050_status_t imu = {0};
    mpu6050_get_status(&imu);
    battery_status_t bat = {0};
    battery_monitor_get_status(&bat);

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    if (s_status.state != TRIP_STATE_ACTIVE) {
        xSemaphoreGive(s_state_mutex);
        return;
    }

    s_status.active_trip.duration_sec = (uint32_t)((now_us - s_trip_start_us) / 1000000LL);
    if (loc.valid) {
        s_status.active_trip.has_end_fix = true;
        s_status.active_trip.end_lat = loc.latitude;
        s_status.active_trip.end_lon = loc.longitude;
    }
    s_status.active_trip.state = TRIP_STATE_IDLE;
    s_status.state = TRIP_STATE_IDLE;
    s_status.total_trips_completed++;
    trip_summary_t snap = s_status.active_trip;
    xSemaphoreGive(s_state_mutex);

    agg_add_sample(&imu);
    enqueue_record("trip_end", reason ? reason : "idle_timeout", &loc, &s_agg, &bat, &snap);
    agg_reset();

    ESP_LOGI(TAG, "Trip COMPLETED: %s (reason=%s, dur=%us, dist=%.2fkm, pts=%u, peakG=%.2f)",
             snap.trip_id, reason ? reason : "idle_timeout",
             (unsigned)snap.duration_sec, snap.distance_km,
             (unsigned)snap.point_count, snap.peak_g);

    /* Immediately wake push task to upload completed trip */
    if (s_push_evg) {
        xEventGroupSetBits(s_push_evg, EV_PUSH_NOW_BIT);
    }
}

static void enter_lowest_power_deep_sleep(void);

/*
 * Car Tracker post-trip upload helper:
 *  - If 4G is in Flight Mode (AT+CFUN=4), wakes ONLY 4G (AT+CFUN=1, Wi-Fi remains OFF)
 *    and waits up to 45s for RNDIS IP connectivity.
 *  - Triggers EV_PUSH_NOW_BIT and waits for the LittleFS queue to drain (up to 30s stall / 90s max).
 *  - Monitors MPU-6050 during the wait; if sustained vehicle motion resumes, aborts sleep
 *    and returns false so a new trip can begin.
 */
static bool car_tracker_wake_4g_and_upload(const trip_logger_config_t *cfg, bool *in_out_flight_mode)
{
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    uint32_t queued = s_status.queued_records;
    xSemaphoreGive(s_state_mutex);

    if (queued == 0 || !cfg || cfg->endpoint_url[0] == '\0') {
        ESP_LOGI(TAG, "Car Tracker: no upload needed (queued=%u, endpoint=%s) — proceeding to parked sleep",
                 (unsigned)queued, (cfg && cfg->endpoint_url[0]) ? "set" : "none");
        return true;
    }

    modem_status_t mst = {0};
    modem_manager_get_status(&mst);

    bool need_wake_4g = mst.flight_mode || (in_out_flight_mode && *in_out_flight_mode);
    if (need_wake_4g) {
        ESP_LOGI(TAG, "Car Tracker: trip finalized (%u queued) — waking 4G radio (AT+CFUN=1, Wi-Fi stays OFF)...",
                 (unsigned)queued);
        esp_err_t err = modem_manager_set_flight_mode(false);
        if (err != ESP_OK) {
            ESP_LOGW(TAG, "Car Tracker: AT+CFUN=1 failed (%s) — records remain safely queued in LittleFS",
                     esp_err_to_name(err));
            return true;
        }
        if (in_out_flight_mode) {
            *in_out_flight_mode = false;
        }
    }

    /* Stage 1: Wait up to 45s for 4G cellular data readiness (UART1 LTE attach in Car Tracker mode) */
    int motion_ticks = 0;
    bool cellular_connected = false;
    for (int w = 0; w < 90; w++) {
        modem_manager_get_status(&mst);
        if (modem_manager_is_cellular_data_ready() || mst.ppp_state == MODEM_PPP_STATE_CONNECTED) {
            cellular_connected = true;
            break;
        }

        mpu6050_status_t imu = {0};
        mpu6050_get_status(&imu);
        if (imu.present && (imu.linear_g >= cfg->motion_g_threshold || imu.gyro_active_sec >= 2)) {
            if (++motion_ticks >= 3) {
                ESP_LOGI(TAG, "Car Tracker: sustained motion resumed during 4G wake — aborting parked sleep");
                return false;
            }
        } else {
            motion_ticks = 0;
        }

        vTaskDelay(pdMS_TO_TICKS(500));
    }

    if (!cellular_connected) {
        ESP_LOGW(TAG, "Car Tracker: 4G cellular did not attach within 45s — records remain queued in LittleFS");
        return true;
    }

    /* Stage 2: Wake push task immediately and wait for LittleFS queue to drain */
    ESP_LOGI(TAG, "Car Tracker: 4G attached — uploading %u queued records via UART1 before parked sleep...",
             (unsigned)queued);
    if (s_push_evg) {
        xEventGroupSetBits(s_push_evg, EV_PUSH_NOW_BIT);
    }

    uint32_t prev_rem = queued;
    uint32_t stall_ms = 0;
    uint32_t total_ms = 0;
    motion_ticks = 0;

    while (stall_ms < 30000 && total_ms < 90000) {
        vTaskDelay(pdMS_TO_TICKS(500));
        total_ms += 500;

        mpu6050_status_t imu = {0};
        mpu6050_get_status(&imu);
        if (imu.present && (imu.linear_g >= cfg->motion_g_threshold || imu.gyro_active_sec >= 2)) {
            if (++motion_ticks >= 3) {
                ESP_LOGI(TAG, "Car Tracker: sustained motion resumed during upload — aborting parked sleep");
                return false;
            }
        } else {
            motion_ticks = 0;
        }

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        uint32_t rem = s_status.queued_records;
        xSemaphoreGive(s_state_mutex);

        if (rem == 0) {
            ESP_LOGI(TAG, "Car Tracker: upload complete (queue empty) — entering parked sleep");
            return true;
        }
        if (rem < prev_rem) {
            prev_rem = rem;
            stall_ms = 0;
        } else {
            stall_ms += 500;
        }
    }

    ESP_LOGW(TAG, "Car Tracker: %u records still queued after upload wait — remaining safely queued in LittleFS",
             (unsigned)prev_rem);
    return true;
}

/* True only for a current GNSS lock: the modem keeps the last fix (valid=true) after the
 * signal is lost, so also require fix_mode != 0 and a recent fix timestamp. */
static bool gps_lock_is_fresh(const modem_location_t *loc, uint32_t poll_interval_sec)
{
    if (!loc || !loc->valid || loc->fix_mode == 0) {
        return false;
    }
    uint32_t max_age = poll_interval_sec * 3U;
    if (max_age < GPS_FIX_MAX_AGE_MIN_S) max_age = GPS_FIX_MAX_AGE_MIN_S;
    uint32_t now_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    return (now_s >= loc->uptime_sec) && ((now_s - loc->uptime_sec) <= max_age);
}

/* --------------------------------------------------------------------------
 * Trip Sampling & Aggregation Task (5 Hz MPU sampling)
 * -------------------------------------------------------------------------- */
static void trip_sampler_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Trip sampler task started");
    int64_t idle_since_us = esp_timer_get_time();
    uint32_t tracker_wifi_idle_ticks = 0;
    bool tracker_wifi_stopped = false;
    bool tracker_flight_mode_entered = false;
    int64_t last_flight_mode_try_us = 0;
    uint32_t gps_poll_sec = 10;
    int64_t last_settings_read_us = 0;
    bool prev_gps_fresh = false;

    while (1) {
        vTaskDelay(pdMS_TO_TICKS(200)); /* 5 Hz */

        trip_logger_config_t cfg;
        trip_logger_get_config(&cfg);
        bool is_car_tracker = (cfg.device_mode == DEVICE_MODE_CAR_TRACKER);

        /* In Car Tracker mode (outside manual Sleep Test), turn off Wi-Fi after 2 min with 0 clients */
        if (is_car_tracker && !tracker_wifi_stopped && s_rtc_sleep_test_phase == SLEEP_TEST_IDLE) {
            wifi_sta_list_t sta_list = {0};
            int clients = (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) ? sta_list.num : 0;
            if (clients > 0) {
                tracker_wifi_idle_ticks = 0;
            } else {
                tracker_wifi_idle_ticks++;
                if (tracker_wifi_idle_ticks >= (CAR_TRACKER_WIFI_IDLE_S * 5)) {
                    ESP_LOGI(TAG, "Car Tracker: no Wi-Fi clients for %us — stopping Wi-Fi radio to save power",
                             (unsigned)CAR_TRACKER_WIFI_IDLE_S);
                    esp_wifi_stop();
                    tracker_wifi_stopped = true;
                }
            }
        } else if (!is_car_tracker) {
            tracker_wifi_idle_ticks = 0;
            tracker_flight_mode_entered = false;
        }

        mpu6050_status_t imu = {0};
        mpu6050_get_status(&imu);
        modem_location_t loc = {0};
        modem_manager_get_current_location(&loc, NULL);

        int64_t now_us = esp_timer_get_time();

        if ((now_us - last_settings_read_us) >= 5000000LL || last_settings_read_us == 0) {
            modem_settings_t ms;
            modem_manager_get_settings(&ms);
            gps_poll_sec = ms.gps_poll_interval_sec ? ms.gps_poll_interval_sec : 10;
            last_settings_read_us = now_us;
        }
        bool gps_fresh = gps_lock_is_fresh(&loc, gps_poll_sec);
        if (gps_fresh != prev_gps_fresh) {
            ESP_LOGI(TAG, "GPS lock %s — stillness source: %s", gps_fresh ? "acquired" : "lost",
                     gps_fresh ? "GPS (+accel)" : "gyro + accel");
            prev_gps_fresh = gps_fresh;
        }
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        trip_state_t cur_state = s_status.state;
        xSemaphoreGive(s_state_mutex);

        /* In Car Tracker mode:
         *  - During an active trip without a fresh GNSS lock, wake 4G (AT+CFUN=1) for Assisted GPS
         *    and keep it awake until GNSS lock is acquired (or re-acquired if lost).
         *  - Once Wi-Fi has timed out AND GNSS has a fresh lock, put 4G into Flight Mode (AT+CFUN=4)
         *    to save cellular RF power while GNSS keeps logging the trip to LittleFS. */
        if (is_car_tracker && s_rtc_sleep_test_phase == SLEEP_TEST_IDLE &&
            (now_us - last_flight_mode_try_us) >= 15000000LL) {
            if (cur_state == TRIP_STATE_ACTIVE && !gps_fresh) {
                modem_status_t mst = {0};
                modem_manager_get_status(&mst);
                if (mst.flight_mode || tracker_flight_mode_entered) {
                    last_flight_mode_try_us = now_us;
                    ESP_LOGI(TAG, "Car Tracker: active trip has no GNSS lock — waking 4G (AT+CFUN=1) for GNSS assist");
                    if (modem_manager_set_flight_mode(false) == ESP_OK) {
                        tracker_flight_mode_entered = false;
                    } else {
                        ESP_LOGW(TAG, "Car Tracker: failed to wake 4G (AT+CFUN=1), will retry in 15s");
                    }
                }
            } else if (tracker_wifi_stopped && gps_fresh && !tracker_flight_mode_entered) {
                modem_status_t mst = {0};
                modem_manager_get_status(&mst);
                if (mst.flight_mode) {
                    tracker_flight_mode_entered = true;
                } else if (mst.uart_ready) {
                    last_flight_mode_try_us = now_us;
                    ESP_LOGI(TAG, "Car Tracker: Wi-Fi off & GPS locked — entering 4G Flight Mode (AT+CFUN=4) to save power");
                    if (modem_manager_set_flight_mode(true) == ESP_OK) {
                        tracker_flight_mode_entered = true;
                    } else {
                        ESP_LOGW(TAG, "Car Tracker: failed to enter Flight Mode (AT+CFUN=4), will retry in 15s");
                    }
                }
            }
        }

        bool imu_above = (imu.present && imu.linear_g >= cfg.motion_g_threshold);
        if (imu_above) {
            s_imu_keep_streak++;
        } else {
            s_imu_keep_streak = 0;
        }
        bool imu_moving = (s_imu_keep_streak >= MOTION_KEEP_TICKS);

        /* GPS material movement detection — filters out stationary GPS drift/accuracy wander.
         * Only a current lock counts: a stale last-known fix (e.g. after entering a tunnel or
         * underground car park) must not keep reporting its last speed. */
        float gps_speed_kmh = loc.valid ? (loc.speed_knots * 1.852f) : 0.0f;
        bool good_hdop = (loc.hdop <= 0.0f || loc.hdop <= 4.0f);
        bool gps_displaced = false;
        if (gps_fresh && good_hdop) {
            if (!s_has_anchor) {
                s_anchor_lat = loc.latitude;
                s_anchor_lon = loc.longitude;
                s_has_anchor = true;
            } else {
                double drift_m = haversine_km(s_anchor_lat, s_anchor_lon, loc.latitude, loc.longitude) * 1000.0;
                double rad_m = (cfg.gps_drift_radius_m >= 10) ? (double)cfg.gps_drift_radius_m : 35.0;
                if (drift_m >= rad_m && drift_m < 5000.0) {
                    gps_displaced = true;
                    s_anchor_lat = loc.latitude;
                    s_anchor_lon = loc.longitude;
                }
            }
            if (gps_speed_kmh >= 6.0f) {
                s_gps_speed_streak++;
            } else {
                s_gps_speed_streak = 0;
            }
        } else {
            s_gps_speed_streak = 0;
        }
        bool gps_moving = gps_displaced || (s_gps_speed_streak >= 2);

        /* No GPS lock: fall back to the gyro (no significant x/y/z rotation = stationary) */
        bool gyro_moving = (!gps_fresh && imu.present && imu.gyro_active_sec >= GYRO_MOVING_SEC);
        bool gyro_start = (gyro_moving && imu.gyro_active_sec >= GYRO_TRIP_START_SEC);

        bool moving = imu_moving || gps_moving || gyro_moving;

        if (cur_state == TRIP_STATE_IDLE) {
            if (is_car_tracker && cfg.enabled && (imu_above || gps_moving || gyro_moving)) {
                idle_since_us = now_us;
                if (imu_above) {
                    s_motion_start_streak++;
                } else {
                    s_motion_start_streak = 0;
                }
                if (s_motion_start_streak >= MOTION_START_TICKS || gps_moving || gyro_start) {
                    s_motion_start_streak = 0;
                    start_new_trip_internal(gps_moving ? "gps_motion" :
                                            (gyro_start ? "gyro_motion" : "mpu_motion"));
                    if (!gps_fresh) {
                        modem_status_t mst = {0};
                        modem_manager_get_status(&mst);
                        if (mst.flight_mode || tracker_flight_mode_entered) {
                            last_flight_mode_try_us = now_us;
                            ESP_LOGI(TAG, "Car Tracker: trip started without GNSS lock — waking 4G (AT+CFUN=1) for GNSS assist");
                            if (modem_manager_set_flight_mode(false) == ESP_OK) {
                                tracker_flight_mode_entered = false;
                            }
                        }
                    }
                }
            } else {
                s_motion_start_streak = 0;
                /* Car Tracker: if woken by a false bump and stationary for trip_timeout_sec, return to parked sleep */
                if (is_car_tracker && s_rtc_sleep_test_phase == SLEEP_TEST_IDLE) {
                    uint32_t idle_sec = (uint32_t)((now_us - idle_since_us) / 1000000LL);
                    if (idle_sec >= cfg.trip_timeout_sec) {
                        ESP_LOGI(TAG, "Car Tracker: stationary for %us with no trip — entering parked sleep",
                                 (unsigned)idle_sec);
                        enter_lowest_power_deep_sleep();
                    }
                } else {
                    idle_since_us = now_us;
                }
            }
            continue;
        }

        /* Active trip: accumulate MPU stats */
        agg_add_sample(&imu);

        if (moving) {
            s_last_motion_us = now_us;
        }
        uint32_t still_sec = (uint32_t)((now_us - s_last_motion_us) / 1000000LL);
        uint32_t dur_sec = (uint32_t)((now_us - s_trip_start_us) / 1000000LL);

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_status.active_trip.duration_sec = dur_sec;
        s_status.active_trip.still_sec = still_sec;
        if (imu.present) {
            if (imu.linear_g > s_status.active_trip.peak_g) s_status.active_trip.peak_g = imu.linear_g;
            if (fabsf(imu.pitch_deg) > fabsf(s_status.active_trip.max_pitch_deg)) {
                s_status.active_trip.max_pitch_deg = imu.pitch_deg;
            }
            if (fabsf(imu.roll_deg) > fabsf(s_status.active_trip.max_roll_deg)) {
                s_status.active_trip.max_roll_deg = imu.roll_deg;
            }
        }
        if (loc.valid) {
            if (gps_speed_kmh > s_status.active_trip.max_speed_kmh) {
                s_status.active_trip.max_speed_kmh = gps_speed_kmh;
            }
            if (!s_status.active_trip.has_start_fix) {
                s_status.active_trip.has_start_fix = true;
                s_status.active_trip.start_lat = loc.latitude;
                s_status.active_trip.start_lon = loc.longitude;
                s_last_dist_lat = loc.latitude;
                s_last_dist_lon = loc.longitude;
                s_has_dist_fix = true;
            }
            s_status.active_trip.has_end_fix = true;
            s_status.active_trip.end_lat = loc.latitude;
            s_status.active_trip.end_lon = loc.longitude;
        }
        xSemaphoreGive(s_state_mutex);

        /* Periodic incremental log point to LittleFS */
        if ((now_us - s_last_log_us) >= (int64_t)cfg.log_interval_sec * 1000000LL) {
            s_last_log_us = now_us;

            /* Update Haversine distance if GPS fix moved > 5 meters and < 5 km */
            if (loc.valid) {
                if (s_has_dist_fix) {
                    double d_km = haversine_km(s_last_dist_lat, s_last_dist_lon, loc.latitude, loc.longitude);
                    if (d_km >= 0.005 && d_km < 5.0) {
                        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                        s_status.active_trip.distance_km += d_km;
                        xSemaphoreGive(s_state_mutex);
                        s_last_dist_lat = loc.latitude;
                        s_last_dist_lon = loc.longitude;
                    }
                } else {
                    s_last_dist_lat = loc.latitude;
                    s_last_dist_lon = loc.longitude;
                    s_has_dist_fix = true;
                }
            }

            battery_status_t bat = {0};
            battery_monitor_get_status(&bat);

            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            s_status.active_trip.point_count++;
            trip_summary_t snap = s_status.active_trip;
            xSemaphoreGive(s_state_mutex);

            enqueue_record("point", NULL, &loc, &s_agg, &bat, &snap);
            agg_reset();
        }

        /* Check trip completion timeout */
        if (still_sec >= cfg.trip_timeout_sec) {
            end_active_trip_internal("idle_timeout");
            idle_since_us = esp_timer_get_time();

            /* In Car Tracker mode: wake 4G only (AT+CFUN=1) if in flight mode, upload queued trip, then sleep */
            if (is_car_tracker && s_rtc_sleep_test_phase == SLEEP_TEST_IDLE) {
                if (car_tracker_wake_4g_and_upload(&cfg, &tracker_flight_mode_entered)) {
                    enter_lowest_power_deep_sleep();
                } else {
                    idle_since_us = esp_timer_get_time();
                }
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * HTTP / HTTPS Periodic Push Task
 * -------------------------------------------------------------------------- */
static esp_err_t push_one_batch(const trip_logger_config_t *cfg, uint32_t *out_sent_count, bool *out_has_more)
{
    if (out_sent_count) *out_sent_count = 0;
    if (out_has_more) *out_has_more = false;

    const size_t line_buf_sz = 2048;
    char *payload = psram_alloc(PUSH_PAYLOAD_BUF_SIZE);
    char *line = psram_alloc(line_buf_sz);
    if (!payload || !line) {
        free(payload);
        free(line);
        return ESP_ERR_NO_MEM;
    }

    /* Safely JSON-escape device_id */
    cJSON *dev_str = cJSON_CreateString(cfg->device_id);
    char *dev_json = dev_str ? cJSON_PrintUnformatted(dev_str) : NULL;
    if (dev_str) cJSON_Delete(dev_str);

    size_t pos = (size_t)snprintf(payload, PUSH_PAYLOAD_BUF_SIZE,
                                  "{\"device_id\":%s,\"records\":[",
                                  dev_json ? dev_json : "\"esp32-4g-tracker\"");
    if (dev_json) cJSON_free(dev_json);

    uint32_t lines_read = 0;
    uint32_t valid_records = 0;
    uint32_t queue_gen = 0;
    bool has_more = false;

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);
    queue_gen = s_queue_generation;
    FILE *f = fopen(QUEUE_FILE_PATH, "r");
    if (f) {
        while (valid_records < PUSH_BATCH_MAX_RECORDS && fgets(line, (int)line_buf_sz, f) != NULL) {
            size_t len = strlen(line);
            bool truncated = (len == line_buf_sz - 1 && line[len - 1] != '\n');
            if (truncated) {
                /* Drain remainder of oversized line so line boundaries stay aligned */
                int ch;
                while ((ch = fgetc(f)) != EOF && ch != '\n') {}
                lines_read++;
                continue;
            }
            while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n')) {
                line[--len] = '\0';
            }
            if (len < 2) {
                lines_read++; /* discard blank/corrupt line without sending */
                continue;
            }
            if (pos + len + 8 >= PUSH_PAYLOAD_BUF_SIZE) {
                has_more = true;
                break;
            }
            if (valid_records > 0) {
                payload[pos++] = ',';
            }
            memcpy(payload + pos, line, len);
            pos += len;
            valid_records++;
            lines_read++;
        }
        if (!has_more && !feof(f)) {
            int peek = fgetc(f);
            if (peek != EOF) {
                has_more = true;
            }
        }
        fclose(f);
    }
    xSemaphoreGive(s_queue_mutex);
    free(line);

    if (out_has_more) *out_has_more = has_more;

    if (valid_records == 0) {
        free(payload);
        if (lines_read > 0) {
            queue_drop_first_lines(lines_read, queue_gen);
        }
        return ESP_OK;
    }

    payload[pos++] = ']';
    payload[pos++] = '}';
    payload[pos] = '\0';

    /* In Car Tracker mode (or whenever USB RNDIS is unavailable), upload directly over UART1
     * using the SIM7670G's built-in AT HTTP(S) stack. */
    modem_status_t mst = {0};
    modem_manager_get_status(&mst);
    bool use_uart_http = (cfg->device_mode == DEVICE_MODE_CAR_TRACKER) ||
                         (mst.ppp_state != MODEM_PPP_STATE_CONNECTED);

    esp_err_t err = ESP_FAIL;
    int status_code = 0;

    if (use_uart_http) {
        err = modem_manager_http_post(cfg->endpoint_url, cfg->api_key, payload, pos, &status_code);
        free(payload);
    } else {
        esp_http_client_config_t http_cfg = {
            .url = cfg->endpoint_url,
            .method = HTTP_METHOD_POST,
            .timeout_ms = 15000,
            .buffer_size = 1024,
            .buffer_size_tx = 2048,
        };

        if (strncasecmp(cfg->endpoint_url, "https://", 8) == 0) {
            if (cfg->tls_skip_verify) {
                http_cfg.skip_cert_common_name_check = true;
                http_cfg.crt_bundle_attach = NULL;
            } else {
                http_cfg.crt_bundle_attach = esp_crt_bundle_attach;
            }
        }

        esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
        if (!client) {
            free(payload);
            return ESP_FAIL;
        }

        esp_http_client_set_header(client, "Content-Type", "application/json");
        if (cfg->api_key[0]) {
            esp_http_client_set_header(client, "X-API-Key", cfg->api_key);
        }
        esp_http_client_set_post_field(client, payload, (int)pos);

        err = esp_http_client_perform(client);
        status_code = esp_http_client_get_status_code(client);
        esp_http_client_cleanup(client);
        free(payload);
    }

    uint32_t now_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    if (err == ESP_OK && status_code >= 200 && status_code < 300) {
        queue_drop_first_lines(lines_read, queue_gen);
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_status.total_pushed_records += valid_records;
        s_status.push_success_count++;
        s_status.last_http_status = status_code;
        s_status.last_push_uptime_sec = now_s;
        s_status.last_push_error[0] = '\0';
        xSemaphoreGive(s_state_mutex);
        status_led_flash(0, 180, 255, 200);
        ESP_LOGI(TAG, "Pushed %u records to %s (HTTP %d)", (unsigned)valid_records, cfg->endpoint_url, status_code);
        if (out_sent_count) *out_sent_count = valid_records;
        return ESP_OK;
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.push_fail_count++;
    s_status.last_http_status = status_code;
    s_status.last_push_uptime_sec = now_s;
    if (err != ESP_OK) {
        snprintf(s_status.last_push_error, sizeof(s_status.last_push_error),
                 "HTTP client error: %s", esp_err_to_name(err));
    } else {
        snprintf(s_status.last_push_error, sizeof(s_status.last_push_error),
                 "Server returned HTTP %d", status_code);
    }
    xSemaphoreGive(s_state_mutex);

    ESP_LOGW(TAG, "Push to %s failed (err=%s, HTTP=%d)", cfg->endpoint_url, esp_err_to_name(err), status_code);
    return (err != ESP_OK) ? err : ESP_FAIL;
}

static void trip_push_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Trip HTTP/HTTPS push task started (uploads on trip completion, manual Push Now, or retry backoff)");

    uint32_t backoff_sec = 15;

    while (1) {
        /* If records remain queued, retry on backoff; otherwise wait indefinitely for next trigger */
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        uint32_t pending = s_status.queued_records;
        bool has_url = (s_cfg.endpoint_url[0] != '\0');
        xSemaphoreGive(s_state_mutex);

        TickType_t wait_ticks = (pending > 0 && has_url) ? pdMS_TO_TICKS(backoff_sec * 1000U) : portMAX_DELAY;
        EventBits_t bits = xEventGroupWaitBits(s_push_evg, EV_PUSH_NOW_BIT, pdTRUE, pdFALSE, wait_ticks);
        if (bits & EV_PUSH_NOW_BIT) {
            backoff_sec = 15;
        }

        trip_logger_config_t cfg;
        trip_logger_get_config(&cfg);
        if (cfg.endpoint_url[0] == '\0') {
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.last_push_error, "Skipped: Endpoint URL not configured", sizeof(s_status.last_push_error));
            xSemaphoreGive(s_state_mutex);
            continue;
        }

        /* Attempt push if 4G cellular data is ready (UART1 LTE attach or RNDIS) */
        modem_status_t mst = {0};
        modem_manager_get_status(&mst);
        bool data_ready = (cfg.device_mode == DEVICE_MODE_CAR_TRACKER)
                              ? modem_manager_is_cellular_data_ready()
                              : (mst.ppp_state == MODEM_PPP_STATE_CONNECTED || modem_manager_is_cellular_data_ready());
        if (!data_ready) {
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.last_push_error, "Deferred: 4G cellular not attached", sizeof(s_status.last_push_error));
            xSemaphoreGive(s_state_mutex);
            if (backoff_sec < 120) backoff_sec = (backoff_sec * 2 > 120) ? 120 : (backoff_sec * 2);
            continue;
        }

        /* Drain queued batches until empty or an error occurs */
        bool push_failed = false;
        for (int b = 0; b < 50; b++) {
            uint32_t sent = 0;
            bool has_more = false;
            esp_err_t res = push_one_batch(&cfg, &sent, &has_more);
            if (res != ESP_OK) {
                push_failed = true;
                break;
            }
            if (!has_more) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }

        if (push_failed) {
            if (backoff_sec < 120) backoff_sec = (backoff_sec * 2 > 120) ? 120 : (backoff_sec * 2);
        } else {
            backoff_sec = 15;
        }
    }
}

/* --------------------------------------------------------------------------
 * Deep Sleep & MPU Wake-Up Test Supervisor
 * -------------------------------------------------------------------------- */
/* Smooth 0.5s fade-in + 0.5s fade-out (1s total) to 25% orange (R=255, G=90, B=0) */
static bool orange_sleep_pulse_cb(void)
{
    const int steps = 25; /* 25 * 20 ms = 500 ms per direction (1 s total) */
    const float peak_r = 255.0f * 0.25f;
    const float peak_g = 90.0f  * 0.25f;

    /* Fade in (500 ms) */
    for (int i = 1; i <= steps; i++) {
        float t = (float)i / (float)steps;
        float k = 0.5f * (1.0f - cosf(3.14159265f * t));
        status_led_set_direct_rgb((uint8_t)(peak_r * k), (uint8_t)(peak_g * k), 0);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    /* Fade out (500 ms) */
    for (int i = steps - 1; i >= 0; i--) {
        float t = (float)i / (float)steps;
        float k = 0.5f * (1.0f - cosf(3.14159265f * t));
        status_led_set_direct_rgb((uint8_t)(peak_r * k), (uint8_t)(peak_g * k), 0);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    status_led_set_direct_rgb(0, 0, 0);
    return false;
}

static void enter_lowest_power_deep_sleep(void)
{
    if (s_entering_sleep) {
        return;
    }
    s_entering_sleep = true;

    trip_logger_config_t cfg;
    trip_logger_get_config(&cfg);

    /* Wait for any in-flight LittleFS queue append/compaction to finish before cutting power */
    if (s_queue_mutex) {
        xSemaphoreTake(s_queue_mutex, portMAX_DELAY);
    }

    esp_wifi_stop();
    status_led_pause(true);
    status_led_set_direct_rgb(0, 0, 0);

    /* Gracefully power off SIM7670G via AT+CPOF + 2.5s Toff BEFORE cutting GPIO33 VVBAT
     * (per A7670/SIM7670G Hardware Design Section 3.2.2 to prevent NOR flash corruption). */
    mpu6050_log_stop();
    modem_manager_safe_power_off();
    vTaskDelay(pdMS_TO_TICKS(150));

    if (cfg.sleep_light_pulse) {
        ESP_LOGI(TAG, "Entering Light Sleep + 10s sleep / 1s 25%% orange LED pulse (gyro wake)...");
        mpu6050_enter_light_sleep_wom(orange_sleep_pulse_cb, 10000);
        /* Motion detected! Reboot cleanly into the next sleep-test phase */
        s_rtc_light_sleep_mpu_wake = true;
        esp_restart();
    } else {
        ESP_LOGI(TAG, "Entering ESP32-S3 lowest-power Deep Sleep (LED OFF, MPU INT=GPIO21)...");
        mpu6050_enter_deep_sleep_wom();
        /* Only reached if WoM arming failed; release mutex and restore LED/flag */
        if (s_queue_mutex) {
            xSemaphoreGive(s_queue_mutex);
        }
        status_led_pause(false);
        s_entering_sleep = false;
    }
}

static void sleep_test_delay_enter_task(void *arg)
{
    (void)arg;
    /* Brief delay so HTTP POST response reaches the browser cleanly before Wi-Fi stops */
    vTaskDelay(pdMS_TO_TICKS(800));
    enter_lowest_power_deep_sleep();
    vTaskDelete(NULL);
}

static void sleep_test_supervisor_task(void *arg)
{
    (void)arg;
    ESP_LOGI(TAG, "Sleep Test Awake (wake #%u): 4G radio & GPS starting; will return to sleep after %us with no movement and no Wi-Fi clients",
             (unsigned)s_rtc_sleep_test_wakes, (unsigned)SLEEP_TEST_IDLE_TIMEOUT_S);

    uint32_t idle_ticks = 0;
    uint32_t motion_streak = 0;

    while (s_rtc_sleep_test_phase == SLEEP_TEST_AWAKE) {
        vTaskDelay(pdMS_TO_TICKS(200)); /* 5 Hz so brief bumps/movement are never missed */

        trip_logger_config_t cfg;
        trip_logger_get_config(&cfg);

        /* 1. Track whether GPS fix has been acquired since wake (for UI visibility) */
        modem_location_t loc = {0};
        modem_manager_get_current_location(&loc, NULL);
        if (loc.valid) {
            s_rtc_sleep_test_gps_fixed = true;
        }

        /* 2. Check MPU-6050 movement: require 2 consecutive samples (~0.4s) above >= 0.20 g
         *    (or higher if configured) so minor bumps/vibration don't reset the 40s countdown. */
        mpu6050_status_t imu = {0};
        mpu6050_get_status(&imu);
        float thr_g = (cfg.motion_g_threshold > 0.20f) ? cfg.motion_g_threshold : 0.20f;
        if (imu.present && imu.linear_g >= thr_g) {
            motion_streak++;
        } else {
            motion_streak = 0;
        }
        bool moving = (motion_streak >= 2) || (imu.present && imu.gyro_active_sec >= 2);

        /* 3. Check connected Wi-Fi SoftAP clients */
        wifi_sta_list_t sta_list = {0};
        int clients = 0;
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
            clients = sta_list.num;
        }
        s_sleep_test_ap_clients = clients;

        /* Any movement OR any connected Wi-Fi client resets the 40s sleep countdown */
        if (moving || clients > 0) {
            idle_ticks = 0;
        } else {
            idle_ticks++;
        }
        s_sleep_test_wifi_idle_sec = idle_ticks / 5;

        /* After 40s with no movement and no Wi-Fi connection: go back to sleep (GPIO33 LOW) */
        if (idle_ticks >= (SLEEP_TEST_IDLE_TIMEOUT_S * 5)) {
            ESP_LOGI(TAG, "Sleep Test: no movement and no Wi-Fi clients for %us — cutting GPIO33 & returning to sleep",
                     (unsigned)SLEEP_TEST_IDLE_TIMEOUT_S);
            s_rtc_sleep_test_wifi_off = true;
            s_rtc_sleep_test_phase = SLEEP_TEST_SLEEPING;
            enter_lowest_power_deep_sleep();
        }
    }
    vTaskDelete(NULL);
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */
esp_err_t trip_logger_init(void)
{
    s_state_mutex = xSemaphoreCreateMutex();
    s_queue_mutex = xSemaphoreCreateMutex();
    s_push_evg = xEventGroupCreate();
    if (!s_state_mutex || !s_queue_mutex || !s_push_evg) {
        return ESP_ERR_NO_MEM;
    }

    memset(&s_status, 0, sizeof(s_status));
    load_config_from_nvs();
    agg_reset();

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);
    /* Recover compacted temp queue if power was lost between unlink and rename */
    struct stat st_q, st_tmp;
    if (stat(QUEUE_FILE_PATH, &st_q) != 0 && stat(QUEUE_TMP_PATH, &st_tmp) == 0) {
        ESP_LOGW(TAG, "Recovering %s -> %s after interrupted compaction", QUEUE_TMP_PATH, QUEUE_FILE_PATH);
        rename(QUEUE_TMP_PATH, QUEUE_FILE_PATH);
    }
    refresh_queue_stats_locked();
    xSemaphoreGive(s_queue_mutex);

    xTaskCreate(trip_sampler_task, "trip_sampler", 8192, NULL, 4, NULL);
    xTaskCreate(trip_push_task, "trip_push", 10240, NULL, 4, NULL);

    /* Advance Sleep & Wake-Up Test state machine if woken from deep or light sleep */
    esp_sleep_wakeup_cause_t wake = esp_sleep_get_wakeup_cause();
    s_sleep_test_woken_by_mpu = (wake == ESP_SLEEP_WAKEUP_EXT0) || s_rtc_light_sleep_mpu_wake;
    s_rtc_light_sleep_mpu_wake = false;
    if (s_rtc_sleep_test_phase == SLEEP_TEST_SLEEPING) {
        s_rtc_sleep_test_wakes++;
        s_rtc_sleep_test_phase = SLEEP_TEST_AWAKE;
        s_rtc_sleep_test_gps_fixed = false;
        s_sleep_test_wifi_idle_sec = 0;
        ESP_LOGI(TAG, "Sleep Test: Wake #%u detected (MPU EXT0=%s) — ESP32-S3, 4G radio & GPS active",
                 (unsigned)s_rtc_sleep_test_wakes, s_sleep_test_woken_by_mpu ? "YES" : "NO");
        xTaskCreate(sleep_test_supervisor_task, "sleep_test", 4096, NULL, 4, NULL);
    }

    ESP_LOGI(TAG, "Trip Logger initialized (enabled=%s, device=%s, log=%us, timeout=%us, drift=%um, queued=%u)",
             s_cfg.enabled ? "YES" : "NO", s_cfg.device_id,
             (unsigned)s_cfg.log_interval_sec,
             (unsigned)s_cfg.trip_timeout_sec, (unsigned)s_cfg.gps_drift_radius_m,
             (unsigned)s_status.queued_records);
    return ESP_OK;
}

void trip_logger_get_config(trip_logger_config_t *out_cfg)
{
    if (!out_cfg || !s_state_mutex) return;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *out_cfg = s_cfg;
    xSemaphoreGive(s_state_mutex);
}

esp_err_t trip_logger_set_config(const trip_logger_config_t *cfg)
{
    if (!cfg || !s_state_mutex) return ESP_ERR_INVALID_ARG;

    trip_logger_config_t clean = *cfg;
    if (clean.log_interval_sec < 2) clean.log_interval_sec = 2;
    if (clean.log_interval_sec > 300) clean.log_interval_sec = 300;
    if (clean.trip_timeout_sec < 30) clean.trip_timeout_sec = 30;
    if (clean.trip_timeout_sec > 7200) clean.trip_timeout_sec = 7200;
    if (clean.gps_drift_radius_m < 10) clean.gps_drift_radius_m = 10;
    if (clean.gps_drift_radius_m > 200) clean.gps_drift_radius_m = 200;
    if (clean.motion_g_threshold < 0.05f) clean.motion_g_threshold = 0.05f;
    if (clean.motion_g_threshold > 2.0f) clean.motion_g_threshold = 2.0f;
    if (!clean.device_id[0]) {
        strlcpy(clean.device_id, "esp32-4g-tracker", sizeof(clean.device_id));
    }

    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_cfg = clean;
    xSemaphoreGive(s_state_mutex);

    return save_config_to_nvs(&clean);
}

void trip_logger_get_status(trip_logger_status_t *out_status)
{
    if (!out_status || !s_state_mutex) return;
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    *out_status = s_status;
    xSemaphoreGive(s_state_mutex);
}

esp_err_t trip_logger_manual_start(void)
{
    start_new_trip_internal("manual");
    return ESP_OK;
}

esp_err_t trip_logger_manual_end(const char *reason)
{
    end_active_trip_internal(reason ? reason : "manual");
    return ESP_OK;
}

esp_err_t trip_logger_push_now(void)
{
    if (!s_push_evg) return ESP_ERR_INVALID_STATE;
    xEventGroupSetBits(s_push_evg, EV_PUSH_NOW_BIT);
    return ESP_OK;
}

esp_err_t trip_logger_clear_queue(void)
{
    if (!s_queue_mutex) return ESP_ERR_INVALID_STATE;
    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);
    s_queue_generation++;
    unlink(QUEUE_FILE_PATH);
    unlink(QUEUE_TMP_PATH);
    sync_queue_stats_to_status(0, 0);
    xSemaphoreGive(s_queue_mutex);
    ESP_LOGI(TAG, "LittleFS trip queue cleared");
    return ESP_OK;
}

const char *trip_logger_sleep_test_phase_str(sleep_test_phase_t phase)
{
    switch (phase) {
    case SLEEP_TEST_IDLE:     return "idle";
    case SLEEP_TEST_SLEEPING: return "sleeping";
    case SLEEP_TEST_AWAKE:    return "awake";
    default:                  return "unknown";
    }
}

esp_err_t trip_logger_sleep_test_start(void)
{
    mpu6050_status_t imu = {0};
    mpu6050_get_status(&imu);
    if (!imu.present) {
        ESP_LOGW(TAG, "Cannot start Sleep Test: MPU-6050 not detected on I2C1");
        return ESP_ERR_NOT_FOUND;
    }

    s_rtc_sleep_test_phase = SLEEP_TEST_SLEEPING;
    s_rtc_sleep_test_wakes = 0;
    s_rtc_sleep_test_gps_fixed = false;
    s_rtc_sleep_test_wifi_off = false;
    s_sleep_test_wifi_idle_sec = 0;

    ESP_LOGI(TAG, "Sleep & Wake-Up Test STARTED: cutting GPIO33 & entering sleep in 800 ms...");
    xTaskCreate(sleep_test_delay_enter_task, "sleep_test_go", 3072, NULL, 5, NULL);
    return ESP_OK;
}

esp_err_t trip_logger_sleep_test_reset(void)
{
    s_rtc_sleep_test_phase = SLEEP_TEST_IDLE;
    s_rtc_sleep_test_wakes = 0;
    s_rtc_sleep_test_gps_fixed = false;
    s_rtc_sleep_test_wifi_off = false;
    s_sleep_test_wifi_idle_sec = 0;
    ESP_LOGI(TAG, "Sleep & Wake-Up Test reset to IDLE");
    return ESP_OK;
}

esp_err_t trip_logger_sleep_test_set_mode(bool light_sleep_pulse)
{
    trip_logger_config_t cfg;
    trip_logger_get_config(&cfg);
    cfg.sleep_light_pulse = light_sleep_pulse;
    return trip_logger_set_config(&cfg);
}

device_mode_t trip_logger_get_device_mode(void)
{
    trip_logger_config_t cfg = {0};
    trip_logger_get_config(&cfg);
    return cfg.device_mode;
}

esp_err_t trip_logger_set_device_mode(device_mode_t mode)
{
    trip_logger_config_t cfg = {0};
    trip_logger_get_config(&cfg);
    cfg.device_mode = (mode == DEVICE_MODE_CAR_TRACKER) ? DEVICE_MODE_CAR_TRACKER : DEVICE_MODE_WIFI_AP;
    cfg.enabled = (cfg.device_mode == DEVICE_MODE_CAR_TRACKER);
    ESP_LOGI(TAG, "Overarching device mode set to: %s (auto-logging=%s)",
             trip_logger_device_mode_str(cfg.device_mode), cfg.enabled ? "ON" : "OFF");
    return trip_logger_set_config(&cfg);
}

const char *trip_logger_device_mode_str(device_mode_t mode)
{
    return (mode == DEVICE_MODE_CAR_TRACKER) ? "car_tracker" : "wifi_ap";
}

void trip_logger_sleep_test_get_status(sleep_test_status_t *out_status)
{
    if (!out_status) return;
    memset(out_status, 0, sizeof(*out_status));
    trip_logger_config_t cfg;
    trip_logger_get_config(&cfg);
    out_status->phase = (sleep_test_phase_t)s_rtc_sleep_test_phase;
    out_status->wake_count = s_rtc_sleep_test_wakes;
    out_status->woken_by_mpu = s_sleep_test_woken_by_mpu;
    out_status->gps_fix_acquired = s_rtc_sleep_test_gps_fixed;
    out_status->wifi_off_triggered = s_rtc_sleep_test_wifi_off;
    out_status->wifi_idle_sec = s_sleep_test_wifi_idle_sec;
    out_status->wifi_idle_timeout_sec = SLEEP_TEST_IDLE_TIMEOUT_S;
    out_status->ap_clients_connected = s_sleep_test_ap_clients;
    out_status->light_sleep_pulse = cfg.sleep_light_pulse;

    switch (out_status->phase) {
    case SLEEP_TEST_IDLE:
        strlcpy(out_status->status_note, "Ready: enters sleep (GPIO33 OFF), wakes on motion, sleeps again after 40s idle.", sizeof(out_status->status_note));
        break;
    case SLEEP_TEST_SLEEPING:
        strlcpy(out_status->status_note, "Entering sleep (GPIO33 OFF) — move MPU-6050 to wake ESP32-S3, 4G & GPS...", sizeof(out_status->status_note));
        break;
    case SLEEP_TEST_AWAKE:
        snprintf(out_status->status_note, sizeof(out_status->status_note),
                 "Awake (wake #%u, GPS=%s). No movement & no Wi-Fi for %us returns to sleep.",
                 (unsigned)out_status->wake_count,
                 out_status->gps_fix_acquired ? "FIXED" : "acquiring",
                 (unsigned)SLEEP_TEST_IDLE_TIMEOUT_S);
        break;
    }
}
