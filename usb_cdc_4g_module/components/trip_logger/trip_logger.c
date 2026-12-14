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
#define PUSH_BATCH_MAX_RECORDS  20
#define PUSH_PAYLOAD_BUF_SIZE   20480
#define MOTION_START_TICKS      10                  /* 10 * 200ms = 2.0s sustained motion to start trip */
#define MOTION_KEEP_TICKS       3                   /* 3 * 200ms = 0.6s sustained MPU motion to reset stillness timer */
#define SLEEP_TEST_WIFI_IDLE_S  120                 /* 2 minutes with no Wi-Fi clients -> Wi-Fi OFF + deep sleep */

#define EV_PUSH_NOW_BIT         BIT0

/* Sleep & Wake-Up Test state preserved in RTC Slow RAM across deep sleep */
RTC_DATA_ATTR static uint32_t s_rtc_sleep_test_phase = SLEEP_TEST_IDLE;
RTC_DATA_ATTR static uint32_t s_rtc_sleep_test_wakes = 0;
RTC_DATA_ATTR static bool s_rtc_sleep_test_gps_fixed = false;
RTC_DATA_ATTR static bool s_rtc_sleep_test_wifi_off = false;
RTC_DATA_ATTR static bool s_rtc_light_sleep_mpu_wake = false;

static SemaphoreHandle_t s_state_mutex = NULL;
static SemaphoreHandle_t s_queue_mutex = NULL;
static EventGroupHandle_t s_push_evg = NULL;

static trip_logger_config_t s_cfg;
static trip_logger_status_t s_status;
static uint32_t s_sleep_test_wifi_idle_sec = 0;
static int s_sleep_test_ap_clients = 0;
static bool s_sleep_test_woken_by_mpu = false;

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
    s_cfg.trip_timeout_sec = 1200;  /* 20 minutes default */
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

    nvs_close(h);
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
static void refresh_queue_stats_locked(void)
{
    uint32_t lines = 0;
    uint32_t bytes = 0;
    struct stat st;
    if (stat(QUEUE_FILE_PATH, &st) == 0 && st.st_size > 0) {
        bytes = (uint32_t)st.st_size;
        FILE *f = fopen(QUEUE_FILE_PATH, "r");
        if (f) {
            int ch;
            while ((ch = fgetc(f)) != EOF) {
                if (ch == '\n') lines++;
            }
            fclose(f);
        }
    }
    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
    s_status.queued_records = lines;
    s_status.queue_bytes = bytes;
    xSemaphoreGive(s_state_mutex);
}

static esp_err_t queue_append_json_line(const char *json_line)
{
    if (!json_line || !json_line[0]) return ESP_ERR_INVALID_ARG;

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);

    struct stat st;
    if (stat(QUEUE_FILE_PATH, &st) == 0 && st.st_size >= QUEUE_MAX_BYTES) {
        ESP_LOGW(TAG, "LittleFS trip queue reached %u byte cap — dropping oldest would be needed; skipping append",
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
    size_t len = strlen(json_line);
    fwrite(json_line, 1, len, f);
    fputc('\n', f);
    fclose(f);

    refresh_queue_stats_locked();
    xSemaphoreGive(s_queue_mutex);
    return ESP_OK;
}

/* Remove the first `lines_to_drop` lines from QUEUE_FILE_PATH */
static esp_err_t queue_drop_first_lines(uint32_t lines_to_drop)
{
    if (lines_to_drop == 0) return ESP_OK;

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);

    FILE *in = fopen(QUEUE_FILE_PATH, "r");
    if (!in) {
        refresh_queue_stats_locked();
        xSemaphoreGive(s_queue_mutex);
        return ESP_OK;
    }

    FILE *out = fopen(QUEUE_TMP_PATH, "w");
    if (!out) {
        fclose(in);
        xSemaphoreGive(s_queue_mutex);
        return ESP_FAIL;
    }

    char line[1024];
    uint32_t skipped = 0;
    uint32_t kept = 0;
    while (fgets(line, sizeof(line), in) != NULL) {
        if (skipped < lines_to_drop) {
            skipped++;
            continue;
        }
        fputs(line, out);
        kept++;
    }
    fclose(in);
    fclose(out);

    unlink(QUEUE_FILE_PATH);
    if (kept > 0) {
        rename(QUEUE_TMP_PATH, QUEUE_FILE_PATH);
    } else {
        unlink(QUEUE_TMP_PATH);
    }

    refresh_queue_stats_locked();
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
                if (tracker_wifi_idle_ticks >= (SLEEP_TEST_WIFI_IDLE_S * 5)) {
                    ESP_LOGI(TAG, "Car Tracker: no Wi-Fi clients for %us — stopping Wi-Fi radio to save power",
                             (unsigned)SLEEP_TEST_WIFI_IDLE_S);
                    esp_wifi_stop();
                    tracker_wifi_stopped = true;
                }
            }
        } else if (!is_car_tracker) {
            tracker_wifi_idle_ticks = 0;
        }

        mpu6050_status_t imu = {0};
        mpu6050_get_status(&imu);
        modem_location_t loc = {0};
        modem_manager_get_current_location(&loc, NULL);

        int64_t now_us = esp_timer_get_time();

        bool imu_above = (imu.present && imu.linear_g >= cfg.motion_g_threshold);
        if (imu_above) {
            s_imu_keep_streak++;
        } else {
            s_imu_keep_streak = 0;
        }
        bool imu_moving = (s_imu_keep_streak >= MOTION_KEEP_TICKS);

        /* GPS material movement detection — filters out stationary GPS drift/accuracy wander */
        float gps_speed_kmh = loc.valid ? (loc.speed_knots * 1.852f) : 0.0f;
        bool good_hdop = (loc.hdop <= 0.0f || loc.hdop <= 4.0f);
        bool gps_displaced = false;
        if (loc.valid && good_hdop) {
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
        bool moving = imu_moving || gps_moving;

        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        trip_state_t cur_state = s_status.state;
        xSemaphoreGive(s_state_mutex);

        if (cur_state == TRIP_STATE_IDLE) {
            if (is_car_tracker && cfg.enabled && (imu_above || gps_moving)) {
                idle_since_us = now_us;
                s_motion_start_streak++;
                if (s_motion_start_streak >= MOTION_START_TICKS || gps_moving) {
                    s_motion_start_streak = 0;
                    start_new_trip_internal(gps_moving ? "gps_motion" : "mpu_motion");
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

            /* In Car Tracker mode: wait briefly for trip upload to drain, then enter parked sleep */
            if (is_car_tracker && s_rtc_sleep_test_phase == SLEEP_TEST_IDLE) {
                ESP_LOGI(TAG, "Car Tracker: trip finalized — waiting up to 20s for upload before parked sleep...");
                for (int w = 0; w < 40; w++) {
                    vTaskDelay(pdMS_TO_TICKS(500));
                    xSemaphoreTake(s_state_mutex, portMAX_DELAY);
                    uint32_t rem = s_status.queued_records;
                    xSemaphoreGive(s_state_mutex);
                    if (rem == 0) break;
                }
                enter_lowest_power_deep_sleep();
            }
        }
    }
}

/* --------------------------------------------------------------------------
 * HTTP / HTTPS Periodic Push Task
 * -------------------------------------------------------------------------- */
static esp_err_t push_one_batch(const trip_logger_config_t *cfg, uint32_t *out_sent_count)
{
    if (out_sent_count) *out_sent_count = 0;

    char *payload = psram_alloc(PUSH_PAYLOAD_BUF_SIZE);
    if (!payload) {
        return ESP_ERR_NO_MEM;
    }

    uint32_t batch_lines = 0;
    size_t pos = (size_t)snprintf(payload, PUSH_PAYLOAD_BUF_SIZE,
                                  "{\"device_id\":\"%s\",\"records\":[", cfg->device_id);

    xSemaphoreTake(s_queue_mutex, portMAX_DELAY);
    FILE *f = fopen(QUEUE_FILE_PATH, "r");
    if (f) {
        char line[1024];
        while (batch_lines < PUSH_BATCH_MAX_RECORDS && fgets(line, sizeof(line), f) != NULL) {
            size_t len = strlen(line);
            while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n')) {
                line[--len] = '\0';
            }
            if (len < 2) {
                batch_lines++; /* skip blank/corrupt line */
                continue;
            }
            if (pos + len + 8 >= PUSH_PAYLOAD_BUF_SIZE) {
                break;
            }
            if (batch_lines > 0 && payload[pos - 1] != '[') {
                payload[pos++] = ',';
            }
            memcpy(payload + pos, line, len);
            pos += len;
            batch_lines++;
        }
        fclose(f);
    }
    xSemaphoreGive(s_queue_mutex);

    if (batch_lines == 0) {
        free(payload);
        return ESP_OK;
    }

    payload[pos++] = ']';
    payload[pos++] = '}';
    payload[pos] = '\0';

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

    esp_err_t err = esp_http_client_perform(client);
    int status_code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    free(payload);

    uint32_t now_s = (uint32_t)(esp_timer_get_time() / 1000000LL);
    if (err == ESP_OK && status_code >= 200 && status_code < 300) {
        queue_drop_first_lines(batch_lines);
        xSemaphoreTake(s_state_mutex, portMAX_DELAY);
        s_status.total_pushed_records += batch_lines;
        s_status.push_success_count++;
        s_status.last_http_status = status_code;
        s_status.last_push_uptime_sec = now_s;
        s_status.last_push_error[0] = '\0';
        xSemaphoreGive(s_state_mutex);
        status_led_flash(0, 180, 255, 200);
        ESP_LOGI(TAG, "Pushed %u records to %s (HTTP %d)", (unsigned)batch_lines, cfg->endpoint_url, status_code);
        if (out_sent_count) *out_sent_count = batch_lines;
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
    ESP_LOGI(TAG, "Trip HTTP/HTTPS push task started (uploads on trip completion or manual Push Now)");

    while (1) {
        /* Event-driven only: wait until a trip completes (or manual Push Now is triggered) */
        xEventGroupWaitBits(s_push_evg, EV_PUSH_NOW_BIT, pdTRUE, pdFALSE, portMAX_DELAY);

        trip_logger_config_t cfg;
        trip_logger_get_config(&cfg);
        if (cfg.endpoint_url[0] == '\0') {
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.last_push_error, "Skipped: Endpoint URL not configured", sizeof(s_status.last_push_error));
            xSemaphoreGive(s_state_mutex);
            continue;
        }

        /* Only attempt push if 4G PPP is connected */
        modem_status_t mst = {0};
        modem_manager_get_status(&mst);
        if (mst.ppp_state != MODEM_PPP_STATE_CONNECTED) {
            xSemaphoreTake(s_state_mutex, portMAX_DELAY);
            strlcpy(s_status.last_push_error, "Deferred: 4G PPP not connected", sizeof(s_status.last_push_error));
            xSemaphoreGive(s_state_mutex);
            continue;
        }

        /* Drain all queued batches for the completed trip until queue is empty or an error occurs */
        for (int b = 0; b < 50; b++) {
            uint32_t sent = 0;
            esp_err_t res = push_one_batch(&cfg, &sent);
            if (res != ESP_OK || sent < PUSH_BATCH_MAX_RECORDS) {
                break;
            }
            vTaskDelay(pdMS_TO_TICKS(200));
        }
    }
}

/* --------------------------------------------------------------------------
 * Deep Sleep & MPU Wake-Up Test Supervisor
 * -------------------------------------------------------------------------- */
/* Smooth 1s fade-in + 1s fade-out to 33% orange (R=255, G=90, B=0 -> peak R=84, G=30, B=0) */
static bool orange_sleep_pulse_cb(void)
{
    const int steps = 50; /* 50 * 20 ms = 1000 ms per direction */
    const float peak_r = 255.0f * 0.33f;
    const float peak_g = 90.0f  * 0.33f;

    /* Fade in (1 s) */
    for (int i = 1; i <= steps; i++) {
        if (gpio_get_level(MPU6050_INT_GPIO) == 0) {
            status_led_set_direct_rgb(0, 0, 0);
            return true;
        }
        float t = (float)i / (float)steps;
        float k = 0.5f * (1.0f - cosf(3.14159265f * t));
        status_led_set_direct_rgb((uint8_t)(peak_r * k), (uint8_t)(peak_g * k), 0);
        vTaskDelay(pdMS_TO_TICKS(20));
    }

    /* Fade out (1 s) */
    for (int i = steps - 1; i >= 0; i--) {
        if (gpio_get_level(MPU6050_INT_GPIO) == 0) {
            status_led_set_direct_rgb(0, 0, 0);
            return true;
        }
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
    trip_logger_config_t cfg;
    trip_logger_get_config(&cfg);

    esp_wifi_stop();
    status_led_pause(true);
    status_led_set_direct_rgb(0, 0, 0);
    vTaskDelay(pdMS_TO_TICKS(150));

    if (cfg.sleep_light_pulse) {
        ESP_LOGI(TAG, "Entering Light Sleep + 7s 33%% orange LED pulse (2s pulse + 5s sleep, MPU INT=GPIO21)...");
        mpu6050_enter_light_sleep_wom(orange_sleep_pulse_cb, 5000);
        /* Motion detected! Reboot cleanly into the next sleep-test phase */
        s_rtc_light_sleep_mpu_wake = true;
        esp_restart();
    } else {
        ESP_LOGI(TAG, "Entering ESP32-S3 lowest-power Deep Sleep (LED OFF, MPU INT=GPIO21)...");
        mpu6050_enter_deep_sleep_wom();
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
    ESP_LOGI(TAG, "Sleep Test Phase 1 Awake: waiting for GPS fix to log & monitoring Wi-Fi idle (120s)...");
    bool trip_started_for_test = false;

    while (s_rtc_sleep_test_phase == SLEEP_TEST_PHASE1_AWAKE_LOGGING) {
        vTaskDelay(pdMS_TO_TICKS(1000));

        /* 1. Once GPS location is fixed, begin logging data */
        modem_location_t loc = {0};
        modem_manager_get_current_location(&loc, NULL);
        if (loc.valid) {
            s_rtc_sleep_test_gps_fixed = true;
            if (!trip_started_for_test) {
                trip_started_for_test = true;
                trip_logger_manual_start();
                ESP_LOGI(TAG, "Sleep Test: GPS fixed — started logging trip data");
            }
        }

        /* 2. Check connected Wi-Fi SoftAP clients */
        wifi_sta_list_t sta_list = {0};
        int clients = 0;
        if (esp_wifi_ap_get_sta_list(&sta_list) == ESP_OK) {
            clients = sta_list.num;
        }
        s_sleep_test_ap_clients = clients;

        if (clients > 0) {
            s_sleep_test_wifi_idle_sec = 0;
        } else {
            s_sleep_test_wifi_idle_sec++;
        }

        /* After 2 minutes (120s) with no Wi-Fi clients: turn off Wi-Fi radio and go back to sleep */
        if (s_sleep_test_wifi_idle_sec >= SLEEP_TEST_WIFI_IDLE_S) {
            ESP_LOGI(TAG, "Sleep Test: No Wi-Fi clients for %us — shutting down Wi-Fi radio & entering Phase 2 deep sleep",
                     (unsigned)SLEEP_TEST_WIFI_IDLE_S);
            s_rtc_sleep_test_wifi_off = true;
            if (trip_started_for_test) {
                trip_logger_manual_end("sleep_test_phase1");
                vTaskDelay(pdMS_TO_TICKS(1000));
            }
            s_rtc_sleep_test_phase = SLEEP_TEST_PHASE2_SLEEPING;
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
    refresh_queue_stats_locked();
    xSemaphoreGive(s_queue_mutex);

    xTaskCreate(trip_sampler_task, "trip_sampler", 4096, NULL, 4, NULL);
    xTaskCreate(trip_push_task, "trip_push", 6144, NULL, 4, NULL);

    /* Advance Sleep & Wake-Up Test state machine if woken from deep or light sleep */
    esp_sleep_wakeup_cause_t wake = esp_sleep_get_wakeup_cause();
    s_sleep_test_woken_by_mpu = (wake == ESP_SLEEP_WAKEUP_EXT0) || s_rtc_light_sleep_mpu_wake;
    s_rtc_light_sleep_mpu_wake = false;
    if (s_rtc_sleep_test_phase == SLEEP_TEST_PHASE1_SLEEPING) {
        s_rtc_sleep_test_wakes++;
        s_rtc_sleep_test_phase = SLEEP_TEST_PHASE1_AWAKE_LOGGING;
        ESP_LOGI(TAG, "Sleep Test: Wake #1 detected (MPU EXT0=%s) — entering Phase 1 awake/logging",
                 s_sleep_test_woken_by_mpu ? "YES" : "NO");
        xTaskCreate(sleep_test_supervisor_task, "sleep_test", 4096, NULL, 4, NULL);
    } else if (s_rtc_sleep_test_phase == SLEEP_TEST_PHASE2_SLEEPING) {
        s_rtc_sleep_test_wakes++;
        s_rtc_sleep_test_phase = SLEEP_TEST_COMPLETED;
        ESP_LOGI(TAG, "Sleep Test: Wake #2 detected (MPU EXT0=%s) — TEST COMPLETED!",
                 s_sleep_test_woken_by_mpu ? "YES" : "NO");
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
    unlink(QUEUE_FILE_PATH);
    unlink(QUEUE_TMP_PATH);
    refresh_queue_stats_locked();
    xSemaphoreGive(s_queue_mutex);
    ESP_LOGI(TAG, "LittleFS trip queue cleared");
    return ESP_OK;
}

const char *trip_logger_sleep_test_phase_str(sleep_test_phase_t phase)
{
    switch (phase) {
    case SLEEP_TEST_IDLE:                 return "idle";
    case SLEEP_TEST_PHASE1_SLEEPING:      return "phase1_sleeping";
    case SLEEP_TEST_PHASE1_AWAKE_LOGGING: return "phase1_awake";
    case SLEEP_TEST_PHASE2_SLEEPING:      return "phase2_sleeping";
    case SLEEP_TEST_COMPLETED:            return "completed";
    default:                              return "unknown";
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

    s_rtc_sleep_test_phase = SLEEP_TEST_PHASE1_SLEEPING;
    s_rtc_sleep_test_wakes = 0;
    s_rtc_sleep_test_gps_fixed = false;
    s_rtc_sleep_test_wifi_off = false;
    s_sleep_test_wifi_idle_sec = 0;

    ESP_LOGI(TAG, "Sleep & Wake-Up Test STARTED: entering Phase 1 deep sleep in 800 ms...");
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
    out_status->wifi_idle_timeout_sec = SLEEP_TEST_WIFI_IDLE_S;
    out_status->ap_clients_connected = s_sleep_test_ap_clients;
    out_status->light_sleep_pulse = cfg.sleep_light_pulse;

    switch (out_status->phase) {
    case SLEEP_TEST_IDLE:
        strlcpy(out_status->status_note, "Ready to start 2-cycle deep sleep & MPU wake test.", sizeof(out_status->status_note));
        break;
    case SLEEP_TEST_PHASE1_SLEEPING:
        strlcpy(out_status->status_note, "Entering Phase 1 deep sleep (move MPU-6050 to wake)...", sizeof(out_status->status_note));
        break;
    case SLEEP_TEST_PHASE1_AWAKE_LOGGING:
        snprintf(out_status->status_note, sizeof(out_status->status_note),
                 "Wake #1 OK! GPS=%s. Disconnect Wi-Fi for %us to enter Phase 2 sleep.",
                 out_status->gps_fix_acquired ? "FIXED (logging)" : "acquiring",
                 (unsigned)SLEEP_TEST_WIFI_IDLE_S);
        break;
    case SLEEP_TEST_PHASE2_SLEEPING:
        strlcpy(out_status->status_note, "Entering Phase 2 deep sleep (move MPU-6050 to finish test)...", sizeof(out_status->status_note));
        break;
    case SLEEP_TEST_COMPLETED:
        strlcpy(out_status->status_note, "Test COMPLETE! Both MPU wake-up cycles & Wi-Fi idle sleep succeeded.", sizeof(out_status->status_note));
        break;
    }
}
