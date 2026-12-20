/*
 * Trip & Telemetry Logger (LittleFS Queue + HTTP/HTTPS Periodic Push)
 *
 * Detects vehicle trips on-device using MPU-6050 linear acceleration and GNSS speed,
 * logs incremental aggregated MPU + GPS + Battery records to LittleFS (/spiffs/trips/),
 * and periodically pushes batched JSON payloads to a configurable HTTP/HTTPS endpoint.
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    DEVICE_MODE_WIFI_AP = 0,        /* Default: always-on 4G Wi-Fi AP, no auto trip logging/uploads/sleep */
    DEVICE_MODE_CAR_TRACKER = 1,    /* Wake on MPU motion -> log trip -> upload on stop -> parked sleep */
} device_mode_t;

typedef enum {
    TRIP_STATE_IDLE = 0,
    TRIP_STATE_ACTIVE = 1,
} trip_state_t;

typedef struct {
    device_mode_t device_mode;      /* Overarching operating mode (default DEVICE_MODE_WIFI_AP) */
    bool enabled;                   /* Master enable for automatic logging & upload on trip end */
    char endpoint_url[192];         /* Remote HTTP or HTTPS ingest URL */
    char api_key[64];               /* Optional X-API-Key header */
    char device_id[32];             /* Unique tracker identifier */
    uint32_t log_interval_sec;      /* Aggregation & LittleFS log interval (2..300 s) */
    uint32_t trip_timeout_sec;      /* Stillness timeout to finalize a trip (30..7200 s, default 900 = 15m; GPS when locked, gyro+accel when not) */
    uint32_t gps_drift_radius_m;    /* Ignore GPS wander within this radius while stationary (10..200 m, default 35) */
    float motion_g_threshold;       /* Linear-G threshold to start/keep trip active (0.05..2.0 g) */
    bool tls_skip_verify;           /* Allow self-signed HTTPS certificates */
    bool sleep_light_pulse;         /* true = Light Sleep (10s) + 33% orange LED pulse; false = Deep Sleep (LED off) */
} trip_logger_config_t;

typedef enum {
    SLEEP_TEST_IDLE = 0,
    SLEEP_TEST_SLEEPING = 1,
    SLEEP_TEST_AWAKE = 2,
} sleep_test_phase_t;

typedef struct {
    sleep_test_phase_t phase;
    uint32_t wake_count;
    bool woken_by_mpu;
    bool gps_fix_acquired;
    bool wifi_off_triggered;
    uint32_t wifi_idle_sec;         /* Seconds with no movement AND no Wi-Fi clients */
    uint32_t wifi_idle_timeout_sec; /* 40s timeout before returning to sleep */
    int ap_clients_connected;
    bool light_sleep_pulse;
    char status_note[96];
} sleep_test_status_t;

typedef struct {
    char trip_id[48];
    trip_state_t state;
    uint32_t duration_sec;
    uint32_t still_sec;
    uint32_t point_count;
    double distance_km;
    float max_speed_kmh;
    float peak_g;
    float max_pitch_deg;
    float max_roll_deg;
    bool has_start_fix;
    double start_lat;
    double start_lon;
    bool has_end_fix;
    double end_lat;
    double end_lon;
    char started_utc[32];
} trip_summary_t;

typedef struct {
    trip_state_t state;
    trip_summary_t active_trip;
    uint32_t total_trips_completed;
    uint32_t queued_records;
    uint32_t queue_bytes;
    uint32_t total_pushed_records;
    uint32_t push_success_count;
    uint32_t push_fail_count;
    int last_http_status;
    uint32_t last_push_uptime_sec;
    char last_push_error[96];
} trip_logger_status_t;

/**
 * @brief Initialize trip logger (loads NVS config, inspects LittleFS queue, starts background tasks).
 *        Must be called AFTER LittleFS is mounted (i.e. after modem_http_init()).
 */
esp_err_t trip_logger_init(void);

/**
 * @brief Get or set the overarching device operating mode (persisted in NVS).
 */
device_mode_t trip_logger_get_device_mode(void);
esp_err_t trip_logger_set_device_mode(device_mode_t mode);
const char *trip_logger_device_mode_str(device_mode_t mode);

/**
 * @brief Get current trip logger configuration.
 */
void trip_logger_get_config(trip_logger_config_t *out_cfg);

/**
 * @brief Save and apply new trip logger configuration (persisted in NVS).
 */
esp_err_t trip_logger_set_config(const trip_logger_config_t *cfg);

/**
 * @brief Get thread-safe snapshot of trip logger state, active trip summary, and queue/push metrics.
 */
void trip_logger_get_status(trip_logger_status_t *out_status);

/**
 * @brief Manually start a trip (useful for testing or forced recording).
 */
esp_err_t trip_logger_manual_start(void);

/**
 * @brief Manually finalize the current active trip and enqueue its trip_end summary.
 */
esp_err_t trip_logger_manual_end(const char *reason);

/**
 * @brief Trigger an immediate HTTP/HTTPS push of queued LittleFS records.
 */
esp_err_t trip_logger_push_now(void);

/**
 * @brief Delete all queued unsent records from LittleFS.
 */
esp_err_t trip_logger_clear_queue(void);

const char *trip_logger_state_str(trip_state_t state);

/**
 * @brief Start the Deep Sleep & MPU Wake-Up test (enters sleep with GPIO33 LOW; wakes on motion,
 *        starts radio + GPS, and returns to sleep after 40s with no motion and no Wi-Fi clients).
 */
esp_err_t trip_logger_sleep_test_start(void);

/**
 * @brief Reset/cancel the sleep & wake-up test back to IDLE.
 */
esp_err_t trip_logger_sleep_test_reset(void);

/**
 * @brief Set parked sleep mode (true = Light Sleep (10s) + 33% orange LED pulse, false = Deep Sleep LED off).
 */
esp_err_t trip_logger_sleep_test_set_mode(bool light_sleep_pulse);

/**
 * @brief Get current sleep & wake-up test status (persisted across deep sleep in RTC RAM).
 */
void trip_logger_sleep_test_get_status(sleep_test_status_t *out_status);

const char *trip_logger_sleep_test_phase_str(sleep_test_phase_t phase);

#ifdef __cplusplus
}
#endif
