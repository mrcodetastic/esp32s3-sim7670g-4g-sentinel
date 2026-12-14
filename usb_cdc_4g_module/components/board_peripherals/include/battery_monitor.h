/*
 * MAX17048G+T10 Battery Fuel Gauge Driver (I2C)
 *
 * Hardware (Waveshare ESP32-S3-SIM7670G-4G):
 *  - IC: MAX17048G+T10 (U10), 7-bit I2C address 0x36
 *  - SDA: GPIO3, SCL: GPIO2
 *  - Registers:
 *      0x02 VCELL : 16-bit unsigned, 78.125 uV / LSB
 *      0x04 SOC   : 16-bit unsigned, 1/256 % / LSB
 *      0x16 CRATE : 16-bit signed (two's complement), 0.208 %/hr / LSB
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BATTERY_STATE_UNAVAILABLE = 0,
    BATTERY_STATE_IDLE,
    BATTERY_STATE_CHARGING,
    BATTERY_STATE_DISCHARGING,
    BATTERY_STATE_FULL,
} battery_charge_state_t;

typedef struct {
    bool present;
    float voltage_v;
    float percent;
    float crate_pct_per_hr;
    battery_charge_state_t state;
    uint32_t last_read_uptime_sec;
} battery_status_t;

/**
 * @brief Initialize I2C master bus (GPIO3 SDA, GPIO2 SCL) and MAX17048 device.
 */
esp_err_t battery_monitor_init(void);

/**
 * @brief Read current battery status (thread-safe, cached with 1.5s refresh).
 */
void battery_monitor_get_status(battery_status_t *out_status);

/**
 * @brief Convert battery_charge_state_t to human/JSON string.
 */
const char *battery_monitor_state_str(battery_charge_state_t state);

#ifdef __cplusplus
}
#endif
