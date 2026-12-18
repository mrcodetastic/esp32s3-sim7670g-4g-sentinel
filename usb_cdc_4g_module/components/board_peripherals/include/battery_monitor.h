/*
 * MAX17048G+T10 Battery Fuel Gauge Driver (I2C)
 *
 * Hardware (Waveshare ESP32-S3-SIM7670G-4G):
 *  - IC: MAX17048G+T10 (U10), 7-bit I2C address 0x36
 *  - SDA: GPIO3, SCL: GPIO2
 *  - Registers:
 *      0x02 VCELL   : 16-bit unsigned, 78.125 uV / LSB
 *      0x04 SOC     : 16-bit unsigned, 1/256 % / LSB
 *      0x06 MODE    : 16-bit, bit 12 = HibStat
 *      0x08 VERSION : 16-bit IC production version
 *      0x16 CRATE   : 16-bit signed (two's complement), 0.208 %/hr / LSB
 *      0x1A STATUS  : 16-bit, upper byte = alert/reset flags (RI, VH, VL, VR, HD, SC)
 *
 * Power-path note (Waveshare schematic):
 *  - U10 (MAX17048) CELL/VDD are tied to VBAT, not B+.
 *  - When USB is plugged in, U8 (SY8105IADC) regulates VBAT to ~4.267V while
 *    Q5/Q6/Q8 isolate the 18650 (B+) from VBAT. Voltage >= 4.23V therefore
 *    indicates external USB power rather than an actual 18650 reading.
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
    BATTERY_STATE_USB_POWER,
} battery_charge_state_t;

typedef struct {
    bool present;
    bool usb_power;
    float voltage_v;
    float percent;
    float crate_pct_per_hr;
    battery_charge_state_t state;
    uint16_t ic_version;
    uint8_t status_flags;
    bool hibernating;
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
