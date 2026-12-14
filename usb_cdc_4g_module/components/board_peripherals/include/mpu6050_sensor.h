/*
 * GY-521 (MPU-6050) 6-Axis IMU Driver with Complementary Filter & Deep-Sleep Wake-on-Motion
 *
 * Wiring on Waveshare ESP32-S3-SIM7670G-4G (Header P2 — all free, zero conflicts):
 *  - VCC -> 3V3 (Header P3 pin 1/2)
 *  - GND -> GND (Header P2 pin 1/19)
 *  - SDA -> GPIO1  (Header P2 pin 10)  [I2C_NUM_1]
 *  - SCL -> GPIO42 (Header P2 pin 9)   [I2C_NUM_1]
 *  - INT -> GPIO21 (Header P2 pin 11)  [RTC GPIO — EXT0 deep-sleep wake]
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MPU6050_I2C_PORT        I2C_NUM_1
#define MPU6050_I2C_SDA_GPIO    1
#define MPU6050_I2C_SCL_GPIO    42
#define MPU6050_INT_GPIO        21
#define MPU6050_I2C_ADDR        0x68

typedef struct {
    bool present;
    bool calibrated;
    bool in_motion;
    bool woken_by_motion;
    bool auto_sleep_enabled;     /* Inactive (false) by default */
    uint32_t idle_timeout_sec;
    uint8_t motion_threshold;    /* 1 LSB = 2 mg (default 20 = 40 mg) */

    /* Orientation (degrees) */
    float roll_deg;
    float pitch_deg;

    /* Raw acceleration including gravity (m/s^2) */
    float ax_ms2;
    float ay_ms2;
    float az_ms2;

    /* Gravity-compensated linear acceleration (m/s^2) & total linear G */
    float lin_ax_ms2;
    float lin_ay_ms2;
    float lin_az_ms2;
    float linear_g;

    /* Gyroscope angular rates (deg/s) */
    float gx_dps;
    float gy_dps;
    float gz_dps;

    /* Die temperature (C) & stillness timer */
    float temp_c;
    uint32_t still_sec;
    uint32_t sample_count;
} mpu6050_status_t;

/**
 * @brief Initialize I2C_NUM_1 (SDA=GPIO1, SCL=GPIO42, INT=GPIO21), detect MPU-6050,
 *        calibrate gyro if cold boot, and start 50 Hz sensor fusion task.
 */
esp_err_t mpu6050_init(void);

/**
 * @brief Get thread-safe snapshot of latest IMU telemetry.
 */
void mpu6050_get_status(mpu6050_status_t *out_status);

/**
 * @brief Recalibrate gyroscope resting bias and reset orientation (keep vehicle parked).
 */
esp_err_t mpu6050_calibrate(void);

/**
 * @brief Configure automatic deep-sleep wake-on-motion parameters.
 *        NOTE: auto_sleep_enabled defaults to false (inactive).
 */
void mpu6050_set_sleep_config(bool enable_auto_sleep, uint32_t idle_timeout_sec, uint8_t motion_threshold);

/**
 * @brief Arm MPU-6050 Low-Power Wake-on-Motion interrupt (INT=GPIO21 active LOW),
 *        power down the 4G modem (GPIO33 LOW), and enter ESP32-S3 deep sleep.
 *        Not called automatically while auto_sleep_enabled == false.
 */
void mpu6050_enter_deep_sleep_wom(void);

/**
 * @brief Arm MPU-6050 Low-Power Wake-on-Motion interrupt (INT=GPIO21 active LOW),
 *        power down the 4G modem (GPIO33 LOW), and loop in ESP32-S3 Light Sleep,
 *        waking every sleep_interval_ms to invoke pulse_cb() (if non-NULL).
 *        Returns immediately when MPU-6050 pulls GPIO21 LOW (motion detected).
 *        pulse_cb() may return true to indicate motion was detected during the pulse.
 */
void mpu6050_enter_light_sleep_wom(bool (*pulse_cb)(void), uint32_t sleep_interval_ms);

#ifdef __cplusplus
}
#endif
