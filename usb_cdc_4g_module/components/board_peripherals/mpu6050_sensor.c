/*
 * GY-521 (MPU-6050) 6-Axis IMU Driver for ESP32-S3-SIM7670G-4G
 *
 * Adapted for ESP-IDF v5.5 (driver/i2c_master.h + RTC EXT0 deep sleep wake-on-motion).
 * Deep-sleep auto-trigger is implemented and ready, but INACTIVE by default
 * (s_auto_sleep_enabled = false).
 */

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "driver/gpio.h"
#include "driver/rtc_io.h"
#include "esp_attr.h"
#include "esp_log.h"
#include "esp_sleep.h"
#include "esp_timer.h"
#include "mpu6050_sensor.h"

static const char *TAG = "mpu6050";

/* MPU-6050 Registers */
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_MOT_THR         0x1F
#define REG_MOT_DUR         0x20
#define REG_INT_PIN_CFG     0x37
#define REG_INT_ENABLE      0x38
#define REG_INT_STATUS      0x3A
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_PWR_MGMT_2      0x6C
#define REG_WHO_AM_I        0x75

/* Scaling & fusion constants */
#define ACCEL_SCALE         16384.0f    /* +/-2g */
#define GYRO_SCALE          131.0f      /* +/-250 deg/s */
#define GRAVITY_MS2         9.80665f
#define DEG_TO_RAD_F        0.0174532925f
#define RAD_TO_DEG_F        57.2957795f
#define FILTER_ALPHA        0.98f
#define BASELINE_ALPHA      0.985f      /* ~1.3s low-pass time constant at 50 Hz to remove gravity + static accel bias */
#define LINEAR_DEADZONE     0.50f       /* m/s^2 (~0.05 g) deadzone for in_motion flag */

/* Default Wake-on-Motion tuning (inactive until auto_sleep_enabled is turned on) */
#define DEFAULT_MOT_THR     50          /* 50 * 2 mg = 100 mg (~0.98 m/s^2) — ignores light desk bumps */
#define DEFAULT_MOT_DUR     1           /* 1 cycle above threshold */
#define DEFAULT_IDLE_SEC    300         /* 5 minutes of stillness for car use */

/* Preserve gyro resting bias in RTC slow RAM across deep sleep */
RTC_DATA_ATTR static bool  s_rtc_gyro_valid = false;
RTC_DATA_ATTR static float s_gyro_off_x = 0.0f;
RTC_DATA_ATTR static float s_gyro_off_y = 0.0f;
RTC_DATA_ATTR static float s_gyro_off_z = 0.0f;

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_mpu_dev = NULL;
static SemaphoreHandle_t s_mutex = NULL;
static SemaphoreHandle_t s_i2c_mutex = NULL;

/* Runtime state */
static mpu6050_status_t s_status = {0};
static volatile bool s_auto_sleep_enabled = false;   /* Kept INACTIVE by default as requested */
static volatile uint32_t s_idle_timeout_sec = DEFAULT_IDLE_SEC;
static volatile uint8_t s_motion_threshold = DEFAULT_MOT_THR;
static volatile bool s_recal_requested = false;
static volatile bool s_sleep_paused = false;

static float s_roll = 0.0f, s_pitch = 0.0f;
static float s_base_ax = 0.0f, s_base_ay = 0.0f, s_base_az = 0.0f;
static bool  s_base_init = false;

/* --------------------------------------------------------------------------
 * Low-level I2C Helpers
 * -------------------------------------------------------------------------- */
static esp_err_t mpu_write_reg(uint8_t reg, uint8_t val)
{
    if (!s_mpu_dev) return ESP_ERR_INVALID_STATE;
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_mpu_dev, buf, sizeof(buf), 100);
}

static esp_err_t mpu_read_regs(uint8_t start_reg, uint8_t *out, size_t len)
{
    if (!s_mpu_dev) return ESP_ERR_INVALID_STATE;
    return i2c_master_transmit_receive(s_mpu_dev, &start_reg, 1, out, len, 100);
}

static uint8_t mpu_clear_interrupt_flag(void)
{
    uint8_t val = 0;
    mpu_read_regs(REG_INT_STATUS, &val, 1);
    return val;
}

static bool mpu_read_imu(float *ax, float *ay, float *az,
                         float *gx, float *gy, float *gz,
                         float *temp_c)
{
    uint8_t raw[14] = {0};
    if (mpu_read_regs(REG_ACCEL_XOUT_H, raw, sizeof(raw)) != ESP_OK) {
        return false;
    }

    int16_t raw_ax = (int16_t)((raw[0] << 8) | raw[1]);
    int16_t raw_ay = (int16_t)((raw[2] << 8) | raw[3]);
    int16_t raw_az = (int16_t)((raw[4] << 8) | raw[5]);
    int16_t raw_t  = (int16_t)((raw[6] << 8) | raw[7]);
    int16_t raw_gx = (int16_t)((raw[8] << 8) | raw[9]);
    int16_t raw_gy = (int16_t)((raw[10] << 8) | raw[11]);
    int16_t raw_gz = (int16_t)((raw[12] << 8) | raw[13]);

    *ax = ((float)raw_ax / ACCEL_SCALE) * GRAVITY_MS2;
    *ay = ((float)raw_ay / ACCEL_SCALE) * GRAVITY_MS2;
    *az = ((float)raw_az / ACCEL_SCALE) * GRAVITY_MS2;

    *gx = ((float)raw_gx / GYRO_SCALE) - s_gyro_off_x;
    *gy = ((float)raw_gy / GYRO_SCALE) - s_gyro_off_y;
    *gz = ((float)raw_gz / GYRO_SCALE) - s_gyro_off_z;

    if (temp_c) {
        *temp_c = ((float)raw_t / 340.0f) + 36.53f;
    }
    return true;
}

/* Switch MPU-6050 to full-power Gyro + Accel fusion mode */
static esp_err_t mpu_enter_active_mode(void)
{
    esp_err_t err = ESP_OK;
    err |= mpu_write_reg(REG_INT_ENABLE, 0x00);   /* Disable motion interrupt */
    err |= mpu_write_reg(REG_PWR_MGMT_1, 0x00);   /* Exit cycle/sleep, wake full chip */
    err |= mpu_write_reg(REG_PWR_MGMT_2, 0x00);   /* Enable all 3 accel + 3 gyro axes */
    err |= mpu_write_reg(REG_CONFIG,     0x04);   /* ~21 Hz DLPF */
    err |= mpu_write_reg(REG_GYRO_CONFIG, 0x00);  /* +/-250 deg/s */
    err |= mpu_write_reg(REG_ACCEL_CONFIG, 0x00); /* +/-2g, HPF off */
    mpu_clear_interrupt_flag();
    vTaskDelay(pdMS_TO_TICKS(40));                /* Gyro spin-up */
    return err;
}

static void mpu_calibrate_gyro_internal(int samples)
{
    float sum_gx = 0.0f, sum_gy = 0.0f, sum_gz = 0.0f;
    int valid = 0;

    /* Temporarily zero offsets while measuring raw resting bias */
    s_gyro_off_x = 0.0f;
    s_gyro_off_y = 0.0f;
    s_gyro_off_z = 0.0f;

    for (int i = 0; i < samples; i++) {
        float ax, ay, az, gx, gy, gz, tc;
        if (mpu_read_imu(&ax, &ay, &az, &gx, &gy, &gz, &tc)) {
            sum_gx += gx;
            sum_gy += gy;
            sum_gz += gz;
            valid++;
        }
        vTaskDelay(pdMS_TO_TICKS(3));
    }

    if (valid > 0) {
        s_gyro_off_x = sum_gx / (float)valid;
        s_gyro_off_y = sum_gy / (float)valid;
        s_gyro_off_z = sum_gz / (float)valid;
        s_rtc_gyro_valid = true;
        ESP_LOGI(TAG, "Gyro calibrated (%d samples): off=(%.2f, %.2f, %.2f) dps",
                 valid, s_gyro_off_x, s_gyro_off_y, s_gyro_off_z);
    }
}

static void mpu_reset_motion_state(void)
{
    float ax, ay, az, gx, gy, gz, tc;
    if (mpu_read_imu(&ax, &ay, &az, &gx, &gy, &gz, &tc)) {
        s_roll  = atan2f(ay, az);
        s_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));
        s_base_ax = ax;
        s_base_ay = ay;
        s_base_az = az;
        s_base_init = true;
    } else {
        s_roll = 0.0f;
        s_pitch = 0.0f;
        s_base_init = false;
    }
}

/* --------------------------------------------------------------------------
 * Deep-Sleep & Light-Sleep Wake-on-Motion
 * -------------------------------------------------------------------------- */
static bool mpu_arm_wom_and_power_down_modem(void)
{
    /* Pause 50 Hz sensor task and lock I2C so no concurrent reads collide with WoM setup */
    s_sleep_paused = true;
    if (s_i2c_mutex) {
        xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
    }

    /* Ensure SIM7670G VVBAT MOSFET (GPIO33) is LOW before arming MPU-6050 INT.
     * Note: callers (e.g. enter_lowest_power_deep_sleep) must call modem_manager_safe_power_off()
     * (AT+CPOF + 2.5s Toff) first so NOR flash is flushed cleanly before VVBAT is cut. */
    gpio_set_level(GPIO_NUM_33, 0);
    vTaskDelay(pdMS_TO_TICKS(100));

    /* Configure MPU-6050 Wake-on-Motion with proper 5 Hz High-Pass Filter settling:
     *   1. Wake accel at full rate (gyros in standby) and enable 5 Hz HPF.
     *   2. Wait 250 ms so the digital HPF settles out the 1g gravity step completely;
     *      without this settle delay, the very first sample after enabling HPF sees
     *      a ~1000 mg transient and immediately latches INT LOW, waking the ESP32!
     *   3. Clear INT_STATUS, arm MOT_INT, enter 5 Hz Low-Power Cycle Mode, wait one
     *      full cycle (250 ms), and clear INT_STATUS once more before sleeping. */
    bool ok = true;
    ok = ok && (mpu_write_reg(REG_INT_ENABLE, 0x00) == ESP_OK);                /* Disarm interrupts during setup */
    ok = ok && (mpu_write_reg(REG_PWR_MGMT_1, 0x00) == ESP_OK);                /* Wake full chip */
    vTaskDelay(pdMS_TO_TICKS(20));
    ok = ok && (mpu_write_reg(REG_PWR_MGMT_2, 0x07) == ESP_OK);                /* Accel ON, gyro X/Y/Z standby */
    ok = ok && (mpu_write_reg(REG_CONFIG,     0x01) == ESP_OK);                /* 184 Hz DLPF while HPF settles */
    ok = ok && (mpu_write_reg(REG_ACCEL_CONFIG, 0x01) == ESP_OK);              /* +/-2g + 5 Hz HPF (removes gravity) */
    vTaskDelay(pdMS_TO_TICKS(250));                                            /* Let 5 Hz HPF settle to ~0g */

    ok = ok && (mpu_write_reg(REG_MOT_THR,    s_motion_threshold) == ESP_OK);  /* Motion threshold */
    ok = ok && (mpu_write_reg(REG_MOT_DUR,    DEFAULT_MOT_DUR) == ESP_OK);     /* Consecutive samples above thr */
    ok = ok && (mpu_write_reg(REG_INT_PIN_CFG, 0xE0) == ESP_OK);               /* INT active LOW, open-drain, latched */
    if (ok) {
        mpu_clear_interrupt_flag();
    }
    ok = ok && (mpu_write_reg(REG_INT_ENABLE, 0x40) == ESP_OK);                /* Enable Motion Detection Interrupt */
    ok = ok && (mpu_write_reg(REG_PWR_MGMT_2, 0x47) == ESP_OK);                /* 5 Hz cycle freq + gyro standby */
    ok = ok && (mpu_write_reg(REG_PWR_MGMT_1, 0x28) == ESP_OK);                /* Cycle mode ON + temp sensor OFF */
    vTaskDelay(pdMS_TO_TICKS(250));                                            /* Discard first cycle-mode sample */
    if (ok) {
        mpu_clear_interrupt_flag();
    }

    if (s_i2c_mutex) {
        xSemaphoreGive(s_i2c_mutex);
    }

    if (!ok) {
        ESP_LOGE(TAG, "Failed to arm MPU-6050 Wake-on-Motion over I2C — aborting sleep to prevent bricking");
        s_sleep_paused = false;
        return false;
    }

    /* Configure RTC EXT0 wakeup on GPIO21 (active LOW when MPU-6050 detects motion) */
    rtc_gpio_init(MPU6050_INT_GPIO);
    rtc_gpio_set_direction(MPU6050_INT_GPIO, RTC_GPIO_MODE_INPUT_ONLY);
    rtc_gpio_pullup_en(MPU6050_INT_GPIO);
    rtc_gpio_pulldown_dis(MPU6050_INT_GPIO);
    ESP_LOGI(TAG, "MPU-6050 WoM armed (thr=%u, GPIO%d idle level=%d)",
             (unsigned)s_motion_threshold, MPU6050_INT_GPIO, rtc_gpio_get_level(MPU6050_INT_GPIO));
    esp_sleep_enable_ext0_wakeup(MPU6050_INT_GPIO, 0);
    return true;
}

void mpu6050_enter_deep_sleep_wom(void)
{
    ESP_LOGI(TAG, "Arming MPU-6050 Wake-on-Motion (thr=%u, INT=GPIO%d) and entering deep sleep...",
             (unsigned)s_motion_threshold, MPU6050_INT_GPIO);
    if (!mpu_arm_wom_and_power_down_modem()) {
        return;
    }
    esp_deep_sleep_start();
}

void mpu6050_enter_light_sleep_wom(bool (*pulse_cb)(void), uint32_t sleep_interval_ms)
{
    ESP_LOGI(TAG, "Arming MPU-6050 Wake-on-Motion (thr=%u, INT=GPIO%d) and entering Light Sleep (pulse every %ums)...",
             (unsigned)s_motion_threshold, MPU6050_INT_GPIO, (unsigned)sleep_interval_ms);
    if (!mpu_arm_wom_and_power_down_modem()) {
        return;
    }

    if (sleep_interval_ms < 500) sleep_interval_ms = 500;

    while (1) {
        /* Run the LED pulse (e.g. 1s fade-in + 1s fade-out to 33% orange) */
        if (pulse_cb && pulse_cb()) {
            break; /* Motion detected during pulse */
        }
        if (rtc_gpio_get_level(MPU6050_INT_GPIO) == 0) {
            break;
        }

        /* Sleep for the remaining interval (e.g., 5000 ms -> 2s pulse + 5s sleep = 7s cycle) */
        esp_sleep_enable_timer_wakeup((uint64_t)sleep_interval_ms * 1000ULL);
        esp_light_sleep_start();

        esp_sleep_wakeup_cause_t cause = esp_sleep_get_wakeup_cause();
        if (cause == ESP_SLEEP_WAKEUP_EXT0 || rtc_gpio_get_level(MPU6050_INT_GPIO) == 0) {
            break;
        }
    }

    esp_sleep_disable_wakeup_source(ESP_SLEEP_WAKEUP_TIMER);
    s_sleep_paused = false;
    ESP_LOGI(TAG, "MPU-6050 motion detected during Light Sleep — waking up!");
}

/* --------------------------------------------------------------------------
 * 50 Hz Sensor Fusion Task
 * -------------------------------------------------------------------------- */
static void mpu6050_task(void *arg)
{
    (void)arg;
    int64_t last_us = esp_timer_get_time();
    int64_t last_motion_us = last_us;

    while (1) {
        if (s_sleep_paused) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }

        if (s_recal_requested) {
            s_recal_requested = false;
            if (s_i2c_mutex) xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
            if (!s_sleep_paused) {
                mpu_calibrate_gyro_internal(200);
                mpu_reset_motion_state();
            }
            if (s_i2c_mutex) xSemaphoreGive(s_i2c_mutex);
            last_us = esp_timer_get_time();
            last_motion_us = last_us;
        }

        int64_t now_us = esp_timer_get_time();
        float dt = (float)(now_us - last_us) / 1000000.0f;
        last_us = now_us;

        if (dt > 0.0f && dt < 0.5f) {
            float ax, ay, az, gx, gy, gz, tc;
            bool read_ok = false;
            if (s_i2c_mutex) xSemaphoreTake(s_i2c_mutex, portMAX_DELAY);
            if (!s_sleep_paused) {
                read_ok = mpu_read_imu(&ax, &ay, &az, &gx, &gy, &gz, &tc);
            }
            if (s_i2c_mutex) xSemaphoreGive(s_i2c_mutex);
            if (read_ok) {
                float accel_roll  = atan2f(ay, az);
                float accel_pitch = atan2f(-ax, sqrtf(ay * ay + az * az));

                s_roll  = FILTER_ALPHA * (s_roll  + gx * DEG_TO_RAD_F * dt) + (1.0f - FILTER_ALPHA) * accel_roll;
                s_pitch = FILTER_ALPHA * (s_pitch + gy * DEG_TO_RAD_F * dt) + (1.0f - FILTER_ALPHA) * accel_pitch;

                /* Track gravity + per-chip static accelerometer offset with a slow low-pass baseline
                 * so uncalibrated MPU-6050 zero-g bias (typically 0.3-0.6 m/s^2) settles to 0 when stationary. */
                if (!s_base_init) {
                    s_base_ax = ax;
                    s_base_ay = ay;
                    s_base_az = az;
                    s_base_init = true;
                } else {
                    s_base_ax = BASELINE_ALPHA * s_base_ax + (1.0f - BASELINE_ALPHA) * ax;
                    s_base_ay = BASELINE_ALPHA * s_base_ay + (1.0f - BASELINE_ALPHA) * ay;
                    s_base_az = BASELINE_ALPHA * s_base_az + (1.0f - BASELINE_ALPHA) * az;
                }

                float lin_ax = ax - s_base_ax;
                float lin_ay = ay - s_base_ay;
                float lin_az = az - s_base_az;

                float lin_mag = sqrtf(lin_ax * lin_ax + lin_ay * lin_ay + lin_az * lin_az);
                bool moving = (lin_mag >= LINEAR_DEADZONE);
                if (moving) {
                    last_motion_us = now_us;
                }
                uint32_t still_sec = (uint32_t)((now_us - last_motion_us) / 1000000LL);

                xSemaphoreTake(s_mutex, portMAX_DELAY);
                s_status.present = true;
                s_status.calibrated = s_rtc_gyro_valid;
                s_status.in_motion = moving;
                s_status.auto_sleep_enabled = s_auto_sleep_enabled;
                s_status.idle_timeout_sec = s_idle_timeout_sec;
                s_status.motion_threshold = s_motion_threshold;
                s_status.roll_deg = s_roll * RAD_TO_DEG_F;
                s_status.pitch_deg = s_pitch * RAD_TO_DEG_F;
                s_status.ax_ms2 = ax;
                s_status.ay_ms2 = ay;
                s_status.az_ms2 = az;
                s_status.lin_ax_ms2 = lin_ax;
                s_status.lin_ay_ms2 = lin_ay;
                s_status.lin_az_ms2 = lin_az;
                s_status.linear_g = lin_mag / GRAVITY_MS2;
                s_status.gx_dps = gx;
                s_status.gy_dps = gy;
                s_status.gz_dps = gz;
                s_status.temp_c = tc;
                s_status.still_sec = still_sec;
                s_status.sample_count++;
                xSemaphoreGive(s_mutex);

                /* Auto deep-sleep hook: ONLY executes if explicitly enabled (false by default) */
                if (s_auto_sleep_enabled && still_sec >= s_idle_timeout_sec) {
                    mpu6050_enter_deep_sleep_wom();
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(20)); /* 50 Hz */
    }
}

/* --------------------------------------------------------------------------
 * Public API
 * -------------------------------------------------------------------------- */
esp_err_t mpu6050_init(void)
{
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
    }
    if (!s_i2c_mutex) {
        s_i2c_mutex = xSemaphoreCreateMutex();
    }
    if (!s_mutex || !s_i2c_mutex) {
        return ESP_ERR_NO_MEM;
    }

    esp_sleep_wakeup_cause_t wake_cause = esp_sleep_get_wakeup_cause();
    s_status.woken_by_motion = (wake_cause == ESP_SLEEP_WAKEUP_EXT0);
    s_status.auto_sleep_enabled = s_auto_sleep_enabled;
    s_status.idle_timeout_sec = s_idle_timeout_sec;
    s_status.motion_threshold = s_motion_threshold;

    if (s_status.woken_by_motion) {
        ESP_LOGI(TAG, "Woken from deep sleep by MPU-6050 motion interrupt (GPIO%d)!", MPU6050_INT_GPIO);
    }

    /* Configure INT pin as input with pull-up */
    gpio_config_t int_cfg = {
        .pin_bit_mask = BIT64(MPU6050_INT_GPIO),
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    gpio_config(&int_cfg);

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = MPU6050_I2C_PORT,
        .sda_io_num = MPU6050_I2C_SDA_GPIO,
        .scl_io_num = MPU6050_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "I2C1 init failed (%s) — MPU-6050 unavailable", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_I2C_ADDR,
        .scl_speed_hz = 100000,
    };
    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_mpu_dev);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "MPU-6050 device add failed (%s)", esp_err_to_name(err));
        return err;
    }

    uint8_t who_am_i = 0;
    if (mpu_read_regs(REG_WHO_AM_I, &who_am_i, 1) != ESP_OK) {
        ESP_LOGW(TAG, "MPU-6050 not detected on I2C1 (SDA=GPIO%d, SCL=GPIO%d, addr=0x%02X)",
                 MPU6050_I2C_SDA_GPIO, MPU6050_I2C_SCL_GPIO, MPU6050_I2C_ADDR);
        s_status.present = false;
        return ESP_OK;
    }

    ESP_LOGI(TAG, "MPU-6050 detected (WHO_AM_I=0x%02X) on I2C1 (SDA=GPIO%d, SCL=GPIO%d, INT=GPIO%d)",
             who_am_i, MPU6050_I2C_SDA_GPIO, MPU6050_I2C_SCL_GPIO, MPU6050_INT_GPIO);

    mpu_enter_active_mode();
    if (!s_rtc_gyro_valid) {
        /* Quick resting bias calibration on cold boot (~450 ms) */
        mpu_calibrate_gyro_internal(150);
    }
    mpu_reset_motion_state();

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_status.present = true;
    s_status.calibrated = s_rtc_gyro_valid;
    xSemaphoreGive(s_mutex);

    xTaskCreate(mpu6050_task, "mpu6050_task", 3072, NULL, 4, NULL);
    return ESP_OK;
}

void mpu6050_get_status(mpu6050_status_t *out_status)
{
    if (!out_status) return;
    if (!s_mutex) {
        memset(out_status, 0, sizeof(*out_status));
        return;
    }
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out_status = s_status;
    xSemaphoreGive(s_mutex);
}

esp_err_t mpu6050_calibrate(void)
{
    if (!s_status.present) {
        return ESP_ERR_NOT_FOUND;
    }
    s_recal_requested = true;
    return ESP_OK;
}

void mpu6050_set_sleep_config(bool enable_auto_sleep, uint32_t idle_timeout_sec, uint8_t motion_threshold)
{
    if (idle_timeout_sec < 5) idle_timeout_sec = 5;
    if (motion_threshold < 1) motion_threshold = 1;
    s_auto_sleep_enabled = enable_auto_sleep;
    s_idle_timeout_sec = idle_timeout_sec;
    s_motion_threshold = motion_threshold;
}
