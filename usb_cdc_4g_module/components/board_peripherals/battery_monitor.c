/*
 * MAX17048G+T10 Battery Fuel Gauge Driver (ESP-IDF v5.5 i2c_master)
 */

#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "battery_monitor.h"

static const char *TAG = "battery_mon";

#define BAT_I2C_PORT        I2C_NUM_0
#define BAT_I2C_SDA_GPIO    3
#define BAT_I2C_SCL_GPIO    2
#define BAT_I2C_FREQ_HZ     100000
#define MAX17048_ADDR       0x36

#define MAX17048_REG_VCELL      0x02
#define MAX17048_REG_SOC        0x04
#define MAX17048_REG_MODE       0x06
#define MAX17048_REG_VERSION    0x08
#define MAX17048_REG_CRATE      0x16
#define MAX17048_REG_STATUS     0x1A

#define MAX17048_MODE_HIBSTAT   (1U << 12)

/* U8 (SY8105IADC) drives VBAT to ~4.267V on USB; a real 18650 tops out at 4.20V */
#define MAX17048_USB_POWER_V    4.23f

#define BAT_CACHE_TTL_MS        1500

static i2c_master_bus_handle_t s_i2c_bus = NULL;
static i2c_master_dev_handle_t s_max17048 = NULL;
static SemaphoreHandle_t s_mutex = NULL;
static battery_status_t s_cached = {0};
static int64_t s_last_poll_ms = -100000;

static esp_err_t max17048_read_u16(uint8_t reg, uint16_t *out_val)
{
    if (!s_max17048 || !out_val) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t rx[2] = {0};
    esp_err_t err = i2c_master_transmit_receive(s_max17048, &reg, 1, rx, 2, 100);
    if (err != ESP_OK) {
        return err;
    }
    *out_val = (uint16_t)(((uint16_t)rx[0] << 8) | rx[1]);
    return ESP_OK;
}

static void poll_max17048_locked(void)
{
    uint16_t vcell_raw = 0;
    uint16_t soc_raw = 0;
    uint16_t crate_raw = 0;
    uint16_t mode_raw = 0;
    uint16_t status_raw = 0;

    esp_err_t err_v = max17048_read_u16(MAX17048_REG_VCELL, &vcell_raw);
    esp_err_t err_s = max17048_read_u16(MAX17048_REG_SOC, &soc_raw);
    esp_err_t err_c = max17048_read_u16(MAX17048_REG_CRATE, &crate_raw);

    if (err_v != ESP_OK || err_s != ESP_OK) {
        s_cached.present = false;
        s_cached.usb_power = false;
        s_cached.voltage_v = 0.0f;
        s_cached.percent = 0.0f;
        s_cached.crate_pct_per_hr = 0.0f;
        s_cached.status_flags = 0;
        s_cached.hibernating = false;
        s_cached.state = BATTERY_STATE_UNAVAILABLE;
        return;
    }

    if (s_cached.ic_version == 0) {
        uint16_t ver_raw = 0;
        if (max17048_read_u16(MAX17048_REG_VERSION, &ver_raw) == ESP_OK) {
            s_cached.ic_version = ver_raw;
        }
    }

    if (max17048_read_u16(MAX17048_REG_MODE, &mode_raw) == ESP_OK) {
        s_cached.hibernating = (mode_raw & MAX17048_MODE_HIBSTAT) != 0;
    }
    if (max17048_read_u16(MAX17048_REG_STATUS, &status_raw) == ESP_OK) {
        /* Upper byte contains RI(0), VH(1), VL(2), VR(3), HD(4), SC(5) */
        s_cached.status_flags = (uint8_t)((status_raw >> 8) & 0x3F);
    }

    float volts = (float)vcell_raw * 78.125f / 1000000.0f;
    float pct = (float)soc_raw / 256.0f;
    if (pct < 0.0f) pct = 0.0f;
    if (pct > 100.0f) pct = 100.0f;

    float crate = 0.0f;
    if (err_c == ESP_OK) {
        /* MAX17048 CRATE is signed two's-complement 16-bit, 0.208 %/hr per LSB */
        int16_t crate_signed = (int16_t)crate_raw;
        crate = (float)crate_signed * 0.208f;
    }

    bool usb_pwr = (volts >= MAX17048_USB_POWER_V);

    s_cached.present = true;
    s_cached.usb_power = usb_pwr;
    s_cached.voltage_v = volts;
    s_cached.percent = pct;
    s_cached.crate_pct_per_hr = crate;
    s_cached.last_read_uptime_sec = (uint32_t)(esp_timer_get_time() / 1000000ULL);

    if (usb_pwr) {
        s_cached.state = BATTERY_STATE_USB_POWER;
    } else if (pct >= 99.0f && crate >= -0.25f && crate <= 0.5f) {
        s_cached.state = BATTERY_STATE_FULL;
    } else if (crate > 0.3f) {
        s_cached.state = BATTERY_STATE_CHARGING;
    } else if (crate < -0.3f) {
        s_cached.state = BATTERY_STATE_DISCHARGING;
    } else {
        s_cached.state = BATTERY_STATE_IDLE;
    }
}

esp_err_t battery_monitor_init(void)
{
    if (s_mutex == NULL) {
        s_mutex = xSemaphoreCreateMutex();
    }

    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = BAT_I2C_PORT,
        .sda_io_num = BAT_I2C_SDA_GPIO,
        .scl_io_num = BAT_I2C_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };

    esp_err_t err = i2c_new_master_bus(&bus_cfg, &s_i2c_bus);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "I2C bus init failed (%s) — battery telemetry unavailable", esp_err_to_name(err));
        return err;
    }

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MAX17048_ADDR,
        .scl_speed_hz = BAT_I2C_FREQ_HZ,
    };

    err = i2c_master_bus_add_device(s_i2c_bus, &dev_cfg, &s_max17048);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "MAX17048 device add failed (%s)", esp_err_to_name(err));
        return err;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    poll_max17048_locked();
    s_last_poll_ms = esp_timer_get_time() / 1000LL;
    bool present = s_cached.present;
    float v = s_cached.voltage_v;
    float p = s_cached.percent;
    float c = s_cached.crate_pct_per_hr;
    uint16_t ver = s_cached.ic_version;
    battery_charge_state_t st = s_cached.state;
    xSemaphoreGive(s_mutex);

    if (present) {
        ESP_LOGI(TAG, "MAX17048 (ver 0x%04X) detected on I2C(SDA=%d,SCL=%d): %.3fV, %.1f%%, rate=%.2f%%/hr, state=%s",
                 ver, BAT_I2C_SDA_GPIO, BAT_I2C_SCL_GPIO, v, p, c, battery_monitor_state_str(st));
    } else {
        ESP_LOGW(TAG, "MAX17048 not responding on 0x%02X (battery may be disconnected)", MAX17048_ADDR);
    }
    return ESP_OK;
}

void battery_monitor_get_status(battery_status_t *out_status)
{
    if (!out_status) {
        return;
    }
    if (!s_mutex) {
        memset(out_status, 0, sizeof(*out_status));
        out_status->state = BATTERY_STATE_UNAVAILABLE;
        return;
    }

    xSemaphoreTake(s_mutex, portMAX_DELAY);
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    if (s_max17048 && (now_ms - s_last_poll_ms) >= BAT_CACHE_TTL_MS) {
        poll_max17048_locked();
        s_last_poll_ms = now_ms;
    }
    *out_status = s_cached;
    xSemaphoreGive(s_mutex);
}

const char *battery_monitor_state_str(battery_charge_state_t state)
{
    switch (state) {
        case BATTERY_STATE_CHARGING:    return "charging";
        case BATTERY_STATE_DISCHARGING: return "discharging";
        case BATTERY_STATE_FULL:        return "full";
        case BATTERY_STATE_IDLE:        return "idle";
        case BATTERY_STATE_USB_POWER:   return "usb_power";
        default:                        return "unavailable";
    }
}
