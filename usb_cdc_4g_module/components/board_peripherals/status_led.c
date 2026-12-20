/*
 * Onboard WS2812B RGB Status LED Driver (GPIO38 via ESP-IDF v5.5 RMT TX)
 */

#include <math.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "driver/rmt_tx.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "status_led.h"

static const char *TAG = "status_led";

#define WS2812_GPIO             38
#define WS2812_RMT_RES_HZ       10000000 /* 10 MHz -> 100 ns per tick */
#define LED_FRAME_MS            33       /* ~30 FPS */

static rmt_channel_handle_t s_led_chan = NULL;
static rmt_encoder_handle_t s_bytes_encoder = NULL;
static SemaphoreHandle_t s_mutex = NULL;
static SemaphoreHandle_t s_rmt_mutex = NULL;
static uint8_t s_tx_rgb[3] = {0};

static status_led_info_t s_info = {
    .enabled = true,
    .manual_override = false,
    .brightness = 30,
    .state = STATUS_LED_DISCONNECTED,
    .r = 128,
    .g = 0,
    .b = 0,
};

static uint8_t s_manual_r = 0, s_manual_g = 180, s_manual_b = 255;

static int64_t s_flash_until_ms = 0;
static uint8_t s_flash_r = 0, s_flash_g = 0, s_flash_b = 0;
static volatile bool s_paused = false;

static void ws2812_write_rgb_locked(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_led_chan || !s_bytes_encoder) {
        return;
    }
    /* Onboard LED wire order is RGB (static buffer outlives any RMT wait timeout) */
    s_tx_rgb[0] = r;
    s_tx_rgb[1] = g;
    s_tx_rgb[2] = b;
    rmt_transmit_config_t tx_cfg = {
        .loop_count = 0,
        .flags.eot_level = 0,
    };
    if (rmt_transmit(s_led_chan, s_bytes_encoder, s_tx_rgb, sizeof(s_tx_rgb), &tx_cfg) == ESP_OK) {
        rmt_tx_wait_all_done(s_led_chan, 50);
    }
}

static void ws2812_write_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_rmt_mutex) {
        return;
    }
    xSemaphoreTake(s_rmt_mutex, portMAX_DELAY);
    ws2812_write_rgb_locked(r, g, b);
    xSemaphoreGive(s_rmt_mutex);
}

static void state_base_color(status_led_state_t st, uint8_t *r, uint8_t *g, uint8_t *b)
{
    switch (st) {
        case STATUS_LED_4G_RNDIS_AND_GPS:
            *r = 0;   *g = 0;   *b = 128; /* Blue pulse: 4G + RNDIS + GNSS */
            break;
        case STATUS_LED_GPS_RADIO_SLEEP:
            *r = 128; *g = 0;   *b = 128; /* Purple pulse: GNSS lock, 4G radio asleep by design */
            break;
        case STATUS_LED_4G_AND_GPS:
            *r = 0;   *g = 128; *b = 0;   /* Green pulse: 4G (AT) + GNSS */
            break;
        case STATUS_LED_4G_NO_GPS:
            *r = 128; *g = 128; *b = 0;   /* Amber pulse: 4G connected, no GNSS */
            break;
        case STATUS_LED_MANUAL:
            *r = s_manual_r; *g = s_manual_g; *b = s_manual_b;
            break;
        case STATUS_LED_CONNECTING:
        case STATUS_LED_ERROR:
        case STATUS_LED_DISCONNECTED:
        default:
            *r = 128; *g = 0;   *b = 0;   /* Red pulse: booting or no 4G */
            break;
    }
}

static void status_led_task(void *arg)
{
    (void)arg;
    const uint32_t pulse_cycle_ms = 10000;
    const uint32_t pulse_on_ms = 1000;

    while (1) {
        if (s_paused) {
            vTaskDelay(pdMS_TO_TICKS(50));
            continue;
        }
        int64_t now_ms = esp_timer_get_time() / 1000LL;
        uint8_t out_r = 0, out_g = 0, out_b = 0;

        xSemaphoreTake(s_mutex, portMAX_DELAY);
        bool enabled = s_info.enabled;
        uint8_t brightness = s_info.brightness;
        bool manual = s_info.manual_override;
        status_led_state_t st = manual ? STATUS_LED_MANUAL : s_info.state;

        bool flashing = (now_ms < s_flash_until_ms);
        uint8_t fr = s_flash_r, fg = s_flash_g, fb = s_flash_b;

        uint8_t br = 0, bg = 0, bb = 0;
        state_base_color(st, &br, &bg, &bb);
        s_info.r = br;
        s_info.g = bg;
        s_info.b = bb;
        xSemaphoreGive(s_mutex);

        if (enabled && brightness > 0) {
            float scale = (float)brightness / 100.0f;
            if (flashing) {
                out_r = (uint8_t)((float)fr * scale);
                out_g = (uint8_t)((float)fg * scale);
                out_b = (uint8_t)((float)fb * scale);
            } else {
                /* 1-second smooth pulse every 10 seconds; off for the remaining 9 seconds */
                uint32_t cycle_pos_ms = (uint32_t)(now_ms % pulse_cycle_ms);
                float wave = 0.0f;
                if (cycle_pos_ms < pulse_on_ms) {
                    float t = (float)cycle_pos_ms / (float)pulse_on_ms;
                    wave = 0.5f * (1.0f - cosf(6.2831853f * t));
                }
                float k = scale * wave;
                out_r = (uint8_t)((float)br * k);
                out_g = (uint8_t)((float)bg * k);
                out_b = (uint8_t)((float)bb * k);
            }
        }

        if (s_rmt_mutex) {
            xSemaphoreTake(s_rmt_mutex, portMAX_DELAY);
            if (!s_paused) {
                ws2812_write_rgb_locked(out_r, out_g, out_b);
            }
            xSemaphoreGive(s_rmt_mutex);
        }
        vTaskDelay(pdMS_TO_TICKS(LED_FRAME_MS));
    }
}

esp_err_t status_led_init(void)
{
    if (!s_mutex) {
        s_mutex = xSemaphoreCreateMutex();
    }
    if (!s_rmt_mutex) {
        s_rmt_mutex = xSemaphoreCreateMutex();
    }
    if (!s_mutex || !s_rmt_mutex) {
        return ESP_ERR_NO_MEM;
    }

    rmt_tx_channel_config_t tx_cfg = {
        .gpio_num = WS2812_GPIO,
        .clk_src = RMT_CLK_SRC_DEFAULT,
        .resolution_hz = WS2812_RMT_RES_HZ,
        .mem_block_symbols = 64,
        .trans_queue_depth = 4,
    };
    esp_err_t err = rmt_new_tx_channel(&tx_cfg, &s_led_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT TX channel init failed: %s", esp_err_to_name(err));
        return err;
    }

    /* WS2812B timing at 10 MHz (100 ns/tick):
     *   0-bit: 300 ns HIGH (3 ticks), 900 ns LOW (9 ticks)
     *   1-bit: 900 ns HIGH (9 ticks), 300 ns LOW (3 ticks)
     */
    rmt_bytes_encoder_config_t enc_cfg = {
        .bit0 = { .level0 = 1, .duration0 = 3, .level1 = 0, .duration1 = 9 },
        .bit1 = { .level0 = 1, .duration0 = 9, .level1 = 0, .duration1 = 3 },
        .flags.msb_first = 1,
    };
    err = rmt_new_bytes_encoder(&enc_cfg, &s_bytes_encoder);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT bytes encoder init failed: %s", esp_err_to_name(err));
        return err;
    }

    err = rmt_enable(s_led_chan);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "RMT enable failed: %s", esp_err_to_name(err));
        return err;
    }

    xTaskCreate(status_led_task, "status_led", 2560, NULL, 3, NULL);
    ESP_LOGI(TAG, "WS2812B status LED initialized on GPIO%d", WS2812_GPIO);
    return ESP_OK;
}

void status_led_set_state(status_led_state_t state)
{
    if (!s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_info.state = state;
    xSemaphoreGive(s_mutex);
}

void status_led_flash(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms)
{
    if (!s_mutex) return;
    int64_t now_ms = esp_timer_get_time() / 1000LL;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_flash_r = r;
    s_flash_g = g;
    s_flash_b = b;
    s_flash_until_ms = now_ms + (int64_t)duration_ms;
    xSemaphoreGive(s_mutex);
}

void status_led_configure(bool enabled, uint8_t brightness_pct, bool manual_override,
                          uint8_t r, uint8_t g, uint8_t b)
{
    if (!s_mutex) return;
    if (brightness_pct > 100) brightness_pct = 100;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    s_info.enabled = enabled;
    s_info.brightness = brightness_pct;
    s_info.manual_override = manual_override;
    if (manual_override) {
        s_manual_r = r;
        s_manual_g = g;
        s_manual_b = b;
    }
    xSemaphoreGive(s_mutex);
}

void status_led_get_info(status_led_info_t *out_info)
{
    if (!out_info || !s_mutex) return;
    xSemaphoreTake(s_mutex, portMAX_DELAY);
    *out_info = s_info;
    if (s_info.manual_override) {
        out_info->state = STATUS_LED_MANUAL;
        out_info->r = s_manual_r;
        out_info->g = s_manual_g;
        out_info->b = s_manual_b;
    }
    xSemaphoreGive(s_mutex);
}

const char *status_led_state_str(status_led_state_t state)
{
    switch (state) {
        case STATUS_LED_DISCONNECTED: return "disconnected";
        case STATUS_LED_CONNECTING:   return "connecting";
        case STATUS_LED_4G_NO_GPS:        return "4g_connected";
        case STATUS_LED_4G_AND_GPS:       return "4g_and_gps_lock";
        case STATUS_LED_4G_RNDIS_AND_GPS: return "4g_rndis_and_gps_lock";
        case STATUS_LED_GPS_RADIO_SLEEP:  return "gps_lock_radio_sleep";
        case STATUS_LED_ERROR:        return "error";
        case STATUS_LED_MANUAL:       return "manual";
        default:                      return "unknown";
    }
}

void status_led_pause(bool pause)
{
    if (s_rmt_mutex) {
        xSemaphoreTake(s_rmt_mutex, portMAX_DELAY);
        s_paused = pause;
        xSemaphoreGive(s_rmt_mutex);
    } else {
        s_paused = pause;
    }
}

void status_led_set_direct_rgb(uint8_t r, uint8_t g, uint8_t b)
{
    ws2812_write_rgb(r, g, b);
}
