/*
 * Onboard WS2812B RGB Status LED Driver (ESP-IDF RMT TX)
 *
 * Hardware (Waveshare ESP32-S3-SIM7670G-4G):
 *  - LED_RGB1 (WS2812B-0807) on GPIO38 (RGB_CTRL via R35 0R)
 *
 * Visual States (automatic mode):
 *  - LED_STATE_DISCONNECTED / ERROR : Red pulse
 *  - LED_STATE_CONNECTING           : Amber pulse
 *  - LED_STATE_4G_NO_GPS            : Blue smooth breathe
 *  - LED_STATE_4G_AND_GPS           : Green smooth breathe
 *  - Activity flash                 : Brief Cyan (SMS) / White (AT) flash overlay
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    STATUS_LED_DISCONNECTED = 0,
    STATUS_LED_CONNECTING,
    STATUS_LED_4G_NO_GPS,
    STATUS_LED_4G_AND_GPS,
    STATUS_LED_ERROR,
    STATUS_LED_MANUAL,
} status_led_state_t;

typedef struct {
    bool enabled;
    bool manual_override;
    uint8_t brightness; /* 0..100 % */
    status_led_state_t state;
    uint8_t r;
    uint8_t g;
    uint8_t b;
} status_led_info_t;

/**
 * @brief Initialize WS2812B RMT TX channel on GPIO38 and start breathing animation task.
 */
esp_err_t status_led_init(void);

/**
 * @brief Update automatic gateway state (used when manual_override is false).
 */
void status_led_set_state(status_led_state_t state);

/**
 * @brief Trigger a brief non-blocking activity flash (e.g., SMS send/receive or AT command).
 */
void status_led_flash(uint8_t r, uint8_t g, uint8_t b, uint32_t duration_ms);

/**
 * @brief Configure LED enable, brightness (0-100), and optional manual RGB override.
 */
void status_led_configure(bool enabled, uint8_t brightness_pct, bool manual_override,
                          uint8_t r, uint8_t g, uint8_t b);

/**
 * @brief Get current LED status snapshot.
 */
void status_led_get_info(status_led_info_t *out_info);

/**
 * @brief Convert status_led_state_t to string.
 */
const char *status_led_state_str(status_led_state_t state);

/**
 * @brief Pause or resume the background breathing animation task (used during Light/Deep Sleep).
 */
void status_led_pause(bool pause);

/**
 * @brief Write a direct RGB color immediately via RMT (bypasses background animation).
 */
void status_led_set_direct_rgb(uint8_t r, uint8_t g, uint8_t b);

#ifdef __cplusplus
}
#endif
