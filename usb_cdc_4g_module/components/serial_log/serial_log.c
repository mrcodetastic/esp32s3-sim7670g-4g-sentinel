#include "serial_log.h"

#include <stdarg.h>
#include <stdio.h>
#include <string.h>
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"
#include "esp_log.h"

#define SERIAL_LOG_LINE_TMP_SIZE 384U

static char *s_ring_buf = NULL;
static char s_fmt_buf[SERIAL_LOG_LINE_TMP_SIZE];
static SemaphoreHandle_t s_fmt_mutex = NULL;
static size_t s_capacity = 0;
static size_t s_write_pos = 0;
static size_t s_used = 0;
static uint64_t s_total_seq = 0;
static vprintf_like_t s_orig_vprintf = NULL;
static portMUX_TYPE s_log_mux = portMUX_INITIALIZER_UNLOCKED;

static void ring_append(const char *data, size_t len)
{
    if (!s_ring_buf || s_capacity == 0 || len == 0) {
        return;
    }

    if (len >= s_capacity) {
        data += (len - s_capacity);
        len = s_capacity;
    }

    taskENTER_CRITICAL(&s_log_mux);

    size_t first = s_capacity - s_write_pos;
    if (first > len) {
        first = len;
    }
    memcpy(s_ring_buf + s_write_pos, data, first);
    if (len > first) {
        memcpy(s_ring_buf, data + first, len - first);
    }

    s_write_pos = (s_write_pos + len) % s_capacity;
    s_used += len;
    if (s_used > s_capacity) {
        s_used = s_capacity;
    }
    s_total_seq += len;

    taskEXIT_CRITICAL(&s_log_mux);
}

static int serial_log_vprintf(const char *fmt, va_list args)
{
    if (!xPortInIsrContext() && s_ring_buf != NULL) {
        bool locked = false;
        if (s_fmt_mutex && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
            locked = (xSemaphoreTake(s_fmt_mutex, pdMS_TO_TICKS(50)) == pdTRUE);
        }

        if (locked || !s_fmt_mutex || xTaskGetSchedulerState() != taskSCHEDULER_RUNNING) {
            va_list args_copy;
            va_copy(args_copy, args);
            int formatted = vsnprintf(s_fmt_buf, sizeof(s_fmt_buf), fmt, args_copy);
            va_end(args_copy);

            if (formatted > 0) {
                size_t copy_len = (size_t)formatted;
                if (copy_len >= sizeof(s_fmt_buf)) {
                    copy_len = sizeof(s_fmt_buf) - 1;
                }
                ring_append(s_fmt_buf, copy_len);
            }

            if (locked) {
                xSemaphoreGive(s_fmt_mutex);
            }
        }
    }

    if (s_orig_vprintf) {
        return s_orig_vprintf(fmt, args);
    }
    return vprintf(fmt, args);
}

esp_err_t serial_log_init(void)
{
    if (s_ring_buf != NULL) {
        return ESP_OK;
    }

    char *buf = (char *)heap_caps_malloc(SERIAL_LOG_BUFFER_SIZE, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!buf) {
        return ESP_ERR_NO_MEM;
    }

    if (!s_fmt_mutex) {
        s_fmt_mutex = xSemaphoreCreateMutex();
    }

    taskENTER_CRITICAL(&s_log_mux);
    s_ring_buf = buf;
    s_capacity = SERIAL_LOG_BUFFER_SIZE;
    s_write_pos = 0;
    s_used = 0;
    s_total_seq = 0;
    taskEXIT_CRITICAL(&s_log_mux);

    s_orig_vprintf = esp_log_set_vprintf(serial_log_vprintf);
    return ESP_OK;
}

void serial_log_clear(void)
{
    taskENTER_CRITICAL(&s_log_mux);
    s_write_pos = 0;
    s_used = 0;
    taskEXIT_CRITICAL(&s_log_mux);
}

void serial_log_get_stats(size_t *out_capacity, size_t *out_used,
                          uint64_t *out_total_seq, uint64_t *out_oldest_seq)
{
    taskENTER_CRITICAL(&s_log_mux);
    size_t cap = s_capacity;
    size_t used = s_used;
    uint64_t total = s_total_seq;
    taskEXIT_CRITICAL(&s_log_mux);

    if (out_capacity) *out_capacity = cap;
    if (out_used) *out_used = used;
    if (out_total_seq) *out_total_seq = total;
    if (out_oldest_seq) *out_oldest_seq = total - used;
}

void serial_log_read_chunk(uint64_t offset_seq, char *dst, size_t max_len,
                           size_t *out_copied, uint64_t *out_next_seq,
                           uint64_t *out_total_seq, bool *out_truncated)
{
    if (out_copied) *out_copied = 0;
    if (out_next_seq) *out_next_seq = offset_seq;
    if (out_total_seq) *out_total_seq = 0;
    if (out_truncated) *out_truncated = false;

    if (!dst || max_len == 0 || !s_ring_buf) {
        return;
    }

    taskENTER_CRITICAL(&s_log_mux);

    uint64_t total = s_total_seq;
    uint64_t oldest = total - s_used;
    bool truncated = false;

    if (offset_seq > total) {
        /* Client sequence is from a previous boot */
        offset_seq = oldest;
        truncated = true;
    } else if (offset_seq < oldest) {
        /* Ring buffer wrapped or was cleared past client offset */
        offset_seq = oldest;
        truncated = (oldest > 0);
    }

    uint64_t avail = total - offset_seq;
    size_t to_copy = (avail > max_len) ? max_len : (size_t)avail;

    if (to_copy > 0) {
        size_t start_dist_from_write = (size_t)(total - offset_seq);
        size_t start_pos = (s_write_pos + s_capacity - start_dist_from_write) % s_capacity;
        size_t first = s_capacity - start_pos;
        if (first > to_copy) {
            first = to_copy;
        }
        memcpy(dst, s_ring_buf + start_pos, first);
        if (to_copy > first) {
            memcpy(dst + first, s_ring_buf, to_copy - first);
        }
    }

    taskEXIT_CRITICAL(&s_log_mux);

    if (out_copied) *out_copied = to_copy;
    if (out_next_seq) *out_next_seq = offset_seq + to_copy;
    if (out_total_seq) *out_total_seq = total;
    if (out_truncated) *out_truncated = truncated;
}
