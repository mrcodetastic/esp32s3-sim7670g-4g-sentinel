#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/** Default ring buffer capacity: 100 KB in PSRAM */
#define SERIAL_LOG_BUFFER_SIZE (100U * 1024U)

/**
 * @brief Initialize the PSRAM serial log ring buffer and hook esp_log_set_vprintf().
 *        Original UART/console output is preserved via the previous vprintf handler.
 *
 * @return ESP_OK on success, or ESP_ERR_NO_MEM if PSRAM allocation fails.
 */
esp_err_t serial_log_init(void);

/**
 * @brief Clear all buffered log bytes (does not reset monotonic sequence counter).
 */
void serial_log_clear(void);

/**
 * @brief Get current ring buffer statistics.
 *
 * @param out_capacity   Total ring buffer capacity in bytes (optional, may be NULL)
 * @param out_used       Current valid bytes stored in ring buffer (optional, may be NULL)
 * @param out_total_seq  Monotonic total bytes written since boot (optional, may be NULL)
 * @param out_oldest_seq Oldest sequence number still retained in buffer (optional, may be NULL)
 */
void serial_log_get_stats(size_t *out_capacity, size_t *out_used,
                          uint64_t *out_total_seq, uint64_t *out_oldest_seq);

/**
 * @brief Copy a chunk of log bytes starting from @p offset_seq into @p dst.
 *        Thread-safe; only holds spinlock during memcpy.
 *
 * @param offset_seq     Sequence offset to start reading from (0 for oldest available)
 * @param dst            Destination buffer
 * @param max_len        Maximum bytes to copy into @p dst
 * @param out_copied     Actual bytes copied into @p dst
 * @param out_next_seq   Next sequence offset to pass on subsequent chunk read
 * @param out_total_seq  Current total written sequence at the time of read
 * @param out_truncated  Set true if @p offset_seq was older than oldest retained byte or > total
 */
void serial_log_read_chunk(uint64_t offset_seq, char *dst, size_t max_len,
                           size_t *out_copied, uint64_t *out_next_seq,
                           uint64_t *out_total_seq, bool *out_truncated);

#ifdef __cplusplus
}
#endif
