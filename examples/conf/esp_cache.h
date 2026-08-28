/* SPDX-License-Identifier: MIT OR Apache-2.0
 * Cache maintenance, implemented in Rust over the ROM cache routines. */
#ifndef ESP_CACHE_H
#define ESP_CACHE_H

#include <stddef.h>
#include "esp_err.h"

/** Writeback: CPU -> memory, before DMA reads. */
#define ESP_CACHE_MSYNC_FLAG_DIR_C2M    (1 << 0)
/** Invalidate: memory -> CPU, after DMA wrote. */
#define ESP_CACHE_MSYNC_FLAG_DIR_M2C    (1 << 1)
#define ESP_CACHE_MSYNC_FLAG_TYPE_DATA  (1 << 2)
#define ESP_CACHE_MSYNC_FLAG_UNALIGNED  (1 << 3)

esp_err_t esp_cache_msync(void *addr, size_t size, int flags);

#endif /* ESP_CACHE_H */
