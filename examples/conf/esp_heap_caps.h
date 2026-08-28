/* SPDX-License-Identifier: MIT OR Apache-2.0
 * Allocation shim: the draw unit's scratch buffer comes from the global heap. */
#ifndef ESP_HEAP_CAPS_H
#define ESP_HEAP_CAPS_H

#include <stddef.h>

#define MALLOC_CAP_8BIT      (1 << 2)
#define MALLOC_CAP_DMA       (1 << 3)
#define MALLOC_CAP_SPIRAM    (1 << 10)
#define MALLOC_CAP_INTERNAL  (1 << 11)
#define MALLOC_CAP_DEFAULT   (1 << 12)
#define MALLOC_CAP_CACHE_ALIGNED (1 << 14)

void *heap_caps_malloc(size_t size, uint32_t caps);
void *heap_caps_aligned_alloc(size_t alignment, size_t size, uint32_t caps);
void  heap_caps_free(void *ptr);

#endif /* ESP_HEAP_CAPS_H */
