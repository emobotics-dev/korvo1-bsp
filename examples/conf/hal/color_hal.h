/* SPDX-License-Identifier: MIT OR Apache-2.0
 * The pixel payloads PPA's registers take. */
#ifndef HAL_COLOR_HAL_H
#define HAL_COLOR_HAL_H

#include <stdint.h>

/** A fixed fill colour. PPA always takes ARGB8888 here and converts to the
 *  configured output colour mode itself. */
typedef union {
    struct {
        uint32_t b: 8;
        uint32_t g: 8;
        uint32_t r: 8;
        uint32_t a: 8;
    };
    uint32_t val;
} color_pixel_argb8888_data_t;

typedef struct {
    uint32_t b: 8;
    uint32_t g: 8;
    uint32_t r: 8;
} color_pixel_rgb888_data_t;

#endif /* HAL_COLOR_HAL_H */
