/* SPDX-License-Identifier: MIT OR Apache-2.0
 *
 * Minimal stand-in for ESP-IDF's generated sdkconfig.h.
 *
 * LVGL's PPA draw unit is written against ESP-IDF. This crate is esp-hal, so
 * the handful of CONFIG_ symbols that unit checks are supplied here and the
 * ESP-IDF PPA client API is implemented in Rust over `board::ppa` — see
 * `driver/ppa.h` and `src/board/ppa_lvgl.rs`.
 */
#ifndef SDKCONFIG_H
#define SDKCONFIG_H

/* The PPA is present on the ESP32-S31. */
#define CONFIG_SOC_PPA_SUPPORTED 1

/* lv_draw_ppa_private.h insists these two agree: DMA writes whole cache
 * lines, so an LVGL draw buffer must start on one. Keep in step with
 * LV_DRAW_BUF_ALIGN in lv_conf.h. */
#define CONFIG_CACHE_L2_CACHE_LINE_SIZE 64
#define CONFIG_LV_DRAW_BUF_ALIGN        64

#endif /* SDKCONFIG_H */
