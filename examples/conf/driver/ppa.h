/* SPDX-License-Identifier: MIT OR Apache-2.0
 *
 * The slice of ESP-IDF's PPA client API that LVGL's PPA draw unit uses.
 *
 * Implemented in Rust on top of `board::ppa::Queue` (src/board/ppa_lvgl.rs).
 * Layouts are shared between this header and that implementation only — they
 * do not have to match ESP-IDF's, and are kept deliberately small.
 */
#ifndef DRIVER_PPA_H
#define DRIVER_PPA_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "esp_err.h"
#include "hal/color_hal.h"

typedef enum {
    PPA_OPERATION_SRM,
    PPA_OPERATION_BLEND,
    PPA_OPERATION_FILL,
} ppa_operation_t;

typedef enum {
    PPA_DATA_BURST_LENGTH_8,
    PPA_DATA_BURST_LENGTH_16,
    PPA_DATA_BURST_LENGTH_32,
    PPA_DATA_BURST_LENGTH_64,
    PPA_DATA_BURST_LENGTH_128,
} ppa_data_burst_length_t;

/** Only blocking transactions are implemented: LVGL's unit asks for nothing
 *  else, and it runs on an esp-rtos thread where blocking is fine. */
typedef enum {
    PPA_TRANS_MODE_BLOCKING,
    PPA_TRANS_MODE_NON_BLOCKING,
} ppa_trans_mode_t;

typedef enum {
    PPA_ALPHA_NO_CHANGE,
    PPA_ALPHA_FIX_VALUE,
    PPA_ALPHA_SCALE,
    PPA_ALPHA_INVERT,
} ppa_alpha_update_mode_t;

/* Values match PPA's colour-mode register encoding. */
typedef enum {
    PPA_FILL_COLOR_MODE_ARGB8888 = 0,
    PPA_FILL_COLOR_MODE_RGB888   = 1,
    PPA_FILL_COLOR_MODE_RGB565   = 2,
} ppa_fill_color_mode_t;

typedef enum {
    PPA_BLEND_COLOR_MODE_ARGB8888 = 0,
    PPA_BLEND_COLOR_MODE_RGB888   = 1,
    PPA_BLEND_COLOR_MODE_RGB565   = 2,
    PPA_BLEND_COLOR_MODE_A8       = 4,
} ppa_blend_color_mode_t;

typedef enum {
    PPA_SRM_COLOR_MODE_ARGB8888 = 0,
    PPA_SRM_COLOR_MODE_RGB888   = 1,
    PPA_SRM_COLOR_MODE_RGB565   = 2,
} ppa_srm_color_mode_t;

typedef struct ppa_client_t *ppa_client_handle_t;

typedef struct {
    ppa_operation_t oper_type;
    uint32_t max_pending_trans_num;
    ppa_data_burst_length_t data_burst_length;
} ppa_client_config_t;

/** A block inside a source picture. */
typedef struct {
    const void *buffer;
    uint32_t pic_w;
    uint32_t pic_h;
    uint32_t block_w;
    uint32_t block_h;
    uint32_t block_offset_x;
    uint32_t block_offset_y;
    union {
        ppa_blend_color_mode_t blend_cm;
        ppa_srm_color_mode_t srm_cm;
    };
} ppa_in_pic_blk_config_t;

/** A block inside a destination picture. Its size comes from the operation. */
typedef struct {
    void *buffer;
    uint32_t buffer_size;
    uint32_t pic_w;
    uint32_t pic_h;
    uint32_t block_offset_x;
    uint32_t block_offset_y;
    union {
        ppa_fill_color_mode_t fill_cm;
        ppa_blend_color_mode_t blend_cm;
        ppa_srm_color_mode_t srm_cm;
    };
} ppa_out_pic_blk_config_t;

typedef struct {
    ppa_out_pic_blk_config_t out;
    uint32_t fill_block_w;
    uint32_t fill_block_h;
    color_pixel_argb8888_data_t fill_argb_color;
    ppa_trans_mode_t mode;
    void *user_data;
} ppa_fill_oper_config_t;

typedef struct {
    ppa_in_pic_blk_config_t in_bg;
    uint32_t bg_rgb_swap;
    uint32_t bg_byte_swap;
    ppa_alpha_update_mode_t bg_alpha_update_mode;
    uint32_t bg_alpha_fix_val;
    uint32_t bg_ck_en;
    ppa_in_pic_blk_config_t in_fg;
    color_pixel_rgb888_data_t fg_fix_rgb_val;
    uint32_t fg_rgb_swap;
    uint32_t fg_byte_swap;
    ppa_alpha_update_mode_t fg_alpha_update_mode;
    uint32_t fg_alpha_fix_val;
    uint32_t fg_ck_en;
    ppa_out_pic_blk_config_t out;
    ppa_trans_mode_t mode;
    void *user_data;
} ppa_blend_oper_config_t;

esp_err_t ppa_register_client(const ppa_client_config_t *config, ppa_client_handle_t *ret_client);
esp_err_t ppa_unregister_client(ppa_client_handle_t ppa_client);
esp_err_t ppa_do_fill(ppa_client_handle_t ppa_client, const ppa_fill_oper_config_t *config);
esp_err_t ppa_do_blend(ppa_client_handle_t ppa_client, const ppa_blend_oper_config_t *config);

#endif /* DRIVER_PPA_H */
