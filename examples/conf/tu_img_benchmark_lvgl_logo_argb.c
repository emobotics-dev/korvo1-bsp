/* SPDX-License-Identifier: MIT OR Apache-2.0
 *
 * Builds one LVGL demo source into the firmware.
 *
 * oxivgl-sys compiles LVGL's `src/` tree but not `demos/`, while every .c in
 * this config directory is compiled with the same flags — the LVGL root is
 * already on the include path. Including a demo source from here therefore
 * builds it correctly without modifying oxivgl.
 *
 * One shim per source, never several in one file: the demos define colliding
 * `static` helpers (`scroll_anim_y_cb` lives in both benchmark and widgets),
 * so they have to stay separate translation units.
 *
 * Generated set; see examples/conf/README-demos.md.
 */
#include "lvgl.h"

#include "demos/benchmark/assets/img_benchmark_lvgl_logo_argb.c"
