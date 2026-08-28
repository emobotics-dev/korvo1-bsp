<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# Building LVGL's demos

oxivgl-sys compiles LVGL's `src/` tree but not `demos/`. It does compile every
`.c` in this directory (it is `DEP_LV_CONFIG_PATH`) with the LVGL root already
on the include path, so each `tu_*.c` here is a two-line shim that includes one
demo source. Nothing in oxivgl needs changing.

**One shim per source.** The demos define colliding `static` helpers —
`scroll_anim_y_cb` exists in both `lv_demo_benchmark.c` and
`lv_demo_widgets.c` — so concatenating them into one translation unit fails to
compile.

`lv_demo_benchmark` also drives the widgets demo as its scene, so
`LV_USE_DEMO_WIDGETS` and its sources are required too, and `LV_BUILD_DEMOS`
must be 1: `lv_conf_internal.h` forces every `LV_USE_DEMO_*` to 0 without it.

Adding a file here does not re-trigger the build; touch `lv_conf.h` after
adding a shim.

Run it by setting `BENCHMARK` in `examples/rgb_scanout.rs`. The summary is
logged over the console as well as shown on the panel.
