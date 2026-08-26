<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# The LVGL render pipeline

Same arrangement as m5stack-core: **render below the application, flush above
it.** Reference: `examples/lvgl_threads.rs`.

| | runs on | priority |
|---|---|---|
| application | `#[esp_rtos::main]` executor | **3** |
| flush | own thread | **2** |
| render (all LVGL calls) | own thread | **1** |

The pipeline itself is oxivgl's (`FlushSync`, `Ui::init`/`Ui::run`,
`RenderConfig`). The BSP supplies the panel (`RgbPanel::show_raw_data`) and
screen geometry (`SCREEN_W`/`SCREEN_H`). Placement — thread creation, the
priority ladder, core pinning — stays application-side (`examples/common/sched.rs`).

On this board the flush is a blit into a PSRAM framebuffer, not an SPI
transfer. The thread split still matters: LVGL stays off the app executor, and
the flush wait is an RTOS semaphore (`SemaphoreFlushSync::leak_thread`), not
`waiti`.
