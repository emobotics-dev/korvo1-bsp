<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# The LVGL render pipeline

RGB scan-out, not SPI. LVGL `DIRECT` draws into two PSRAM framebuffers; the
panel DMA-scans one while LVGL paints the other. The last flush of a frame
queues a vblank swap (`RgbPanel::present`). There is no stripe copy and no
flush thread.

| | runs on | priority |
|---|---|---|
| application | `#[esp_rtos::main]` executor | **3** |
| vblank ISR | LCD_CAM | — |
| UI events (`ui_task`) | render thread's executor | **1** |
| LVGL refresh (`timer_handler`, blocks) | render thread `on_idle` | **1** |

No flush thread — DMA already scans. `wait_presented` blocks in
`timer_handler` on the render thread, never in an async task.

oxivgl: `Ui::init_direct` + `run_events` + `ScanOut`. BSP: `RgbPanel`.
Placement stays application-side (`examples/common/sched.rs`).
