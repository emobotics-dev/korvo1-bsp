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
| LVGL refresh (`timer_handler`, blocks) | render thread loop | **1** |

No flush thread — DMA already scans. `wait_presented` blocks in
`timer_handler` on the render thread, never in an async task.

oxivgl: `Ui::bind` + thread loop `timer_handler` + `ScanOut`. BSP: `RgbPanel`.
The `ScanOut` glue lives in `examples/rgb_scanout.rs` (oxivgl is a
dev-dependency; the library crate does not take it).

## Framebuffer mode

The 4.3" ST7262E43 is **RGB parallel**. LCD_CAM + AXI DMA clock a whole
frame onto the pins every vsync (59 Hz, PCLK 26.67 MHz — see `REFRESH_HZ`). There is no
command that sends a dirty rectangle, so a panel-sized buffer must live
in memory the DMA can read.

**Choice: two full-screen RGB565 buffers in PSRAM, LVGL `DIRECT`.**
Espressif's tear-free RGB path ("2 frame buffers + LVGL direct-mode").
LVGL paints dirty widgets in place in the back buffer; the last flush
of a frame points DMA at that buffer from the next vblank.

### Size and placement

| | bytes |
|---|---:|
| one FB `800×480×2` | 768 000 (750 KiB) |
| two FBs | 1 536 000 (**1.46 MiB**) |
| AXI descriptor rings (DRAM `.bss`) | ~7.7 KiB |

Internal HP SRAM is ~491 KiB — one frame does not fit. The two FBs are
carved from the board's **16 MiB octal PSRAM** (`0x4000_0000`, AXI
`extr_mem` window): `esp32_platform::mem::psram_map` then `take_pair` (64-byte aligned).
That is ~9% of PSRAM. LVGL objects/styles stay in DRAM
(`HeapProfile::Lvgl`, 96 KiB). AXI DMA reads PSRAM, not the CPU cache,
so `present` writebacks the finished buffer (`Cache_WriteBack_Addr`).

The example currently leaves the remaining ~14.5 MiB unmapped to the
heap (`psram_map` is private). Use `psram_split` when an application
wants the rest as `ExternalMemory`.

### Why not the SPI/partial path

m5stack-core / oxicharge use LVGL `PARTIAL` + a small DRAM stripe + a
flush thread. That matches a **command-mode** panel (SPI/QSPI): the
controller owns GRAM and accepts rectangles. Copying that onto RGB
would memcpy every dirty rect into a buffer the scan engine already
has to read in full — extra work, extra tearing risk, no hardware
reason.

oxivgl keeps both: `flush_pipeline` for SPI, `ScanOut` + `Buffers::full`
for RGB/DSI. `Ui::init` does not know the mode.

### Alternatives (not chosen)

| Mode | When |
|---|---|
| **2× PSRAM FB + LVGL DIRECT** (this crate) | tear-free, no extra copy; needs ~1.5 MiB PSRAM |
| 1× FB + LVGL PARTIAL + memcpy into the scanned buffer | least RAM; tearing / copy cost |
| 1× PSRAM FB + **SRAM bounce buffers** | DMA reads SRAM only; CPU copies lines from PSRAM. Extra DRAM + CPU. Espressif's answer to **PSRAM bandwidth** (Quad SPI, Wi-Fi stealing the bus), not to RGB itself |
| 3× FB + LVGL FULL | extra FPS headroom; 2.25 MiB |

Bounce is a fallback. Korvo-1 is octal 16 MiB; PCLK is 26.67 MHz; AXI DMA
fetches PSRAM directly. We did not need bounce for a stable 59 Hz scan.

### Who else uses this

- ESP-IDF `examples/peripherals/lcd/rgb_panel` — "2 Frame Buffers / Direct refresh"
- esp-bsp `esp32_s3_lcd_ev_board` — same SUB3 800×480 ST7262; `BSP_DISPLAY_LVGL_DIRECT_MODE` + 2 RGB FBs
- espressif lvgl_port `LVGL_PORT_AVOID_TEARING_MODE == 3` — "LCD double-buffer & LVGL direct-mode (recommended)"
- ESP32-P4 MIPI DSI ports — full FB in PSRAM, scan engine, DIRECT
