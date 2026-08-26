# korvo1-bsp

Board-support crate for the [ESP32-S31-Korvo-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s31/esp32-s31-korvo-1/user_guide.html) EVK.

Clone: `ssh://git@forgejo:222/emobotics/korvo1-bsp.git` (fetch `http://forgejo:3000/emobotics/korvo1-bsp.git`).

Public traits and bring-up follow [`m5stack-core`](http://forgejo:3000/emobotics/m5stack-core) closely so [oxicharge](http://forgejo:3000/emobotics/oxicharge) can port by swapping the BSP crate.

## Hardware

- ESP32-S31-WROOM-3 (dual-core RISC-V @ 320 MHz, 16 MB flash, 16 MB octal PSRAM)
- 4.3" 800×480 RGB565 panel (ST7262E43 on ESP32-S3-LCD-EV-Board-SUB3) + GT1151 touch
- UART0 console via onboard CP2102N (GPIO58 TX, GPIO59 RX)
- ES8389 codec, OV3660 DVP camera, 4-bit SDMMC — not yet in this crate

Target: `riscv32imafc-unknown-none-elf`. Toolchain is stock nightly (not the Xtensa `esp` channel).

## Display / LVGL

The panel is **RGB parallel**, not SPI. LVGL `DIRECT` draws into two PSRAM
framebuffers (1.46 MiB total, ~9% of the 16 MiB octal PSRAM); LCD_CAM + AXI
DMA scan one while LVGL paints the other, swapping on vblank. No stripe
copy, no flush thread. Why full-frame rather than bounce/PARTIAL:
`docs/lvgl-render-pipeline.md`.

```
app executor  prio 3
vblank ISR
render thread prio 1
```

See `examples/lvgl_threads.rs` and `docs/lvgl-render-pipeline.md`.

esp-hal 1.2.0-rc.0 does not yet expose LCD_CAM on S31 (`rgb_display` is
`not_supported`). `board::display` talks to the PAC until the HAL grows that
driver.

LVGL is [`oxivgl`](http://forgejo:3000/emobotics/oxivgl) (git-pinned; RISC-V ESP
support is on `feature/riscv-esp-target` until it lands on `master`). Flush
pipeline comes in via `rtos-sem`.

## Build

```sh
cargo build --release --example lvgl_threads --features ex-lvgl
```

Flash:

```sh
cargo run --release --example lvgl_threads --features ex-lvgl
```
