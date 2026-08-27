# korvo1-bsp

BSP for ESP32-S31-Korvo-1. Match `m5stack-core` APIs so oxicharge can port.

- Target: `riscv32imafc-unknown-none-elf` (stock nightly, not the Xtensa `esp` channel).
- Display: 800×480 RGB565 via LCD_CAM + AXI DMA. `RgbPanel::present` + example `RgbScanOut` (`ScanOut`) is the oxivgl seam.
- Console: UART0 GPIO58/59 @ 115200 through the CP2102N.
- LVGL example: `cargo build --release --example rgb_scanout --features ex-lvgl`
- oxivgl is git-pinned from `http://forgejo:3000/emobotics/oxivgl.git` — see README.
