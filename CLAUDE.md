# korvo1-bsp

BSP for ESP32-S31-Korvo-1. Match `m5stack-core` APIs so oxicharge can port.

- Target: `riscv32imafc-unknown-none-elf` (`esp` toolchain 1.100.0.0, the one shared by every repo, from ci-images' esp-ci/esp-dev).
- Display: 800×480 RGB565 via LCD_CAM + AXI DMA. `RgbPanel::present` + example `RgbScanOut` (`ScanOut`) is the oxivgl seam.
- Console: UART0 GPIO58/59 @ 115200 through the CP2102N.
- LVGL example: `cargo build --release --example rgb_scanout --features ex-lvgl`
- oxivgl is 0.9.2, patched to the git rev oxicharge pins (`http://forgejo:3000/emobotics/oxivgl.git`) until its next release; LVGL's C is built by esp-clang (`ESP_TOOLCHAIN`, set by the image) — see README.
- HIL: `esp32-hil` is esp32-platform's harness, installed from there, not part of this repo. `hil.toml` names the rig's
  boards — copy `hil.toml.example`. Reset is an in-process RTS pulse on the
  CP2102N, which does not reset with the SoC, so the console is never released.
- espflash must know `--chip esp32s31` (it postdates the 4.5.0 release); esp-dev's does.
