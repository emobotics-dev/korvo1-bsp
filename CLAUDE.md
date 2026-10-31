# korvo1-bsp

BSP for ESP32-S31-Korvo-1. Match `m5stack-core` APIs so oxicharge can port.

- Target: `riscv32imafc-unknown-none-elf` (`esp` toolchain 1.99.0.0, the one shared by every repo).
- Display: 800×480 RGB565 via LCD_CAM + AXI DMA. `RgbPanel::present` + example `RgbScanOut` (`ScanOut`) is the oxivgl seam.
- Console: UART0 GPIO58/59 @ 115200 through the CP2102N.
- LVGL example: `cargo build --release --example rgb_scanout --features ex-lvgl`
- oxivgl is 0.9.2 from crates.io, patched to a git rev of `http://forgejo:3000/emobotics/oxivgl.git` until its next release — see README.
- HIL: `korvo1-hil/` (own workspace, host tool). `hil.toml` names the rig's
  boards — copy `hil.toml.example`. Reset is an in-process RTS pulse on the
  CP2102N, which does not reset with the SoC, so the console is never released.
- espflash must come from git: `--chip esp32s31` postdates the 4.5.0 release.
