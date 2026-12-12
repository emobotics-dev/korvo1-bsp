# korvo1-bsp

Board-support crate for the [ESP32-S31-Korvo-1](https://docs.espressif.com/projects/esp-dev-kits/en/latest/esp32s31/esp32-s31-korvo-1/user_guide.html) EVK.

Clone: `ssh://git@forgejo:222/emobotics/korvo1-bsp.git` (fetch `http://forgejo:3000/emobotics/korvo1-bsp.git`).

Public traits and bring-up follow [`m5stack-core`](http://forgejo:3000/emobotics/m5stack-core) closely so [oxicharge](http://forgejo:3000/emobotics/oxicharge) can port by swapping the BSP crate.

## Hardware

- ESP32-S31-WROOM-3 (dual-core RISC-V @ 320 MHz, 16 MB flash, 16 MB octal PSRAM)
- 4.3" 800×480 RGB565 panel (ST7262E43 on ESP32-S3-LCD-EV-Board-SUB3) + GT1151 touch
- UART0 console via onboard CP2102N (GPIO58 TX, GPIO59 RX)
- ES8389 codec, OV3660 DVP camera, 4-bit SDMMC — not yet in this crate

Target: `riscv32imafc-unknown-none-elf`. Toolchain: `esp` 1.100.0.0, the same one every emobotics firmware repo builds with (ci-images' esp-ci in CI, esp-dev in the devcontainer).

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

See `examples/rgb_scanout.rs` and `docs/lvgl-render-pipeline.md`.

esp-hal 1.2 (the fork's `local-1.2`) does not yet expose LCD_CAM on S31
(`rgb_display` is `not_supported`). `board::display` talks to the PAC until the HAL grows that
driver.

LVGL is [`oxivgl`](http://forgejo:3000/emobotics/oxivgl) 0.9.2, the release on
the esp-hal 1.2 stack, patched to the git rev oxicharge pins until the release
that follows it. Scan-out comes in via `rtos-sem`. Its C is compiled by the
image's toolchain, which `ESP_TOOLCHAIN` names (`llvm`: esp-clang) — ci-images'
esp-ci and esp-dev set it; the build refuses to guess without it.

## Build

```sh
cargo build --release --example rgb_scanout --features ex-lvgl
```

Flash:

```sh
cargo run --release --example rgb_scanout --features ex-lvgl
```

## Hardware-in-the-loop (`esp32-hil`)

A host tool that claims a board, puts the right image on it, and captures what
it says — the parts a shell script gets wrong. It is the harness of
[`esp32-platform`](https://github.com/emobotics-dev/esp32-platform) and not
part of this repository: install it from there.

```sh
cp hil.toml.example hil.toml     # name your board; hil.toml is gitignored
$EDITOR hil.toml

esp32-hil --board korvo1 \
    --write target/riscv32imafc-unknown-none-elf/release/examples/rgb_scanout \
    --await-boot 'Display ready' --capture 90 --until 'BENCHMARK'
```

`--write` writes the example and resets the board with the capture attached.
The examples carry a plain esp-idf descriptor (`esp_app_desc!()`) and print no
identity: an application's identity line is esp32-platform's
(`esp32_platform::identity`), and with it `--ensure-image` writes only when the
board runs something else.

**Why the reset needs no probe.** The console is a CP2102N — a separate chip
from the ESP32-S31 — so it does not re-enumerate when the SoC resets. `EN` is
pulsed on the descriptor the harness is already holding, and the capture spans
the whole boot: no release, no re-open, no window where the board's first words
go nowhere. `reset = "espflash"` in `hil.toml` is the escape hatch if a board's
auto-reset circuit does not respond.

The console and the panic handler are not this crate's: they know the chip, not
the board, and are `esp32_platform::console`, with its features `console` and
`panic-handler`. The board hands over the port, `Board::split`'s `uart0`, at
`board::CONSOLE_BAUD`:

```rust
let p = board.uart0;
esp32_platform::console::install(spawner, Transport::Uart0 { uart: p.uart, tx: p.tx, rx: p.rx, baud: board::CONSOLE_BAUD }, "info");
```

So do the QIO raise (`esp32_platform::flash::raise_to_qio`, after
`board::init`) and PSRAM (`esp32_platform::mem::psram_split` or `psram_map`,
with `board::PSRAM_CONFIG`). The examples are applications, and take
esp32-platform as a dev-dependency for all three. The console's loss marks, and the harness's refusal of a
capture that carries one, are proven on the board by esp32-platform's firmware
(`tools/hil-firmware.sh` there): it floods its console on request and panics on
request.
