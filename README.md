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

## Hardware-in-the-loop (`korvo1-hil`)

A host tool that claims a board, puts the right image on it, and captures what
it says — the parts a shell script gets wrong. Modelled on
[`m5stack-core-hil`](http://forgejo:3000/emobotics/m5stack-core); it lives in
`korvo1-hil/` as its own workspace, so the RISC-V settings above do not
cross-compile it to the board.

```sh
cp hil.toml.example hil.toml     # name your board; hil.toml is gitignored
$EDITOR hil.toml

korvo1-hil --board korvo1 --read-identity
korvo1-hil --board korvo1 \
    --ensure-image target/riscv32imafc-unknown-none-elf/release/examples/rgb_scanout \
    --await-boot 'first frame' --capture 20
```

`--ensure-image` asks the board what it is running and writes only if it
differs, so an unchanged image costs a reset rather than a flash. It verifies
the write took by reading the board back, which a stamp file cannot do.

**Why the reset needs no probe.** The console is a CP2102N — a separate chip
from the ESP32-S31 — so it does not re-enumerate when the SoC resets. `EN` is
pulsed on the descriptor the harness is already holding, and the capture spans
the whole boot: no release, no re-open, no window where the board's first words
go nowhere. `reset = "espflash"` in `hil.toml` is the escape hatch if a board's
auto-reset circuit does not respond.

Two things the firmware has to announce, because a capture cannot infer either:
`[CONSOLE-DROP …]` when the console ring overran (it overwrites its *oldest*
bytes, which is exactly where the identity line is), and `[PANIC] …` before the
panic handler halts (a panicked board goes quiet, which every timeout would
otherwise blame on the budget). The harness refuses to conclude anything past
either.

Building and testing it:

```sh
cd korvo1-hil && cargo test          # host tier, no board needed
KORVO1_HIL_BOARD=<CP2102N-serial> \
  KORVO1_HIL_IMAGE=target/riscv32imafc-unknown-none-elf/release/examples/rgb_scanout \
  cargo test -- --ignored --test-threads=1    # needs the rig
```

`--test-threads=1` because a physical port is shared mutable state; without it
two tests open the same tty and both see holes.

### Proving the hole check can fire

`no_holes` is only worth having if the marker really appears, and no ordinary
example logs faster than the ~11 KB/s the console drains at — waiting for a
natural overrun is hoping, not testing. `examples/console_flood.rs` forces one:
the drain is a task on the same executor, so logging in a tight loop with no
`.await` starves it and the 4 KiB ring overruns by arithmetic rather than luck.

```sh
cargo build --release --example console_flood --features ex-ppa
korvo1-hil --serial <CP2102N-serial> \
    --ensure-image target/riscv32imafc-unknown-none-elf/release/examples/console_flood \
    --capture 15
```

The harness is **expected to fail** that run — `the board's console ring
overran and discarded output — [CONSOLE-DROP 21105B]`. That failure is the
pass. Re-flash `rgb_scanout` afterwards to put the board back.

### Proving the panic check can fire

Same argument for the other marker. A panicked board goes **quiet**, which every
wait would otherwise report as a deadline — sending the next reader at the
budget instead of at the panic. `io::console::on_panic` prevents that by
flushing the ring synchronously before halting, and that flush only ever runs
when things have already gone wrong, so no healthy boot exercises it.
`examples/console_panic.rs` does:

```sh
cargo build --release --example console_panic --features ex-ppa
korvo1-hil --serial <CP2102N-serial> \
    --ensure-image target/riscv32imafc-unknown-none-elf/release/examples/console_panic \
    --capture 10
```

Expected failure: `the firmware PANICKED and halted — [PANIC] panicked at
examples/console_panic.rs:71:5: console_panic: deliberate …`. This example
halts, so re-flash a real image afterwards.
