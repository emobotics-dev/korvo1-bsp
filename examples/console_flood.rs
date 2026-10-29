// SPDX-License-Identifier: MIT OR Apache-2.0
//! Overrun the console ring on purpose, so the loss marker can be *observed*
//! rather than reasoned about.
//!
//! `io::console`'s ring overwrites its OLDEST bytes, which are the earliest of
//! a boot — the identity line among them. `korvo1-hil` refuses to draw any
//! conclusion from a capture containing [`markers::DROP`], because an unmarked
//! overrun is indistinguishable from an image built without `app_desc!()` and
//! gets "fixed" by a re-flash nobody needed.
//!
//! That check is only worth having if the marker really appears, and nothing
//! else in this repo makes it appear: at 115200 baud the drain moves ~11 KB/s,
//! and no ordinary example logs faster than that. Waiting for a natural overrun
//! is hoping, not testing.
//!
//! So this forces one **deterministically**, by turning the knob up rather than
//! down. The drain is a task on this executor, so logging in a tight loop with
//! no `.await` starves it: nothing leaves the ring until the loop ends. Log
//! more than `RING_CAP` and the overrun is arithmetic, not luck.
//!
//! ```sh
//! cargo build --release --example console_flood --features ex-ppa
//! korvo1-hil --serial <CP2102N-serial> \
//!     --ensure-image target/riscv32imafc-unknown-none-elf/release/examples/console_flood \
//!     --capture 15
//! ```
//!
//! The harness is **expected to fail** that run, reporting the hole. That
//! failure is the pass: it is the check firing on a real overrun.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

extern crate alloc;

use embassy_executor::Spawner;
use embassy_time::Timer;
use korvo1_bsp::{
    board,
    io::console::{self, Config, SerialResources},
    mem,
};
korvo1_bsp::app_desc!();

/// Lines logged back-to-back with no `await` between them.
///
/// Each is comfortably over 32 bytes once the level prefix and the counter are
/// formatted, so 400 lines is well past the 4 KiB ring — several times over, so
/// the count in the marker is unmistakably a real overrun and not an
/// off-by-a-few.
const FLOOD_LINES: usize = 400;

/// Long enough for the identity line to have been drained before the flood
/// starts, so a capture shows the ordinary boot first and the loss second.
const SETTLE_MS: u64 = 800;

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    let b = board::Board::split(p);
    mem::init_heap(mem::HeapProfile::Default);
    esp_rtos::start(b.system.timer0, b.system.swi0);

    let _console = console::install(
        spawner,
        Config {
            serial: Some(SerialResources { uart: b.uart0.uart, tx_pin: b.uart0.tx, rx_pin: b.uart0.rx }),
            filter: "info",
        },
    );

    // The identity goes out inside `install`. Let it drain, so the flood below
    // is unambiguously a second event rather than something that swallowed the
    // boot.
    Timer::after_millis(SETTLE_MS).await;
    log::info!("console_flood: about to overrun the ring on purpose");
    Timer::after_millis(SETTLE_MS).await;

    // No `.await` in this loop, deliberately. The drain task cannot be
    // scheduled until it ends, so every byte past the first 4 KiB overwrites an
    // older one.
    for i in 0..FLOOD_LINES {
        log::info!("console_flood: line {i:04} padding padding padding padding");
    }

    // Yield: the drain now runs, finds a non-zero loss count, and emits the
    // marker straight to the UART ahead of whatever survived in the ring.
    Timer::after_millis(SETTLE_MS).await;
    log::info!("console_flood: flood done — a {} marker must appear above", console::markers::DROP);

    loop {
        Timer::after_millis(2_000).await;
        log::info!("console_flood: idle");
    }
}
