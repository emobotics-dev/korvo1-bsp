// SPDX-License-Identifier: MIT OR Apache-2.0
//! Panic on purpose, so the panic path can be *observed* rather than assumed.
//!
//! The sibling of [`console_flood`](../console_flood.rs), for the other marker
//! `korvo1-hil` depends on. A panicked board goes **quiet**, which every wait
//! in the harness would otherwise report as a deadline — sending the next
//! reader at the budget instead of at the panic.
//! `korvo1_bsp::io::console::on_panic` prevents that by flushing the ring
//! **synchronously** before halting, so `[PANIC] …` reaches the wire from a
//! board that is already dead.
//!
//! That flush is the fragile part and the reason this exists. It runs only when
//! things have already gone wrong, so it is never exercised by a healthy boot —
//! and it has two paths: `flush_blocking` when the drain task has parked the
//! transmitter back, and `flush_via_fifo` when the drain task is holding it and
//! is never coming back. Neither is reachable from a test that does not panic.
//!
//! ```sh
//! cargo build --release --example console_panic --features ex-ppa
//! korvo1-hil --serial <CP2102N-serial> \
//!     --ensure-image target/riscv32imafc-unknown-none-elf/release/examples/console_panic \
//!     --capture 10
//! ```
//!
//! The harness is **expected to fail** that run, quoting the panic message.
//! That failure is the pass. Re-flash a real image afterwards — this one halts.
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

/// Long enough for the identity line to be drained before the panic, so a
/// capture shows an ordinary boot and then the failure — which is the shape a
/// real fault takes, and the shape the harness has to tell apart from silence.
const SETTLE_MS: u64 = 800;

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    let b = board::Board::split(p);
    mem::init_heap(mem::HeapProfile::Default);
    esp_rtos::start(b.system.timer0, b.system.swi0);

    // Taken BEFORE the console exists, because that is the contract — the crumb
    // is read once per boot and cleared, and doing it here means a fault during
    // console bring-up itself would still be reported. Logged after `install`,
    // since logging needs the backend this line precedes.
    let crumb = console::take_panic_breadcrumb();
    let _console = console::install(
        spawner,
        Config {
            serial: Some(SerialResources { uart: b.uart0.uart, tx_pin: b.uart0.tx, rx_pin: b.uart0.rx }),
            filter: "info",
        },
    );
    // THE line this example exists to produce on its SECOND boot. The first
    // boot after a flash is clean, panics, and leaves the crumb; the reset
    // after that reports it. That two-boot dance is the whole point — a
    // `[PANIC]` line only helps someone who was watching, and this one does not
    // need them to be.
    if let Some(c) = crumb {
        log::warn!("{} @ {} (reason {:#010x})", console::markers::PREV_PANIC, c.location, c.reason);
    } else {
        log::info!("console_panic: no previous-run breadcrumb — this is a clean boot");
    }

    Timer::after_millis(SETTLE_MS).await;
    log::info!("console_panic: about to panic on purpose");
    // Yield once more, so the line above is already on the wire. What follows
    // must come out through the panic path alone, with the executor gone.
    Timer::after_millis(SETTLE_MS).await;

    // A message with a recognisable tail: `on_panic` writes straight into the
    // ring rather than through a fixed-size buffer precisely so the END of a
    // panic survives, and a truncation would be invisible without something
    // specific to look for.
    panic!("console_panic: deliberate — if you can read THIS TAIL, the panic flush works");
}
