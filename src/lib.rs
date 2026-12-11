// SPDX-License-Identifier: MIT OR Apache-2.0
//! Board support crate for the **ESP32-S31-Korvo-1** EVK.
//!
//! Provides board bring-up ([`board`]), a UART console ([`io`]), and optional
//! global-heap / PSRAM ownership ([`mem`]). The public surface is deliberately
//! close to [`m5stack-core`](https://crates.io/crates/m5stack-core) so
//! oxicharge (and other consumers) can port by swapping the BSP crate.
//!
//! The crate owns the board/chip boilerplate a binary would otherwise
//! hand-roll, so a consumer's `main` collapses to a thin entry shell:
//!
//! - [`mem::init_heap`] — the global heap (`heap` feature, implied by `psram`).
//! - [`io::console::install`] — logging over UART0 (CP2102N).
//! - the `panic-handler` feature exports the `#[panic_handler]`.
#![no_std]
#![cfg_attr(feature = "console-serial", feature(impl_trait_in_assoc_type))]
#![warn(clippy::all, clippy::pedantic)]
#![cfg_attr(not(test), warn(clippy::unwrap_used, clippy::expect_used))]

use esp_rom_sys as _;
// Feature-only: `rtos-trace` turns on esp-rtos's scheduler hooks, which
// `monitor` implements; this crate names esp-rtos nowhere else.
#[cfg(feature = "rtos-trace")]
use esp_rtos as _;

#[macro_use]
mod fmt;

/// `usize` to `u32`, losslessly.
///
/// The two are one width on the only target this crate builds for, and that is
/// checked by the types rather than asserted: `usize::to_le_bytes` returns
/// `[u8; 4]` only where `usize` is 32 bits, so on any other target this does
/// not compile. An `as` cast would compile everywhere and truncate silently.
pub(crate) const fn usize_to_u32(v: usize) -> u32 {
    u32::from_le_bytes(v.to_le_bytes())
}

/// Replaces embassy-executor's `Spawner::must_spawn`, dropped in 0.10.
#[macro_export]
macro_rules! must_spawn {
    ($spawner:expr, $task:expr) => {
        $spawner.spawn($task.unwrap_or_else(|e| ::core::panic!(concat!("spawn ", stringify!($task), ": {:?}"), e)))
    };
}

pub mod board;
pub mod driver;
pub mod io;
#[cfg(feature = "heap")]
pub mod mem;
/// Board health: scheduling latency, heap regions, thread stacks.
#[cfg(feature = "monitor")]
pub mod monitor;
pub mod stack;
// Link-only: `mem`'s `#[ram(reclaimed)]` region needs the esp-idf bootloader
// crate in the graph, though no path here names it.
#[cfg(feature = "heap")]
use esp_bootloader_esp_idf as _;
#[cfg(feature = "heap")]
pub use {esp_alloc, esp_hal};

/// BSP-provided `#[panic_handler]` (opt in with the `panic-handler` feature).
#[cfg(feature = "panic-handler")]
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    crate::io::console::on_panic(info)
}
