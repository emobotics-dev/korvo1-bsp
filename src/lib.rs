// SPDX-License-Identifier: MIT OR Apache-2.0
//! Board support crate for the **ESP32-S31-Korvo-1** EVK.
//!
//! Provides board bring-up ([`board`]), the board's inputs ([`io`]), and optional
//! global-heap / PSRAM ownership ([`mem`]). The public surface is deliberately
//! close to [`m5stack-core`](https://crates.io/crates/m5stack-core) so
//! oxicharge (and other consumers) can port by swapping the BSP crate.
//!
//! The crate owns the board/chip boilerplate a binary would otherwise
//! hand-roll, so a consumer's `main` collapses to a thin entry shell:
//!
//! - [`mem::init_heap`] — the global heap (`heap` feature, implied by `psram`).
//! - [`board::Board::split`] — the console's port, UART0 on the CP2102N at
//!   [`board::CONSOLE_BAUD`], for the application's console to take: the console
//!   and the panic handler know the chip, not the board, and are
//!   `esp32_platform::console`'s.
#![no_std]
#![warn(clippy::all, clippy::pedantic)]
#![cfg_attr(not(test), warn(clippy::unwrap_used, clippy::expect_used))]

use esp_rom_sys as _;

#[macro_use]
mod fmt;

/// `usize` to `u32`, losslessly.
///
/// The two are one width on the only target this crate builds for, and that is
/// checked by the types rather than asserted: `usize::to_le_bytes` returns
/// `[u8; 4]` only where `usize` is 32 bits, so on any other target this does
/// not compile. An `as` cast would compile everywhere and truncate silently.
#[cfg(feature = "display")]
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
// Link-only: `mem`'s `#[ram(reclaimed)]` region needs the esp-idf bootloader
// crate in the graph, though no path here names it.
#[cfg(feature = "heap")]
use esp_bootloader_esp_idf as _;
#[cfg(feature = "heap")]
pub use {esp_alloc, esp_hal};
