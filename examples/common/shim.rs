// SPDX-License-Identifier: MIT OR Apache-2.0
//! Logger + heap setup so the bins read identically.

use embassy_executor::Spawner;
pub use korvo1_bsp::mem::HeapProfile;
use korvo1_bsp::{
    io::console::{self, Config, Console, SerialResources},
    mem,
};

pub fn init_console(spawner: Spawner, serial: SerialResources) -> Console {
    let crumb = console::take_panic_breadcrumb();
    let console = console::install(spawner, Config { serial: Some(serial), filter: "info" });
    if let Some(c) = crumb {
        log::warn!("{} @ {} (reason {:#010x})", console::markers::PREV_PANIC, c.location, c.reason);
    }
    console
}

pub fn boot_board(profile: HeapProfile) -> crate::common::board::Board {
    let p = crate::common::board::init();
    let board = crate::common::board::Board::split(p);
    mem::init_heap(profile);
    board
}
