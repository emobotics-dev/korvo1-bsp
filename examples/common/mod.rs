// SPDX-License-Identifier: MIT OR Apache-2.0
//! Shared framework for the examples — not an example itself.
#![allow(dead_code, unused_imports, unused_macros)]

pub mod board;
pub mod sched;
pub mod shim;
#[cfg(feature = "ex-lvgl")]
pub mod ui;

/// Bring the board up: peripherals, pin map, heap, scheduler, console.
macro_rules! boot {
    ($spawner:expr, $board:ident, $profile:ident) => {
        let $board = crate::common::shim::boot_board(crate::common::shim::HeapProfile::$profile);
        esp_rtos::start($board.system.timer0, $board.system.swi0);
        crate::common::boot_console!($spawner, $board);
    };
}

pub(crate) use boot;

macro_rules! boot_console {
    ($spawner:expr, $board:ident) => {
        let _console = crate::common::shim::init_console(
            $spawner,
            korvo1_bsp::io::console::SerialResources {
                uart: $board.uart0.uart,
                tx_pin: $board.uart0.tx,
                rx_pin: $board.uart0.rx,
            },
        );
    };
}

pub(crate) use boot_console;
