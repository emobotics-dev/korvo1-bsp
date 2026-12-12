// SPDX-License-Identifier: MIT OR Apache-2.0
//! The examples' console: esp32-platform's, on UART0 at the board's baud rate.

use embassy_executor::Spawner;
use esp32_platform::console::Transport;
use korvo1_bsp::board::{CONSOLE_BAUD, korvo::Uart0Resources};

/// Log at `info` on the board's console port. The examples take no commands,
/// so what a host sends is dropped.
pub fn init(spawner: Spawner, port: Uart0Resources) {
    let transport = Transport::Uart0 { uart: port.uart, tx: port.tx, rx: port.rx, baud: CONSOLE_BAUD };
    drop(esp32_platform::console::install(spawner, transport, "info").expect("the console's port comes up once"));
}
