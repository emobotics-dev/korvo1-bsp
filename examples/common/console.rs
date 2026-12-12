// SPDX-License-Identifier: MIT OR Apache-2.0
//! The examples' console: esp-println on UART0, and a panic print. An
//! application takes `esp32_platform::console` instead; a BSP's examples do not
//! depend on the platform.

use esp_hal::uart::{Config, Uart};
use korvo1_bsp::board::{CONSOLE_BAUD, korvo::Uart0Resources};

/// Log at `Info` on the board's console port.
pub fn init(port: Uart0Resources) {
    // esp-println writes UART0's FIFO at whatever rate it runs: set the board's,
    // and keep the port configured for the rest of the run.
    let uart = Uart::new(port.uart, Config::default().with_baudrate(CONSOLE_BAUD))
        .expect("UART0 takes the console's baud rate")
        .with_rx(port.rx)
        .with_tx(port.tx);
    core::mem::forget(uart);
    esp_println::logger::init_logger(log::LevelFilter::Info);
}

/// Uptime in ms, which esp-println puts in front of every log line.
#[unsafe(no_mangle)]
fn _esp_println_timestamp() -> u64 {
    esp_hal::time::Instant::now().duration_since_epoch().as_millis()
}

/// Print the panic where the harness looks for it, then stop.
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    esp_println::println!("[PANIC] {info}");
    loop {
        core::hint::spin_loop();
    }
}
