// SPDX-License-Identifier: MIT OR Apache-2.0
//! UART0 console via the onboard CP2102N (GPIO58 TX, GPIO59 RX).
//!
//! Same shape as `m5stack-core::io::console`: a log backend + an async drain
//! over the serial transport. Baud is 115200 — the CP2102N default and what
//! `espflash monitor` expects.

use core::{cell::RefCell, fmt::Write as _};

use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    signal::Signal,
};
#[cfg(feature = "console-serial")]
use embedded_io_async::Write as _;
#[cfg(feature = "console-serial")]
use esp_hal::{
    Async, Blocking,
    gpio::AnyPin,
    peripherals::UART0,
    uart::{Config as UartConfig, Uart, UartRx, UartTx},
};
use heapless::String;
use log::{Level, LevelFilter, Log, Metadata, Record};

/// Log-line prefixes the HIL greps for.
pub mod markers {
    pub const IDENTITY: &str = "identity:";
    pub const PREV_PANIC: &str = "[prev-panic]";
}

#[cfg(feature = "console-serial")]
pub type ConsoleRx<'d> = UartRx<'d, Blocking>;
#[cfg(feature = "console-serial")]
pub type ConsoleTxAsync<'d> = UartTx<'d, Async>;

/// UART0 + its pins.
#[cfg(feature = "console-serial")]
pub struct SerialResources {
    pub uart: UART0<'static>,
    pub tx_pin: AnyPin<'static>,
    pub rx_pin: AnyPin<'static>,
}

#[cfg(not(feature = "console-serial"))]
pub enum SerialResources {}

/// Live console handle. Holds the RX half when a serial transport is installed.
pub struct Console {
    #[cfg(feature = "console-serial")]
    pub rx: Option<ConsoleRx<'static>>,
}

/// Console bring-up options.
pub struct Config {
    pub serial: Option<SerialResources>,
    pub filter: &'static str,
}

static DRAIN: Signal<CriticalSectionRawMutex, ()> = Signal::new();
static RING: BlockingMutex<CriticalSectionRawMutex, RefCell<Ring>> = BlockingMutex::new(RefCell::new(Ring::new()));

const RING_CAP: usize = 4096;

struct Ring {
    buf: [u8; RING_CAP],
    head: usize,
    tail: usize,
}

impl Ring {
    const fn new() -> Self {
        Self { buf: [0; RING_CAP], head: 0, tail: 0 }
    }

    fn push(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.buf[self.head] = b;
            self.head = (self.head + 1) % RING_CAP;
            if self.head == self.tail {
                self.tail = (self.tail + 1) % RING_CAP;
            }
        }
    }

    #[cfg(feature = "console-serial")]
    fn pop_slice<'a>(&'a mut self, tmp: &'a mut [u8]) -> usize {
        let mut n = 0;
        while self.tail != self.head && n < tmp.len() {
            tmp[n] = self.buf[self.tail];
            self.tail = (self.tail + 1) % RING_CAP;
            n += 1;
        }
        n
    }
}

struct Logger;

impl Log for Logger {
    fn enabled(&self, _metadata: &Metadata) -> bool {
        true
    }

    fn log(&self, record: &Record) {
        if !self.enabled(record.metadata()) {
            return;
        }
        let mut line: String<160> = String::new();
        let _ = writeln!(line, "{}: {}", record.level(), record.args());
        RING.lock(|r| r.borrow_mut().push(line.as_bytes()));
        DRAIN.signal(());
    }

    fn flush(&self) {}
}

static LOGGER: Logger = Logger;

/// Register the `log` backend. Safe to call before the drain task exists —
/// lines accumulate in the ring.
pub fn init(filter: &str) {
    let level = match filter {
        "error" => LevelFilter::Error,
        "warn" => LevelFilter::Warn,
        "debug" => LevelFilter::Debug,
        "trace" => LevelFilter::Trace,
        _ => LevelFilter::Info,
    };
    let _ = log::set_logger(&LOGGER);
    log::set_max_level(level);
    let _ = Level::Error;
}

#[cfg(feature = "console-serial")]
fn install_serial(res: SerialResources) -> (ConsoleRx<'static>, ConsoleTxAsync<'static>) {
    let uart = Uart::new(res.uart, UartConfig::default().with_baudrate(115_200))
        .expect("UART0 console init")
        .with_tx(res.tx_pin)
        .with_rx(res.rx_pin);
    let (rx, tx) = uart.split();
    (rx, tx.into_async())
}

#[cfg(feature = "console-serial")]
#[embassy_executor::task]
async fn drain_task(mut tx: ConsoleTxAsync<'static>) -> ! {
    loop {
        DRAIN.wait().await;
        let mut tmp = [0u8; 256];
        loop {
            let n = RING.lock(|r| r.borrow_mut().pop_slice(&mut tmp));
            if n == 0 {
                break;
            }
            let _ = tx.write_all(&tmp[..n]).await;
        }
    }
}

/// Bring the console up (`log` backend + transport + drain).
pub fn install(spawner: embassy_executor::Spawner, cfg: Config) -> Console {
    init(cfg.filter);
    let console = {
        #[cfg(feature = "console-serial")]
        {
            let rx = cfg.serial.map(|res| {
                let (rx, tx) = install_serial(res);
                crate::must_spawn!(spawner, drain_task(tx));
                rx
            });
            Console { rx }
        }
        #[cfg(not(feature = "console-serial"))]
        {
            let _ = &spawner;
            match cfg.serial {
                Some(res) => match res {},
                None => {}
            }
            Console {}
        }
    };
    #[cfg(feature = "app-desc")]
    crate::log_boot_identity();
    console
}

/// Best-effort panic: dump the ring (no async drain) and halt.
pub fn on_panic(info: &core::panic::PanicInfo) -> ! {
    let mut line: String<160> = String::new();
    let _ = write!(line, "[PANIC] {info}\n");
    RING.lock(|r| r.borrow_mut().push(line.as_bytes()));
    loop {
        core::hint::spin_loop();
    }
}

/// Compatibility no-op (m5stack-core has the same).
pub fn enable_async() {}

/// Previous-run panic breadcrumb — Korvo has no RTC breadcrumb yet.
pub fn take_panic_breadcrumb() -> Option<PanicCrumb> {
    None
}

/// Placeholder until an RTC breadcrumb is wired.
pub struct PanicCrumb {
    pub location: &'static str,
    pub reason: u32,
}
