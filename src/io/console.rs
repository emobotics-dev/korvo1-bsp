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
    /// Emitted when the ring overran and discarded output.
    ///
    /// The ring overwrites its **oldest** bytes, which are the earliest of the
    /// boot — [`IDENTITY`] among them. So an unmarked overrun is
    /// indistinguishable from an image that carries no identity at all, and the
    /// only symptom is a re-flash nobody needed. `korvo1-hil` treats this marker
    /// as a veto on every conclusion drawn from the capture, which it can only
    /// do if the loss is announced.
    ///
    /// Written **straight to the UART, never through the ring**: a marker in the
    /// ring is itself overwritable, and a sustained overrun would destroy
    /// exactly the marker reporting it.
    pub const DROP: &str = "[CONSOLE-DROP";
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

/// The TX half, parked between writes.
///
/// It lives here rather than inside [`drain_task`] so that [`flush_blocking`]
/// can take it when the executor cannot run. The drain task moves it *out*
/// across its `await` and puts it back afterwards, so the handle is never
/// aliased and no borrow is held across a suspension point.
#[cfg(feature = "console-serial")]
static TX: BlockingMutex<CriticalSectionRawMutex, RefCell<Option<TxCell>>> = BlockingMutex::new(RefCell::new(None));

/// `UartTx` is neither `Send` nor `Sync` — it is a peripheral handle, and
/// esp-hal declines to guess how it will be shared. Putting it in a `static`
/// needs both, so state the reasoning once here rather than at each use.
#[cfg(feature = "console-serial")]
struct TxCell(ConsoleTxAsync<'static>);

// SAFETY: every access goes through `TX`, whose critical-section mutex gives
// mutual exclusion against other cores and against interrupts. The handle is
// moved out for the duration of a write and moved back, so there is never more
// than one live reference to it, and the peripheral has exactly one owner for
// the life of the program.
#[cfg(feature = "console-serial")]
unsafe impl Send for TxCell {}
#[cfg(feature = "console-serial")]
unsafe impl Sync for TxCell {}
static RING: BlockingMutex<CriticalSectionRawMutex, RefCell<Ring>> = BlockingMutex::new(RefCell::new(Ring::new()));

const RING_CAP: usize = 4096;

struct Ring {
    buf: [u8; RING_CAP],
    head: usize,
    tail: usize,
    /// Bytes overwritten before anyone drained them, since the last time the
    /// loss was reported.
    ///
    /// A COUNTER rather than a marker pushed into the ring, because a marker in
    /// the ring is itself overwritable — and the moment it would matter most, a
    /// sustained overrun, is exactly when it would be destroyed. This lives
    /// beside the buffer, so no amount of further loss can erase the fact that
    /// loss happened.
    dropped: usize,
}

impl Ring {
    const fn new() -> Self {
        Self { buf: [0; RING_CAP], head: 0, tail: 0, dropped: 0 }
    }

    fn push(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.buf[self.head] = b;
            self.head = (self.head + 1) % RING_CAP;
            if self.head == self.tail {
                self.tail = (self.tail + 1) % RING_CAP;
                // The OLDEST byte just went. That end of the ring holds the
                // earliest output of the boot — the identity line — so a silent
                // overrun looks exactly like an image that carries none, and
                // gets "fixed" by a flash nobody needed.
                self.dropped = self.dropped.saturating_add(1);
            }
        }
    }

    /// How many bytes were lost, clearing the count.
    ///
    /// Read-and-clear so each loss is reported once: a drainer that reported the
    /// same running total every time would turn one overrun into a marker on
    /// every line thereafter.
    #[cfg(feature = "console-serial")]
    fn take_dropped(&mut self) -> usize {
        core::mem::replace(&mut self.dropped, 0)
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

/// The loss marker for `n` discarded bytes, ready to go straight to the UART.
///
/// Returned rather than written here so each drain emits it through whichever
/// transmitter it holds — the async task has the driver, the panic path may only
/// have the FIFO — without this needing to know which.
///
/// The width is bounded by `usize::MAX` on this 32-bit target: the longest
/// possible line is `[CONSOLE-DROP 4294967295B]\n`, 27 bytes.
#[cfg(feature = "console-serial")]
fn drop_marker(n: usize) -> String<32> {
    let mut s = String::new();
    // Infallible at this capacity, and a truncated marker would still contain
    // `markers::DROP` and so still veto the capture — which is the property that
    // matters. Nothing is done about an error because there is nothing useful to
    // do: this is the path that reports lost output.
    let _ = write!(s, "{} {n}B]\n", markers::DROP);
    s
}

/// `fmt::Write` straight into the ring, so a message of any length gets out in
/// whatever space the ring has rather than being cut to one line's worth.
struct RingWriter;

impl core::fmt::Write for RingWriter {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        RING.lock(|r| r.borrow_mut().push(s.as_bytes()));
        Ok(())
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
async fn drain_task() -> ! {
    loop {
        DRAIN.wait().await;
        // Take the handle for the duration of the writes and put it back after.
        // `flush_blocking` can then have it whenever this task is parked, which
        // is exactly when the executor is stuck and the console matters most.
        let Some(TxCell(mut tx)) = TX.lock(|t| t.borrow_mut().take()) else { continue };
        let mut tmp = [0u8; 256];
        loop {
            // Taken together under one lock, so the count belongs to the bytes
            // that follow it: `lost` is what was discarded from in FRONT of
            // `tmp`, which is where the ring drops from. Checked every
            // iteration, not once, because a log call from an interrupt can
            // overrun the ring while this task is awaiting a write.
            let (lost, n) = RING.lock(|r| {
                let mut r = r.borrow_mut();
                (r.take_dropped(), r.pop_slice(&mut tmp))
            });
            if lost > 0 {
                // Around the ring, not through it, and BEFORE the surviving
                // bytes — the loss happened at that point in the stream.
                let _ = tx.write_all(drop_marker(lost).as_bytes()).await;
            }
            if n == 0 {
                break;
            }
            let _ = tx.write_all(&tmp[..n]).await;
        }
        TX.lock(|t| *t.borrow_mut() = Some(TxCell(tx)));
    }
}

/// Drain the ring synchronously, without the executor.
///
/// The normal drain is an embassy task, so it only runs when the executor does.
/// Anything that blocks the executor — a synchronous bring-up step that hangs,
/// or a panic — therefore produces **no output at all**, and a stuck board is
/// indistinguishable from a quiet one. This is the escape hatch: it writes
/// straight to the UART and returns when the ring is empty.
///
/// The handle is taken out under a short critical section and the writing is
/// done outside it, so interrupts are not disabled for the duration of the
/// transfer — only for the handful of instructions that move the handle.
///
/// # Safety
///
/// The caller must guarantee that the executor cannot run — a panic or abort
/// path, or bring-up before the executor is started.
///
/// This is a precondition rather than advice because the cost is not local. It
/// is a blocking write (115200 baud is ~87 us a byte, so a full ring is tens of
/// milliseconds), and it can take the transmitter away from [`drain_task`]
/// mid-transfer. From a running task that means stalling every other task, and
/// a torn write on the wire. Where the executor is alive the async drain
/// already does this job, so there is no reason to reach for it there.
#[cfg(feature = "console-serial")]
pub unsafe fn flush_blocking() {
    // Take the handle rather than borrow it, so the critical section ends
    // before the first byte goes out. Holding it across the writes would leave
    // interrupts off for the whole transfer, which at this baud rate is long
    // enough to break anything timing-sensitive (scan-out, DMA completion).
    let taken = TX.lock(|t| t.borrow_mut().take());
    let Some(TxCell(mut tx)) = taken else {
        // The drain task has the handle, parked mid-`write_all`. If the
        // executor were alive it would finish the job, but the caller is a
        // panic or a hang, so it never will and the message would die in RAM.
        // Go around the driver and push the bytes into the TX FIFO directly.
        flush_via_fifo();
        return;
    };
    let mut tmp = [0u8; 256];
    // Writes `bytes` with the same give-up rule as the ring drain below: the
    // bytes are already out of the ring, so a refusing transmitter costs this
    // chunk rather than hanging a panic path forever.
    let push = |tx: &mut ConsoleTxAsync<'static>, bytes: &[u8]| {
        let mut sent = 0;
        while sent < bytes.len() {
            match tx.write(&bytes[sent..]) {
                Ok(0) | Err(_) => break,
                Ok(w) => sent += w,
            }
        }
    };
    loop {
        let (lost, n) = RING.lock(|r| {
            let mut r = r.borrow_mut();
            (r.take_dropped(), r.pop_slice(&mut tmp))
        });
        if lost > 0 {
            // A panic during a burst is exactly when the ring overruns, so this
            // is the path where the marker is most likely to be needed.
            push(&mut tx, drop_marker(lost).as_bytes());
        }
        if n == 0 {
            break;
        }
        push(&mut tx, &tmp[..n]);
    }
    let _ = tx.flush();
    TX.lock(|t| *t.borrow_mut() = Some(TxCell(tx)));
}

/// Last-resort drain straight into the UART0 TX FIFO.
///
/// Used only when [`flush_blocking`] finds the handle checked out by the drain
/// task — which, on a panic, means it is never coming back. Talking to the
/// register block behind the driver is acceptable there and nowhere else: the
/// alternative is a silent board, which is the whole failure this exists to
/// prevent. Output may interleave with a half-finished DMA write from the
/// parked task; garbled beats absent.
#[cfg(feature = "console-serial")]
fn flush_via_fifo() {
    /// The FIFO is 128 bytes deep; leave the last slots alone rather than
    /// spin, so a wedged transmitter cannot hang the panic path.
    const FIFO_LIMIT: u8 = 120;
    // SAFETY: the console owns UART0 for the life of the program, and this
    // runs only when its driver handle is unreachable.
    let uart = unsafe { &*esp32s31::UART0::PTR };
    let mut tmp = [0u8; 256];
    // `false` means the transmitter would not take the byte within the spin
    // budget, and the caller must give up rather than keep feeding a wedged
    // FIFO. Returning it rather than `return`ing from inside the loop is what
    // lets the marker and the ring bytes share one give-up rule.
    let push = |bytes: &[u8]| -> bool {
        for &byte in bytes {
            // Bounded wait: give up on this byte rather than spin forever.
            let mut spins = 0u32;
            while uart.status().read().txfifo_cnt().bits() >= FIFO_LIMIT {
                spins += 1;
                if spins > 100_000 {
                    return false;
                }
                core::hint::spin_loop();
            }
            uart.fifo().write(|w| unsafe { w.rxfifo_rd_byte().bits(byte) });
        }
        true
    };
    loop {
        let (lost, n) = RING.lock(|r| {
            let mut r = r.borrow_mut();
            (r.take_dropped(), r.pop_slice(&mut tmp))
        });
        if lost > 0 && !push(drop_marker(lost).as_bytes()) {
            return;
        }
        if n == 0 {
            break;
        }
        if !push(&tmp[..n]) {
            return;
        }
    }
}

/// No serial transport: nothing to flush.
///
/// # Safety
///
/// Trivially safe — there is nothing to write. The signature matches the
/// serial build so callers do not need a `cfg`.
#[cfg(not(feature = "console-serial"))]
pub unsafe fn flush_blocking() {}

/// Bring the console up (`log` backend + transport + drain).
pub fn install(spawner: embassy_executor::Spawner, cfg: Config) -> Console {
    init(cfg.filter);
    let console = {
        #[cfg(feature = "console-serial")]
        {
            let rx = cfg.serial.map(|res| {
                let (rx, tx) = install_serial(res);
                TX.lock(|t| *t.borrow_mut() = Some(TxCell(tx)));
                crate::must_spawn!(spawner, drain_task());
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

/// Panic: append the message, push the ring out synchronously, and halt.
///
/// The flush is the point. This used to push into the ring and spin, which left
/// the panic sitting in RAM: the executor is gone, so the async drain never ran
/// and the board went silent. A panic and a hang looked identical from the
/// console, and both looked like a dead board.
pub fn on_panic(info: &core::panic::PanicInfo) -> ! {
    // Straight into the ring, not via a fixed `String`. A panic message is
    // exactly the case where the tail matters -- an exception carries its name
    // and PC at the end -- and formatting through a 160-byte buffer silently
    // truncated it, leaving "[ProCpu] Exception '" and nothing else.
    let _ = writeln!(RingWriter, "[PANIC] {info}");
    // SAFETY: this is the panic path. It never returns, so the executor will
    // not run again and nothing can be stalled or torn by taking the
    // transmitter here.
    unsafe { flush_blocking() };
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
