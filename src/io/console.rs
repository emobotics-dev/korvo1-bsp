// SPDX-License-Identifier: MIT OR Apache-2.0
//! UART0 console via the onboard CP2102N (GPIO58 TX, GPIO59 RX).
//!
//! Same shape as `m5stack-core::io::console`: a log backend + an async drain
//! over the serial transport. Baud is 115200 — the CP2102N default and what
//! `espflash monitor` expects.

use core::{
    cell::{RefCell, UnsafeCell},
    fmt::Write as _,
    sync::atomic::{AtomicBool, AtomicU32, Ordering},
};

use embassy_sync::{
    blocking_mutex::{Mutex as BlockingMutex, raw::CriticalSectionRawMutex},
    signal::Signal,
};
#[cfg(feature = "console-serial")]
use embedded_io_async::Write as _;
use esp_hal::system::Cpu;
#[cfg(feature = "console-serial")]
use esp_hal::{
    Async, Blocking,
    gpio::AnyPin,
    peripherals::UART0,
    uart::{Config as UartConfig, Uart, UartRx, UartTx},
};
use heapless::String;
use log::{Level, LevelFilter, Log, Metadata, Record};

#[cfg(feature = "console-serial")]
pub use super::console_tap::Tap;
#[cfg(feature = "console-serial")]
use super::console_tap::TapSlot;

/// Log-line prefixes the HIL greps for.
pub mod markers {
    pub const IDENTITY: &str = "identity:";
    pub const PREV_PANIC: &str = "[prev-panic]";
    /// Emitted when the ring overran and discarded output.
    ///
    /// The ring overwrites its **oldest** bytes, which are the earliest of the
    /// boot — [`IDENTITY`] among them. So an unmarked overrun is
    /// indistinguishable from an image that carries no identity at all, and the
    /// only symptom is a re-flash nobody needed. `korvo1-hil` treats this
    /// marker as a veto on every conclusion drawn from the capture, which
    /// it can only do if the loss is announced.
    ///
    /// Written **straight to the UART, never through the ring**: a marker in
    /// the ring is itself overwritable, and a sustained overrun would
    /// destroy exactly the marker reporting it.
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

/// The registered second reader of what the drain writes.
#[cfg(feature = "console-serial")]
static TAP: TapSlot<CriticalSectionRawMutex> = TapSlot::new();

/// Registers `tap` to receive everything the drain writes to the transmitter,
/// from the drain's next read on. Bytes the drain wrote before are not
/// replayed.
#[cfg(feature = "console-serial")]
pub fn set_tap(tap: &'static dyn Tap) {
    TAP.set(tap);
}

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

/// Longest single record. 160 truncated the EVCC's `oxitls perf:` line
/// mid-field, which is the one line the HIL harness parses; `m5stack-core`
/// uses the same 352.
const LINE_CAP: usize = 352;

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
    /// Read-and-clear so each loss is reported once: a drainer that reported
    /// the same running total every time would turn one overrun into a
    /// marker on every line thereafter.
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
/// transmitter it holds — the async task has the driver, the panic path may
/// only have the FIFO — without this needing to know which.
///
/// The width is bounded by `usize::MAX` on this 32-bit target: the longest
/// possible line is `[CONSOLE-DROP 4294967295B]\n`, 27 bytes. Formatted into
/// the caller's buffer, which on the panic path is static: no marker is held
/// on the stack that is reporting the loss.
#[cfg(feature = "console-serial")]
fn drop_marker(n: usize, out: &mut [u8; MARKER_CAP]) -> &[u8] {
    let mut w = SliceWriter { buf: out, len: 0 };
    // Infallible at this capacity, and a truncated marker would still contain
    // `markers::DROP` and so still veto the capture — which is the property
    // that matters. Nothing is done about an error because there is nothing
    // useful to do: this is the path that reports lost output.
    let _ = writeln!(w, "{} {n}B]", markers::DROP);
    let len = w.len;
    &out[..len]
}

/// Room for [`drop_marker`]'s longest line.
#[cfg(feature = "console-serial")]
const MARKER_CAP: usize = 32;

/// `fmt::Write` into a fixed slice, dropping what does not fit.
#[cfg(feature = "console-serial")]
struct SliceWriter<'a> {
    buf: &'a mut [u8],
    len: usize,
}

#[cfg(feature = "console-serial")]
impl core::fmt::Write for SliceWriter<'_> {
    fn write_str(&mut self, s: &str) -> core::fmt::Result {
        let n = s.len().min(self.buf.len() - self.len);
        self.buf[self.len..self.len + n].copy_from_slice(&s.as_bytes()[..n]);
        self.len += n;
        Ok(())
    }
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

// ---- per-context line buffers: no line is ever on a caller's stack ----

/// A buffer one context at a time may hold. A logger call reaches every stack
/// on the board, interrupt handlers' included, so a line held there costs each
/// of them [`LINE_CAP`]; these buffers are static instead (`m5stack-core`'s
/// console has the same).
struct Claimed<T> {
    /// Set by the context holding `buf`. Found set: a `Display` that logs, or a
    /// higher interrupt level preempting one that holds it.
    busy: AtomicBool,
    buf: UnsafeCell<T>,
}

// SAFETY: `buf` is only touched by the context that set `busy`.
unsafe impl<T: Send> Sync for Claimed<T> {}

impl<T> Claimed<T> {
    const fn new(buf: T) -> Self {
        Self { busy: AtomicBool::new(false), buf: UnsafeCell::new(buf) }
    }

    /// `f` on the buffer, or `None` if another context holds it.
    fn with<R>(&self, f: impl FnOnce(&mut T) -> R) -> Option<R> {
        if self.busy.swap(true, Ordering::Acquire) {
            return None;
        }
        // SAFETY: `busy` was clear, so no other context holds the buffer.
        let r = f(unsafe { &mut *self.buf.get() });
        self.busy.store(false, Ordering::Release);
        Some(r)
    }
}

/// One context's line, formatted before it is copied into the ring.
type Slot = Claimed<String<LINE_CAP>>;

/// Thread context and level-1 handlers: one line per core, because a thread
/// masks level 1 while it formats, so neither can take the line from the other.
static LOW: [Slot; Cpu::COUNT] = [const { Slot::new(String::new()) }; Cpu::COUNT];
/// Every higher level: a level that preempts one formatting here finds the
/// line taken.
static HIGH: [Slot; Cpu::COUNT] = [const { Slot::new(String::new()) }; Cpu::COUNT];

/// Written in place of a line whose context found its buffer taken.
pub const NESTED_MARK: &str = "[CONSOLE-NESTED]\n";
static NESTED: AtomicU32 = AtomicU32::new(0);

/// Lines replaced by [`NESTED_MARK`] since boot.
pub fn nested_lines() -> u32 {
    NESTED.load(Ordering::Relaxed)
}

/// The CLIC's encoding of interrupt level 1, the lowest a level field can
/// hold for an interrupt and what `mintthresh` takes to mask level 1
/// (esp-hal's `clic.rs`).
const CLIC_LEVEL_1: usize = 0x1F;

/// `f` on the calling context's line buffer, or `None` if it is taken.
///
/// The context is the level of the handler running, `mintstatus.mil`: 0 in a
/// thread, also inside a critical section (that raises `mintthresh`, not
/// `mil`). A thread masks level 1 while it formats, which also holds off
/// esp-rtos's task switch, so neither can take its line.
fn with_line<R>(f: impl FnOnce(&mut String<LINE_CAP>) -> R) -> Option<R> {
    let core = Cpu::current() as usize;
    let status: usize;
    // SAFETY: reads `mintstatus` (0xfb1), touches no memory.
    unsafe { core::arch::asm!("csrr {0}, 0xfb1", out(reg) status, options(nomem, nostack)) };
    match clic_level((status >> 24) & 0xFF) {
        0 => {
            let saved: usize;
            // SAFETY: reads `mintthresh` (0x347), touches no memory.
            unsafe { core::arch::asm!("csrr {0}, 0x347", out(reg) saved, options(nomem, nostack)) };
            // Only ever raised, and restored as it was: a critical section's
            // higher threshold stays in force.
            let masked = saved.max(CLIC_LEVEL_1);
            // SAFETY: raises the threshold to mask level 1, restored below.
            unsafe { core::arch::asm!("csrw 0x347, {0}", in(reg) masked, options(nomem, nostack)) };
            let r = LOW[core].with(f);
            // SAFETY: restores the threshold read above.
            unsafe { core::arch::asm!("csrw 0x347, {0}", in(reg) saved, options(nomem, nostack)) };
            r
        }
        1 => LOW[core].with(f),
        _ => HIGH[core].with(f),
    }
}

/// The interrupt level a CLIC level field encodes, 0 for none, decoded as
/// esp-hal's `clic.rs` `bits_to_prio` does.
const fn clic_level(bits: usize) -> usize {
    if bits < CLIC_LEVEL_1 { 0 } else { (bits >> 5) + 1 }
}

struct Logger;

impl Log for Logger {
    fn enabled(&self, meta: &Metadata) -> bool {
        use core::sync::atomic::Ordering::Relaxed;
        // Fast path, and the only one production takes.
        if meta.level() <= level_from_u8(DEFAULT_LEVEL.load(Relaxed)) {
            return true;
        }
        if !HAS_DIRECTIVES.load(Relaxed) {
            return false;
        }
        meta.level() <= filter_for(meta.target())
    }

    fn log(&self, record: &Record) {
        if !self.enabled(record.metadata()) {
            return;
        }
        let pushed = with_line(|line| {
            // Format WITHOUT the newline, then guarantee termination: at 160
            // bytes `writeln!` dropped the `\n` first, so an over-long record
            // merged into the next one. `m5stack-core` states the same rule.
            line.clear();
            let _ = write!(line, "{}: {}", record.level(), record.args());
            while line.len() + 1 > LINE_CAP {
                let _ = line.pop();
            }
            let _ = line.push('\n');
            RING.lock(|r| r.borrow_mut().push(line.as_bytes()));
        });
        if pushed.is_none() {
            NESTED.fetch_add(1, Ordering::Relaxed);
            RING.lock(|r| r.borrow_mut().push(NESTED_MARK.as_bytes()));
        }
        DRAIN.signal(());
    }

    fn flush(&self) {}
}

static LOGGER: Logger = Logger;

/// Register the `log` backend. Safe to call before the drain task exists —
/// lines accumulate in the ring.
///
/// `spec` is `env_logger`-style: a bare level plus optional `target=level`
/// directives, longest prefix wins — `info,oxicharge_hlc=debug`. Filtering was
/// whole-binary before, so raising it to see one module also unmuted
/// `esp-rtos`'s per-task-switch tracing, which overruns the ring.
pub fn init(spec: &'static str) {
    use core::sync::atomic::Ordering::Relaxed;
    SPEC_LEN.store(spec.len(), Relaxed);
    SPEC_PTR.store(spec.as_ptr() as usize, Relaxed);

    let mut default = LevelFilter::Info;
    let mut directives = false;
    let mut max = LevelFilter::Info;
    for directive in spec.split(',') {
        match directive.split_once('=') {
            None => default = level_of(directive.trim()).unwrap_or(default),
            Some(_) => directives = true,
        }
        let level = directive.split_once('=').map_or(directive, |(_, l)| l);
        if let Some(l) = level_of(level.trim())
            && l > max
        {
            max = l;
        }
    }
    DEFAULT_LEVEL.store(default as u8, Relaxed);
    HAS_DIRECTIVES.store(directives, Relaxed);

    let _ = log::set_logger(&LOGGER);
    // Global gate = the loudest level any directive asks for; per-target
    // narrowing happens in `enabled`.
    log::set_max_level(max);
    let _ = Level::Error;
}

/// Written once in [`init`] before any task logs; reads are relaxed and see
/// either null (pre-init, treated as `info`) or the final value.
static SPEC_PTR: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
static SPEC_LEN: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);
/// Level of the spec's bare directive, answered without touching the string.
static DEFAULT_LEVEL: core::sync::atomic::AtomicU8 = core::sync::atomic::AtomicU8::new(3);
/// Whether any `target=level` directive exists. With none (production
/// `"info"`), `enabled` is one relaxed load and a compare.
static HAS_DIRECTIVES: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

fn spec() -> &'static str {
    use core::sync::atomic::Ordering::Relaxed;
    let ptr = SPEC_PTR.load(Relaxed) as *const u8;
    if ptr.is_null() {
        return "info";
    }
    // SAFETY: written once in `init` from a `&'static str`; never mutated.
    unsafe { core::str::from_utf8_unchecked(core::slice::from_raw_parts(ptr, SPEC_LEN.load(Relaxed))) }
}

fn level_from_u8(v: u8) -> LevelFilter {
    match v {
        0 => LevelFilter::Off,
        1 => LevelFilter::Error,
        2 => LevelFilter::Warn,
        3 => LevelFilter::Info,
        4 => LevelFilter::Debug,
        _ => LevelFilter::Trace,
    }
}

fn level_of(s: &str) -> Option<LevelFilter> {
    match s.as_bytes() {
        b"off" => Some(LevelFilter::Off),
        b"error" => Some(LevelFilter::Error),
        b"warn" => Some(LevelFilter::Warn),
        b"info" => Some(LevelFilter::Info),
        b"debug" => Some(LevelFilter::Debug),
        b"trace" => Some(LevelFilter::Trace),
        _ => None,
    }
}

/// Longest matching `target=level` prefix wins; the bare directive is the
/// fallback.
fn filter_for(target: &str) -> LevelFilter {
    let mut best = LevelFilter::Info;
    let mut best_len = 0;
    for directive in spec().split(',') {
        match directive.split_once('=') {
            None => {
                if best_len == 0 {
                    best = level_of(directive.trim()).unwrap_or(LevelFilter::Info);
                }
            }
            Some((prefix, level)) => {
                let prefix = prefix.trim();
                if target.starts_with(prefix)
                    && prefix.len() > best_len
                    && let Some(l) = level_of(level.trim())
                {
                    best = l;
                    best_len = prefix.len();
                }
            }
        }
    }
    best
}

#[cfg(feature = "console-serial")]
#[expect(
    clippy::expect_used,
    reason = "the config is a constant 115 200 Bd that UART0 achieves, so an Err is a BSP defect to stop on at boot, not a runtime condition"
)]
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
        // In this task's static storage, not on a stack.
        let mut tmp = [0u8; 256];
        let mut mark = [0u8; MARKER_CAP];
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
                let marker = drop_marker(lost, &mut mark);
                TAP.feed(marker);
                let _ = tx.write_all(marker).await;
            }
            if n == 0 {
                break;
            }
            TAP.feed(&tmp[..n]);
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
    // Taken only by the other core's panic, which then leaves the drain to
    // this one.
    let _ = FLUSH.with(|f| {
        loop {
            let (lost, n) = RING.lock(|r| {
                let mut r = r.borrow_mut();
                (r.take_dropped(), r.pop_slice(&mut f.chunk))
            });
            if lost > 0 {
                // A panic during a burst is exactly when the ring overruns, so
                // this is the path where the marker is most likely to be
                // needed.
                push(&mut tx, drop_marker(lost, &mut f.mark));
            }
            if n == 0 {
                break;
            }
            push(&mut tx, &f.chunk[..n]);
        }
    });
    // No `tx.flush()`: the driver's flush waits for transmit-done without a
    // bound, and from the second core it never returns -- a panic there then
    // hung the board after its message. The panic path drains the FIFO with a
    // bound of its own (`wait_for_tx_idle`) before it resets.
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
    let _ = FLUSH.with(|f| {
        loop {
            let (lost, n) = RING.lock(|r| {
                let mut r = r.borrow_mut();
                (r.take_dropped(), r.pop_slice(&mut f.chunk))
            });
            if lost > 0 && !push(drop_marker(lost, &mut f.mark)) {
                return;
            }
            if n == 0 {
                break;
            }
            if !push(&f.chunk[..n]) {
                return;
            }
        }
    });
}

/// What a blocking drain moves through: static, so the panic path that needs
/// it holds nothing on the stack it is reporting from.
#[cfg(feature = "console-serial")]
struct FlushBuf {
    chunk: [u8; 256],
    mark: [u8; MARKER_CAP],
}

#[cfg(feature = "console-serial")]
static FLUSH: Claimed<FlushBuf> = Claimed::new(FlushBuf { chunk: [0; 256], mark: [0; MARKER_CAP] });

/// No serial transport: nothing to flush.
///
/// # Safety
///
/// Trivially safe — there is nothing to write. The signature matches the
/// serial build so callers do not need a `cfg`.
#[cfg(not(feature = "console-serial"))]
pub unsafe fn flush_blocking() {}

/// Bring the console up (`log` backend + transport + drain).
#[must_use]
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
            // `SerialResources` is uninhabited here, so this is never `Some`.
            if let Some(res) = cfg.serial {
                match res {}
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
    // The breadcrumb FIRST, before anything that needs a working transport.
    // The print below is best-effort — it needs a console that is up, wired and
    // being watched — whereas the crumb only needs RTC RAM, so a fault during
    // early bring-up or with nobody attached is still reported on the next
    // boot. Ordering it after the flush would make the durable record depend on
    // the fragile one.
    //
    // A short `String` here rather than the ring: this is the digest input, and
    // it only has to identify the fault, not carry it. The ring still gets the
    // full message immediately below.
    //
    // The first panic owns it. A second, on the other core or raised inside
    // the first one's formatting, keeps the first one's crumb.
    let _ = PANIC_DIGEST.with(|digest_src| {
        digest_src.clear();
        let _ = write!(digest_src, "{info}");
        write_panic_crumb(info, digest_src.as_str());
    });

    // Straight into the ring, not via a fixed `String`. A panic message is
    // exactly the case where the tail matters -- an exception carries its name
    // and PC at the end -- and formatting through a 160-byte buffer silently
    // truncated it, leaving "[ProCpu] Exception '" and nothing else.
    let _ = writeln!(RingWriter, "[PANIC] {info}");
    // SAFETY: this is the panic path. It never returns, so the executor will
    // not run again and nothing can be stalled or torn by taking the
    // transmitter here.
    unsafe { flush_blocking() };

    // Wait for the transmitter to actually empty before resetting. The flush
    // above hands bytes to the UART; at 115200 a full 128-byte FIFO is ~11 ms
    // still in flight, and resetting into that truncates exactly the tail this
    // handler goes out of its way to preserve. Bounded, because a wedged
    // transmitter must not turn a panic into a hang.
    #[cfg(feature = "console-serial")]
    wait_for_tx_idle();

    // Reset rather than spin, and this is a deliberate behaviour change.
    //
    // Halting leaves the fault visible only to whoever was already watching the
    // console. Everyone else finds a board that is simply silent — and the
    // breadcrumb written above cannot help them either, because the only way to
    // revive a halted board is an external `EN` pulse or a power cycle, and
    // both are POWERON resets that clear LP SRAM. Measured on the rig: after an
    // `EN` reset the crumb is gone and the next boot reports a clean start. So
    // with a spin loop, `markers::PREV_PANIC` can never be emitted — which is
    // how it came to be declared and never used.
    //
    // A software reset keeps the RTC domain powered, so the crumb survives and
    // the next boot reports it. Nothing is lost: the `[PANIC]` line has already
    // gone out in full, and the fault is now reported TWICE — once live, once
    // durably.
    //
    // The cost is that firmware which panics on every boot reboots on every
    // boot instead of sitting still. That is visible and self-describing (each
    // cycle prints both lines) rather than a silent wedge, and a board in a
    // loop can still be flashed: `espflash` drives the ROM downloader over
    // DTR/RTS regardless of what the application is doing.
    esp_hal::system::software_reset()
}

/// The breadcrumb's digest input: never on the panicking stack.
static PANIC_DIGEST: Claimed<String<160>> = Claimed::new(String::new());

/// Spin until UART0's transmit FIFO has drained, or a bounded number of tries.
///
/// Only for the panic path, and only because a reset follows it. `Ok(())` is
/// not reported: there is nothing a caller could do differently, and a
/// transmitter that never empties must not stop the reset from happening.
#[cfg(feature = "console-serial")]
fn wait_for_tx_idle() {
    // SAFETY: the console owns UART0 for the life of the program, and this runs
    // only on the terminal panic path.
    let uart = unsafe { &*esp32s31::UART0::PTR };
    // ~128 bytes at 115200 is about 11 ms; this ceiling is far past that and is
    // reached only by a transmitter that is not moving at all.
    // An empty FIFO is not an idle line: the shifter still holds the last
    // byte, and a reset taken then cuts the tail off the message. Wait for the
    // transmitter's state machine too, under the same ceiling.
    for _ in 0..1_000_000u32 {
        if uart.status().read().txfifo_cnt().bits() == 0 && uart.fsm_status().read().st_utx_out().bits() == 0 {
            return;
        }
        core::hint::spin_loop();
    }
}

/// Compatibility no-op (m5stack-core has the same).
pub fn enable_async() {}

// ---- RTC-persistent panic breadcrumb ----
//
// Why this exists at all, given `on_panic` already prints `[PANIC] …`: that
// print needs a console. It is best-effort and it is gone the moment the
// transport is not up yet, not wired, or not being watched — which is exactly
// the case for a fault during early bring-up, or one that happens while nobody
// is attached. The breadcrumb survives the reset instead and is reported on the
// NEXT boot, when a console certainly exists.
//
// `markers::PREV_PANIC` was declared for this and nothing ever emitted it,
// because `take_panic_breadcrumb` returned `None` unconditionally. A marker the
// harness greps for that firmware never writes is a check that cannot fire.

/// Marks a written crumb, distinguishing a real breadcrumb from uninitialised
/// RTC RAM after a cold boot or power cycle.
const CRUMB_MAGIC: u32 = 0x6B31_C0DE;

// Word layout in the RTC-fast persistent array.
const CRUMB_MAGIC_IDX: usize = 0;
const CRUMB_REASON_IDX: usize = 1;
const CRUMB_FILE_PTR_IDX: usize = 2;
const CRUMB_FILE_LEN_IDX: usize = 3;

/// Breadcrumb in RTC-fast RAM as `[magic, reason, file_ptr, file_len]`.
///
/// `#[ram(unstable(rtc_fast, persistent))]` puts it in LP SRAM and keeps it out
/// of the data-init that runs on a warm reset, which is the whole point: the
/// value has to outlive the reset that follows the panic. The S31 has that
/// region — `esp32s31/memory.x` defines `RTC_FAST` at `0x2E000000` (32 KB, "LP
/// SRAM, persists over deep sleep") and `esp32s31.x` includes `rtc_fast.x`.
///
/// A `[u32; 4]` rather than a struct because esp-hal's persistent section
/// requires `Persistable`, implemented for primitive arrays. `usize` is 32-bit
/// here, so a `.rodata` `&str` pointer and its length each fit a `u32`. The
/// pointer is safe to reconstruct because a crumb only survives a **warm**
/// reset of the **same** image — a new image re-initialises the region's magic
/// check by not matching it.
#[esp_hal::ram(unstable(rtc_fast, persistent))]
static mut PANIC_CRUMB: [u32; 4] = [0; 4];

/// A panic breadcrumb recovered from the previous run: `location` is the panic
/// site's file, `reason` a 32-bit digest of the message.
///
/// A digest rather than the message itself because the message is built at
/// runtime and does not live in `.rodata`, so there is no pointer that stays
/// valid across the reset. The digest is enough to answer "is this the same
/// fault as last time?", which is what a repeated crash needs.
pub struct PanicCrumb {
    pub location: &'static str,
    pub reason: u32,
}

/// FNV-1a 32-bit digest of the panic message.
fn reason_digest(s: &str) -> u32 {
    let mut h: u32 = 0x811c_9dc5;
    for &b in s.as_bytes() {
        h ^= u32::from(b);
        h = h.wrapping_mul(0x0100_0193);
    }
    h
}

/// Record the breadcrumb before halting. Called by [`on_panic`].
fn write_panic_crumb(info: &core::panic::PanicInfo<'_>, msg: &str) {
    let (file_ptr, file_len) = info.location().map_or((0, 0), |l| (l.file().as_ptr() as usize, l.file().len()));
    let mut crumb = [0u32; 4];
    crumb[CRUMB_MAGIC_IDX] = CRUMB_MAGIC;
    crumb[CRUMB_REASON_IDX] = reason_digest(msg);
    crumb[CRUMB_FILE_PTR_IDX] = crate::usize_to_u32(file_ptr);
    crumb[CRUMB_FILE_LEN_IDX] = crate::usize_to_u32(file_len);
    // Taking the raw pointer needs no `unsafe` in edition 2024; writing through
    // it does, so the block covers exactly the operation that earns it.
    let ptr = &raw mut PANIC_CRUMB;
    // SAFETY: the panic path is single-threaded and terminal — nothing else
    // runs again in this boot. The only other access is
    // `take_panic_breadcrumb`, at boot before any task is spawned. `ptr` is
    // derived from a `static`, so it is aligned, non-null and valid for the
    // whole program.
    unsafe { ptr.write(crumb) };
}

/// Read and clear the previous run's panic breadcrumb, if any.
///
/// Call **once** at boot, before [`install`], and log the result behind
/// [`markers::PREV_PANIC`] — that read-back is the whole contract. Returns
/// `None` on a clean boot, and on every call after the first, so a fault is
/// reported exactly once rather than on every boot until it is power-cycled
/// away.
pub fn take_panic_breadcrumb() -> Option<PanicCrumb> {
    // SAFETY: called once at boot before any task runs, so there is no
    // concurrent access; the pointer is to a `static` that is always valid.
    unsafe {
        let ptr = &raw mut PANIC_CRUMB;
        let c = ptr.read();
        if c[CRUMB_MAGIC_IDX] != CRUMB_MAGIC {
            return None;
        }
        // Cleared in place, so the crumb is reported exactly once.
        (*ptr)[CRUMB_MAGIC_IDX] = 0;
        let file_ptr = c[CRUMB_FILE_PTR_IDX] as usize;
        let location = if file_ptr == 0 {
            "?"
        } else {
            core::str::from_utf8_unchecked(core::slice::from_raw_parts(
                file_ptr as *const u8,
                c[CRUMB_FILE_LEN_IDX] as usize,
            ))
        };
        Some(PanicCrumb { location, reason: c[CRUMB_REASON_IDX] })
    }
}
