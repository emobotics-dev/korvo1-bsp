// SPDX-License-Identifier: MIT OR Apache-2.0
//! The real [`crate::listen::Source`]: the console tty, owned for the run and
//! released by `Drop`.
//!
//! Boundary: **getting bytes off a tty.** Deciding what they mean fails that
//! sentence ([`crate::report`]), and so does deciding when to stop waiting
//! ([`crate::listen`]).
//!
//! `conventions/testing.md` §8.1 wants release on every exit path including
//! panic. Here the descriptor is owned by a value, so that is structural rather
//! than remembered — the entire argument for the harness being in Rust. An
//! orphaned reader holding a tty, so the next run reports "Device or resource
//! busy" while a live board looks dead, is the tooling failure this removes.
//!
//! The read timeout is the kernel's: termios `VMIN = 0`, `VTIME = t`. `VTIME`
//! is fixed at configure time and in deciseconds, so it is set small once and
//! [`SerialSource::read_available`] loops until the caller's budget is spent.
//! That loop is not the poll §1 bans — the thread is blocked *in the kernel on
//! the port*, and a byte returns it immediately; `t` governs only how often we
//! wake while the board is **silent**.
//!
//! Termios is set with `tcsetattr` (through `nix`) on the descriptor just
//! opened, not with a serial crate (a second port abstraction with its own idea
//! of a baud rate) and not with `stty`: a new port starts cooked with **echo
//! on**, and starting a process to switch that off left milliseconds in which
//! the board's backlog came straight back to it as console commands. A board
//! logging `WARN` reset itself on every open that way, `R` being its reset
//! verb.
//!
//! ## Why this board makes the ownership argument easy
//!
//! The Korvo-1's console is a **CP2102N**, a separate chip from the ESP32-S31.
//! Resetting the SoC does not re-enumerate the bridge, so the descriptor stays
//! valid across a reset and there is no window in which the harness is not
//! listening. A board whose console is the SoC's own USB peripheral cannot have
//! that; here it is free, and [`crate::board::Reset::SerialLines`] is built on
//! it.

use std::{
    fs::{self, File, OpenOptions},
    io::{self, Read, Write},
    os::{
        fd::AsRawFd,
        unix::fs::{FileTypeExt, OpenOptionsExt},
    },
    sync::{
        Arc, Condvar, Mutex,
        atomic::{AtomicBool, Ordering},
    },
    time::{Duration, Instant},
};

use nix::sys::termios::{self, BaudRate, ControlFlags, LocalFlags, SetArg, SpecialCharacterIndices};

use crate::listen::Source;

/// The console baud rate `korvo1-bsp` brings UART0 up at.
///
/// Must stay equal to the `with_baudrate(115_200)` in
/// `korvo1_bsp::io::console::install_serial`. It is also the CP2102N default
/// and what `espflash monitor` expects, so all three agree by construction
/// rather than by coincidence.
pub const CONSOLE_BAUD: u32 = 115_200;

/// How long a silent read blocks before returning empty, in deciseconds
/// (termios `VTIME`). 1 = 100 ms: frequent enough that a deadline is honoured
/// promptly, rare enough to be free. Only reached when the board says nothing.
const VTIME_DECISECONDS: u8 = 1;

// Pinned at compile time, not in a test: `VTIME` is a `u8` of DECIseconds and
// termios truncates silently, so a later "make it 2 seconds" edit writing `20`
// would wrap to 2 s — or `200` to nothing — and quietly change the heartbeat
// with every test still green. A build error is the right place to find that.
// (A runtime `assert!` on a `const` is a tautology, which clippy says plainly.)
const _: () = assert!(VTIME_DECISECONDS >= 1, "0 means a blocking read with no timeout at all");
const _: () = assert!(VTIME_DECISECONDS <= 10, "beyond ~1 s a deadline stops being honoured promptly");

/// An owned serial port. Closes on drop, on every path.
#[derive(Debug)]
pub struct SerialSource {
    port: File,
    path: String,
}

impl SerialSource {
    /// Open `path` raw at `baud` and configure a kernel read timeout.
    ///
    /// # Errors
    /// If the port cannot be opened, or its termios cannot be set.
    /// Both are terminal for a run: a port that cannot be configured cannot be
    /// trusted to deliver bytes intact.
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        // Refuse if ANYTHING else holds this port: two readers split the byte
        // stream and both see holes. `BoardLock` cannot see a stray
        // `espflash monitor`, and `std` has no `flock`, so this is §8.1's other
        // half — detect the holder and refuse, naming it, never reclaiming it.
        if let Some((pid, cmd)) = Self::holder(path) {
            return Err(io::Error::new(
                io::ErrorKind::AddrInUse,
                format!(
                    "{path} is already open by pid {pid} ({cmd}).\n\
                     Two readers split the byte stream and both see holes, so this refuses \
                     rather than corrupting the run.\n\
                     NOT killing it — it may be another run, an `espflash monitor`, or your own \
                     capture. To free it: kill {pid}"
                ),
            ));
        }
        // OPEN FIRST, CONFIGURE SECOND, in the very next call. A new port is
        // cooked with **echo on**, which types the board's own log back at it
        // and can issue console commands nobody typed; configuring from a
        // second process (`stty`) left milliseconds for that, widest right
        // after a reset, when the identity and a backlog are in flight.
        //
        // `io::Error`'s Display is bare, so the path is added: a failure that
        // does not name the port sends the reader to the wrong board.
        let port = OpenOptions::new()
            .read(true)
            .write(true)
            .open(path)
            .map_err(|e| io::Error::new(e.kind(), format!("{path}: {e}")))?;
        Self::configure(&port, path, baud)?;
        Ok(Self { port, path: path.to_string() })
    }

    /// Put the port in the exact discipline a capture needs.
    ///
    /// Without `clocal` a read can block or hang up on carrier. Without
    /// `-hupcl`, **closing** the port lowers DTR — which on this board's
    /// auto-reset circuit drives `IO0` — so an ordinary close could leave the
    /// chip strapped for the ROM downloader on its next reset. `-crtscts`
    /// disables hardware flow control, which the BSP's UART0 config does not
    /// enable.
    fn configure(port: &File, path: &str, baud: u32) -> io::Result<()> {
        let speed = speed(baud).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, format!("{path}: no termios speed for {baud}"))
        })?;
        let mut t = termios::tcgetattr(port).map_err(|e| os(path, "tcgetattr", e))?;
        termios::cfmakeraw(&mut t);
        t.local_flags.remove(LocalFlags::ECHOE | LocalFlags::ECHOK | LocalFlags::ECHOCTL | LocalFlags::ECHOKE);
        t.control_flags.insert(ControlFlags::CLOCAL | ControlFlags::CREAD);
        t.control_flags.remove(ControlFlags::HUPCL | ControlFlags::CRTSCTS);
        t.control_chars[SpecialCharacterIndices::VMIN as usize] = 0;
        t.control_chars[SpecialCharacterIndices::VTIME as usize] = VTIME_DECISECONDS;
        termios::cfsetspeed(&mut t, speed).map_err(|e| os(path, "cfsetspeed", e))?;
        termios::tcsetattr(port, SetArg::TCSANOW, &t).map_err(|e| os(path, "tcsetattr", e))
    }

    /// Find a process holding `path` open, by walking `/proc/*/fd`.
    ///
    /// Read-only: it never signals anything it finds. Skips our own pid so a
    /// re-open within one run is not mistaken for contention.
    ///
    /// **Compares canonical paths.** Boards are addressed by their stable
    /// `/dev/serial/by-id/...` symlink, but `/proc/<pid>/fd/<n>` always
    /// resolves to the real device node — so a literal string comparison
    /// would find no holder for any board, ever, and this refusal would
    /// silently stop refusing. The failure it prevents (two readers splitting
    /// one byte stream, both seeing holes) is silent too, which is what makes a
    /// silently-disabled check the wrong kind of bug to have.
    fn holder(path: &str) -> Option<(u32, String)> {
        let me = std::process::id();
        let want = fs::canonicalize(path).unwrap_or_else(|_| path.into());
        for entry in fs::read_dir("/proc").ok()?.flatten() {
            let pid: u32 = match entry.file_name().to_string_lossy().parse() {
                Ok(p) => p,
                Err(_) => continue,
            };
            if pid == me {
                continue;
            }
            let Ok(fds) = fs::read_dir(entry.path().join("fd")) else { continue };
            for fd in fds.flatten() {
                if fs::read_link(fd.path()).is_ok_and(|t| t == want) {
                    let cmd = fs::read_to_string(format!("/proc/{pid}/cmdline")).map_or_else(
                        |_| "unknown".to_string(),
                        |c| c.split('\0').filter(|s| !s.is_empty()).collect::<Vec<_>>().join(" "),
                    );
                    return Some((pid, cmd));
                }
            }
        }
        None
    }

    /// The device this is attached to — for error messages that name the port
    /// rather than leaving the reader to guess which board failed.
    #[must_use]
    pub fn path(&self) -> &str {
        &self.path
    }

    /// Send bytes to the board over UART0 RX.
    ///
    /// # Errors
    /// If the write fails — a vanished port, typically.
    pub fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.port.write_all(bytes)?;
        self.port.flush()
    }

    /// Is the device at `path` back and usable?
    ///
    /// **Openable, not merely present**: after a re-enumeration the node
    /// reappears in `devtmpfs` a moment before the endpoint will accept an
    /// `open`, so an existence check passes and the `open` after it fails.
    ///
    /// ## Read-only about the PORT, not about the STREAM
    ///
    /// **Never poll this in front of a reader.** An open submits read URBs and
    /// the close discards whatever they fetched, so a poll loop consumes the
    /// very bytes it causes to arrive — including the identity, which lands
    /// early in the boot. Where something wants those bytes, open for real and
    /// let a failed open be the signal (see [`open_when_back`]). This is the
    /// right probe only where nothing wants the stream: a character-device
    /// check, or waiting for a board to become addressable by `espflash`.
    ///
    /// # Errors
    /// A string naming what was wrong — absent, not a character device, or not
    /// yet openable — since that is what a bounded wait reports on giving up.
    pub fn openable(path: &str) -> Result<(), String> {
        let meta = fs::metadata(path).map_err(|e| format!("{path}: {e}"))?;
        if !meta.file_type().is_char_device() {
            return Err(format!("{path} exists but is not a character device"));
        }
        OpenOptions::new().read(true).open(path).map(|_| ()).map_err(|e| format!("{path} not yet openable: {e}"))
    }
}

/// The state of the two tty control lines an ESP32's auto-reset circuit is
/// wired to.
///
/// `RTS` and `DTR` drive `EN` (reset) and `IO0` (boot mode) through a
/// two-transistor circuit that **cancels when both are asserted** — which is
/// what stops an ordinary terminal, raising both on open, from resetting the
/// board. The lines can only be reasoned about together, hence one value rather
/// than two setters.
///
/// | `rts` | `dtr` | `EN`  | `IO0` | effect                       |
/// |-------|-------|-------|-------|------------------------------|
/// | false | false | high  | high  | running, normal boot         |
/// | true  | false | LOW   | high  | held in reset, will run app  |
/// | false | true  | high  | LOW   | download mode on next release|
/// | true  | true  | high  | high  | cancelled — nothing happens  |
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ControlLines {
    pub rts: bool,
    pub dtr: bool,
}

impl ControlLines {
    /// Neither line asserted: `EN` and `IO0` both released, so the chip runs.
    pub const IDLE: Self = Self { rts: false, dtr: false };

    /// `RTS` alone: `EN` low, `IO0` **high**.
    ///
    /// The `IO0` half is the one that matters. Asserting `DTR` here would pull
    /// `IO0` low and the chip would come out of reset in the ROM **download
    /// mode** instead of running the application — a board that then sits
    /// silent, looking for all the world like an image that fails to boot.
    /// That is the failure `board::reset_lines_sequence`'s test pins.
    pub const RESET: Self = Self { rts: true, dtr: false };
}

/// Anything whose tty control lines can be driven.
///
/// Two things can: the [`DrainedSource`] the harness is already **holding** —
/// which is the whole point, since driving the lines from the attached handle
/// is what removes the release-and-race — and a [`ControlPort`] opened purely
/// for the purpose when nothing is attached.
///
/// A trait rather than an inherent method so the reset *sequence* — which lines
/// in which order, held for how long — can be unit-tested on the host against a
/// recorder. The sequence is the part that can be wrong in a way that costs a
/// bench session; the ioctl is the part that either works or returns `EINVAL`.
pub trait LineControl {
    /// Drive both lines to `want`, together.
    ///
    /// # Errors
    /// If the descriptor is not a tty, or the ioctl fails.
    fn set_control_lines(&self, want: ControlLines) -> io::Result<()>;
}

/// Drive `port`'s `RTS`/`DTR` to `want` in **one** `TIOCMSET`.
///
/// Read-modify-write rather than `TIOCMBIS`/`TIOCMBIC`, for two reasons that
/// both matter on the reset path:
///
/// - **Together.** Set-then-clear would pass through an intermediate state, and
///   on the cancelling circuit above the intermediate states are precisely the
///   ones that pull `EN` or `IO0`. A single `TIOCMSET` cannot glitch the board
///   into download mode between two ioctls.
/// - **Only these two.** The word also carries `CTS`, `DSR`, `CD`, `RI`; a
///   blind `TIOCMSET` of a constructed word would assert or clear whatever else
///   the driver had in there.
fn set_control_lines(port: &File, want: ControlLines) -> io::Result<()> {
    let fd = port.as_raw_fd();
    let mut bits: libc::c_int = 0;

    // SAFETY: `fd` is borrowed from `port`, which is alive for this whole
    // function, so the descriptor is open and owned throughout. `TIOCMGET` and
    // `TIOCMSET` each take exactly one `*mut c_int` / `*const c_int`, and
    // `bits` is a live, correctly-typed, correctly-aligned local of that type.
    // Neither request retains the pointer past the call.
    #[allow(unsafe_code, reason = "std exposes no modem-line control; see the manifest")]
    let read = unsafe { libc::ioctl(fd, libc::TIOCMGET, &raw mut bits) };
    if read < 0 {
        return Err(io::Error::last_os_error());
    }

    for (line, on) in [(libc::TIOCM_RTS, want.rts), (libc::TIOCM_DTR, want.dtr)] {
        if on {
            bits |= line;
        } else {
            bits &= !line;
        }
    }

    // SAFETY: as above; `bits` is now the full word read back with only the two
    // requested bits changed, so nothing else in it is invented.
    #[allow(unsafe_code, reason = "std exposes no modem-line control; see the manifest")]
    let wrote = unsafe { libc::ioctl(fd, libc::TIOCMSET, &raw const bits) };
    if wrote < 0 {
        return Err(io::Error::last_os_error());
    }
    Ok(())
}

/// How long a device that has just appeared may still refuse to open.
///
/// A **settling** window, not a discovery one: the node is already there, and
/// what is being waited out is the driver finishing with it. `openable`'s docs
/// record the gap. Bounded and short, unlike the arrival itself, which is
/// unbounded and therefore waited for as an event.
const SETTLE_BUDGET: Duration = Duration::from_millis(500);

/// How often to retry the open inside [`SETTLE_BUDGET`].
const SETTLE_GAP: Duration = Duration::from_millis(20);

/// Wake on `dir` gaining or changing an entry, rather than asking repeatedly.
///
/// The watch is registered before the caller's first look, so an arrival
/// between that look and the wait cannot be missed.
///
/// The reader lives on its own thread because `inotify`'s blocking read has no
/// deadline, and a timed wait is what the caller needs; the channel supplies
/// one via `recv_timeout`. The thread ends when the receiver is dropped and a
/// further event wakes it — so it may outlive the wait, parked, until the next
/// device event or process exit. Acceptable for a CLI that flashes a handful of
/// times; it holds one fd and no lock.
fn watch(dir: &std::path::Path) -> io::Result<std::sync::mpsc::Receiver<()>> {
    use inotify::{Inotify, WatchMask};

    let inotify = Inotify::init()?;
    inotify.watches().add(dir, WatchMask::CREATE | WatchMask::MOVED_TO | WatchMask::ATTRIB)?;
    let (tx, rx) = std::sync::mpsc::channel();
    std::thread::spawn(move || {
        let mut inotify = inotify;
        let mut buf = [0u8; 4096];
        while inotify.read_events_blocking(&mut buf).is_ok() {
            if tx.send(()).is_err() {
                return;
            }
        }
    });
    Ok(rx)
}

/// Open `path` as soon as the device is back, woken by the kernel.
///
/// The one condition this crate cannot observe with `std` alone — a USB node
/// reappearing — and `conventions/testing.md` §1 says to make it observable
/// rather than poll it. So arrival is an **inotify event** on the directory
/// holding `path`, not a question asked twenty times a second.
///
/// On a Korvo-1 this is reached only after `espflash` has had the port: the
/// CP2102N does not re-enumerate when the SoC resets, so the default reset
/// route never loses the device at all and returns here immediately.
///
/// Two different waits, deliberately not merged: arrival is unbounded and is
/// waited for as an event; the driver settling afterwards is bounded in
/// milliseconds and is retried, because the node exists by then and there is no
/// second event to wait for.
///
/// # Errors
/// If the watch cannot be set up, or the device never becomes openable within
/// `budget` — naming which of the two it was.
pub fn open_when_back(path: &str, baud: u32, budget: Duration) -> Result<DrainedSource, String> {
    let deadline = Instant::now() + budget;
    let dir = std::path::Path::new(path).parent().unwrap_or_else(|| std::path::Path::new("/dev"));
    // Registered BEFORE the first attempt below: otherwise a device that comes
    // back in between is missed and this waits out the whole budget for an
    // event that has already happened.
    let events = watch(dir).map_err(|e| format!("cannot watch {} for {path} to return: {e}", dir.display()))?;

    loop {
        // Present already, or newly announced: give the driver its bounded
        // settling window before concluding anything.
        let settle = Instant::now() + SETTLE_BUDGET.min(deadline.saturating_duration_since(Instant::now()));
        loop {
            match DrainedSource::open(path, baud) {
                Ok(src) => return Ok(src),
                Err(e) if Instant::now() >= settle => {
                    if Instant::now() >= deadline {
                        return Err(format!("{path} never became openable within {budget:?}: {e}"));
                    }
                    break;
                }
                Err(_) => std::thread::sleep(SETTLE_GAP),
            }
        }
        let left = deadline.saturating_duration_since(Instant::now());
        if left.is_zero() {
            return Err(format!("{path} did not come back within {budget:?}"));
        }
        // Nothing to do until the kernel says something changed.
        let _ = events.recv_timeout(left);
    }
}

/// A handle opened **only** to drive a board's control lines, never to read it.
///
/// For [`crate::board::hard_reset`] when nothing is attached. It deliberately
/// does not read: a second reader on one tty splits the byte stream and both
/// halves see holes, which is the failure [`SerialSource::open`] refuses at
/// length — so this opens the port and reads nothing from it, and is safe to
/// hold alongside an attached [`DrainedSource`] of the same process.
pub struct ControlPort {
    port: File,
}

impl ControlPort {
    /// Open `path` for line control.
    ///
    /// Clears `hupcl` before doing anything else, and that is not tidiness:
    /// with `hupcl` set — the driver's default on a pristine port — **closing**
    /// the descriptor lowers `DTR`, and on the circuit above a `DTR` edge at
    /// close time is another disturbance, arriving *after* this function has
    /// reported the board reset and released it. The caller would be listening
    /// to a boot that is about to be interrupted by one it never asked for.
    ///
    /// It does not touch baud, raw mode or `VMIN`/`VTIME`: those belong to
    /// whoever is capturing, and this may be opened while that capture is live.
    ///
    /// # Errors
    /// If the port cannot be opened, or `hupcl` cannot be cleared.
    pub fn open(path: &str) -> io::Result<Self> {
        // `O_NONBLOCK` because opening a tty **blocks until carrier** unless
        // `clocal` is already set, and `clocal` is one of the things this is
        // here to set — a hang with no output is the worst failure shape
        // available. Nothing is ever read through this descriptor, so
        // non-blocking changes no semantics; `SerialSource` deliberately keeps
        // its own blocking open, since there the flag WOULD change how reads
        // behave.
        let port = OpenOptions::new()
            .read(true)
            .write(true)
            .custom_flags(libc::O_NONBLOCK)
            .open(path)
            .map_err(|e| io::Error::new(e.kind(), format!("{path}: {e}")))?;
        // Applied while we hold the descriptor, for the same reason
        // `SerialSource::open` configures after opening: a setting made by a
        // process that immediately closes the port need not outlive it.
        let mut t = termios::tcgetattr(&port).map_err(|e| os(path, "tcgetattr", e))?;
        t.control_flags.insert(ControlFlags::CLOCAL);
        t.control_flags.remove(ControlFlags::HUPCL);
        termios::tcsetattr(&port, SetArg::TCSANOW, &t).map_err(|e| os(path, "tcsetattr", e))?;
        Ok(Self { port })
    }
}

/// The termios rate for `baud`, for the rates a board's console runs at.
fn speed(baud: u32) -> Option<BaudRate> {
    Some(match baud {
        9_600 => BaudRate::B9600,
        19_200 => BaudRate::B19200,
        38_400 => BaudRate::B38400,
        57_600 => BaudRate::B57600,
        115_200 => BaudRate::B115200,
        230_400 => BaudRate::B230400,
        460_800 => BaudRate::B460800,
        921_600 => BaudRate::B921600,
        1_000_000 => BaudRate::B1000000,
        2_000_000 => BaudRate::B2000000,
        _ => return None,
    })
}

/// An OS error, naming the port and the call.
fn os(path: &str, call: &str, e: nix::Error) -> io::Error {
    let e = io::Error::from(e);
    io::Error::new(e.kind(), format!("{path}: {call}: {e}"))
}

impl LineControl for ControlPort {
    fn set_control_lines(&self, want: ControlLines) -> io::Result<()> {
        set_control_lines(&self.port, want)
    }
}

impl Source for SerialSource {
    fn read_available(&mut self, budget: Duration) -> io::Result<Vec<u8>> {
        let deadline = Instant::now() + budget;
        let mut buf = [0u8; 4096];
        loop {
            match self.port.read(&mut buf) {
                // A kernel read timeout with `VMIN=0` returns 0 bytes rather
                // than an error. Distinguishing that from a real EOF is not
                // possible here and does not need to be: the caller's deadline
                // is what ends the wait either way.
                Ok(0) => {
                    if Instant::now() >= deadline {
                        return Ok(Vec::new());
                    }
                }
                Ok(n) => return Ok(buf[..n].to_vec()),
                Err(e) if e.kind() == io::ErrorKind::Interrupted => {}
                Err(e) => return Err(e),
            }
        }
    }
}

/// A [`Source`] that drains the port **continuously**, on its own thread.
///
/// [`SerialSource`] reads only when someone calls it, and the harness only
/// calls it while waiting for a pattern — so between a match and the next wait
/// nobody is reading, and the board's output accumulates in the kernel's tty
/// buffer. That buffer overflows silently: no error to the reader, no signal to
/// the board.
///
/// The margin is thinner here than on a faster console. At 115200 baud the
/// kernel's default 4 KiB tty buffer is about **350 ms** of continuous output,
/// and `korvo1-bsp`'s own ring is 4 KiB that overwrites its OLDEST bytes with
/// no marker — so a gap in reading costs the earliest lines at both ends of the
/// wire, which is exactly where the identity is.
///
/// So the port is drained by a thread that never stops, and waiting consumes
/// from what it has already collected. The fix is structural: there is no
/// window in which nobody is reading, because reading no longer depends on
/// anyone asking.
pub struct DrainedSource {
    /// Bytes collected so far, oldest first, paired with the condvar the
    /// reader signals. Waiting on the pair rather than polling it is what
    /// keeps `conventions/testing.md` §1 satisfied in-process: the arrival of
    /// a byte IS an event here, unlike a USB node reappearing (see
    /// [`crate::wait`]).
    buf: Arc<(Mutex<Vec<u8>>, Condvar)>,
    /// Set on drop so the reader thread exits rather than leaking per reset.
    stop: Arc<AtomicBool>,
    /// First read error, kept so the next `read_available` can report it
    /// instead of the thread dying silently.
    err: Arc<Mutex<Option<String>>>,
    /// Write side. Separate descriptor: see `open`.
    tx: File,
    path: String,
}

impl DrainedSource {
    /// Open `path` and start draining it immediately.
    ///
    /// # Errors
    /// If the port cannot be opened or configured.
    pub fn open(path: &str, baud: u32) -> io::Result<Self> {
        let src = SerialSource::open(path, baud)?;
        // A second descriptor for writing. The reader thread owns the first and
        // blocks in `read`, so the trigger write cannot share it — and must not
        // wait behind it either. It is also the handle the reset drives its
        // control lines through, for the same reason.
        let tx = src.port.try_clone()?;
        let mut port = src.port;
        let buf = Arc::new((Mutex::new(Vec::new()), Condvar::new()));
        let stop = Arc::new(AtomicBool::new(false));
        let err = Arc::new(Mutex::new(None));
        let (b, s, e) = (Arc::clone(&buf), Arc::clone(&stop), Arc::clone(&err));
        std::thread::spawn(move || {
            let mut chunk = [0u8; 4096];
            while !s.load(Ordering::Relaxed) {
                match port.read(&mut chunk) {
                    // `VMIN=0`/`VTIME` makes a quiet port return 0, not an
                    // error. Keep going: silence is not the end of the stream.
                    Ok(0) => {}
                    Ok(n) => {
                        if let Ok(mut g) = b.0.lock() {
                            g.extend_from_slice(&chunk[..n]);
                            // Wake the waiter the instant bytes exist.
                            b.1.notify_all();
                        }
                    }
                    Err(ref x) if x.kind() == io::ErrorKind::Interrupted => {}
                    Err(x) => {
                        *e.lock().unwrap_or_else(std::sync::PoisonError::into_inner) = Some(x.to_string());
                        // Wake anyone waiting: a dead port must be reported
                        // now, not after their budget
                        // expires on a source that will
                        // never produce another byte.
                        b.1.notify_all();
                        return;
                    }
                }
            }
        });
        Ok(Self { buf, stop, err, tx, path: src.path })
    }

    /// The device path, for errors that must name the board.
    #[must_use]
    pub fn path(&self) -> &str {
        &self.path
    }

    /// Send bytes to the board over UART0 RX.
    ///
    /// # Errors
    /// If the write fails — a vanished port, typically.
    pub fn send(&mut self, bytes: &[u8]) -> io::Result<()> {
        self.tx.write_all(bytes)?;
        self.tx.flush()
    }
}

/// Reset the board **without letting go of it**.
///
/// This is the Korvo-1's structural advantage: the CP2102N is a separate chip
/// from the ESP32-S31, so pulsing `EN` from the descriptor this source already
/// holds restarts the SoC while the console stays open throughout. The reset
/// happens *inside* the capture rather than in a gap between two of them — see
/// [`crate::board::Reset::SerialLines`].
impl LineControl for DrainedSource {
    fn set_control_lines(&self, want: ControlLines) -> io::Result<()> {
        // The write half, deliberately: the reader thread owns the other
        // descriptor and is blocked in `read`, and an ioctl does not need to
        // wait behind it. Both refer to the same tty, so the lines are the same
        // lines.
        set_control_lines(&self.tx, want)
    }
}

impl Drop for DrainedSource {
    fn drop(&mut self) {
        self.stop.store(true, Ordering::Relaxed);
    }
}

impl Source for DrainedSource {
    fn read_available(&mut self, budget: Duration) -> io::Result<Vec<u8>> {
        let deadline = Instant::now() + budget;
        let (lock, arrived) = (&self.buf.0, &self.buf.1);
        let mut g = lock.lock().unwrap_or_else(std::sync::PoisonError::into_inner);
        loop {
            if let Some(e) = self.err.lock().unwrap_or_else(std::sync::PoisonError::into_inner).clone() {
                return Err(io::Error::other(e));
            }
            if !g.is_empty() {
                return Ok(core::mem::take(&mut *g));
            }
            let left = deadline.saturating_duration_since(Instant::now());
            if left.is_zero() {
                return Ok(Vec::new());
            }
            // Blocks until the reader signals, or the budget runs out — no
            // wakeups in between.
            g = arrived.wait_timeout(g, left).unwrap_or_else(std::sync::PoisonError::into_inner).0;
        }
    }
}

#[cfg(test)]
mod tests {
    use std::os::fd::{AsFd, OwnedFd};

    use nix::{
        fcntl::OFlag,
        poll::{self, PollFd, PollFlags, PollTimeout},
        pty,
    };

    use super::*;

    /// A pseudo-terminal: `(controller, the port's path)`. Its controller side
    /// is the board's end of the wire; a new port starts cooked, echo on.
    fn pty() -> (File, String) {
        let controller = pty::posix_openpt(OFlag::O_RDWR | OFlag::O_NOCTTY).expect("posix_openpt");
        pty::grantpt(&controller).expect("grantpt");
        pty::unlockpt(&controller).expect("unlockpt");
        let path = pty::ptsname_r(&controller).expect("ptsname_r");
        (File::from(OwnedFd::from(controller)), path)
    }

    /// What the board receives back within `wait`.
    fn returned(controller: &mut File, wait: Duration) -> Vec<u8> {
        let timeout = PollTimeout::try_from(wait).expect("a short wait");
        let ready = poll::poll(&mut [PollFd::new(controller.as_fd(), PollFlags::POLLIN)], timeout).expect("poll");
        let mut back = vec![0u8; 4096];
        if ready == 0 {
            return Vec::new();
        }
        let n = controller.read(&mut back).expect("read");
        back.truncate(n);
        back
    }

    /// The kernel echoes what a cooked port receives back to where it came
    /// from: the board, which takes its own log as console commands. The port
    /// is raw the moment `open` returns, so nothing the board sends comes back.
    #[test]
    fn nothing_the_board_sends_comes_back_to_it() {
        let (mut controller, path) = pty();
        {
            // The trap this guards against, shown on the same pair first.
            let cooked = OpenOptions::new().read(true).write(true).open(&path).unwrap();
            assert!(
                termios::tcgetattr(&cooked).unwrap().local_flags.contains(LocalFlags::ECHO),
                "a new port starts with echo on"
            );
            controller.write_all(b"WARN R\n").unwrap();
            assert_eq!(returned(&mut controller, Duration::from_millis(100)), b"WARN R\r\n", "a cooked port echoes");
        }
        let source = SerialSource::open(&path, 1_000_000).expect("a pty opens");
        let t = termios::tcgetattr(&source.port).unwrap();
        let echo = LocalFlags::ECHO | LocalFlags::ICANON | LocalFlags::ECHOE | LocalFlags::ECHOK;
        assert!(!t.local_flags.intersects(echo | LocalFlags::ECHOCTL | LocalFlags::ECHOKE), "{:?}", t.local_flags);
        assert!(t.control_flags.contains(ControlFlags::CLOCAL), "{:?}", t.control_flags);
        assert!(!t.control_flags.intersects(ControlFlags::HUPCL | ControlFlags::CRTSCTS), "{:?}", t.control_flags);
        let cc = |i: SpecialCharacterIndices| t.control_chars[i as usize];
        assert_eq!((cc(SpecialCharacterIndices::VMIN), cc(SpecialCharacterIndices::VTIME)), (0, VTIME_DECISECONDS));
        controller.write_all(b"[00001.000 WARN ] SERVICE_DISCOVERY R\n").unwrap();
        assert_eq!(returned(&mut controller, Duration::from_millis(100)), b"", "the board's log came back to it");
    }

    #[test]
    fn a_rate_termios_has_no_constant_for_is_refused_by_name() {
        let (_controller, path) = pty();
        let e = SerialSource::open(&path, 123_456).expect_err("no termios speed");
        assert!(e.to_string().contains("123456"), "{e}");
    }

    /// Opening a device that does not exist must fail with a message naming it,
    /// not panic and not hang. A mistyped adapter serial or an unplugged board
    /// is the commonest way to start a run wrongly.
    #[test]
    fn opening_a_missing_port_fails_with_the_path_in_the_message() {
        let e = SerialSource::open("/dev/definitely-not-a-tty-xyz", CONSOLE_BAUD)
            .expect_err("a missing device must not open");
        assert!(e.to_string().contains("definitely-not-a-tty-xyz"), "the error must name the port: {e}");
    }

    #[test]
    fn openable_names_an_absent_device() {
        let e = SerialSource::openable("/dev/definitely-not-a-tty-xyz").expect_err("absent must not be openable");
        assert!(e.contains("definitely-not-a-tty-xyz"), "must name the port: {e}");
    }

    /// The `is_char_device` half, which is the half that matters: a stale
    /// regular file left at a device path would pass an existence check and
    /// then deliver nothing forever.
    #[test]
    fn openable_rejects_something_that_exists_but_is_not_a_device() {
        let p = std::env::temp_dir().join(format!("korvo1-hil-openable-{}", std::process::id()));
        fs::write(&p, b"not a tty").expect("write temp file");
        let e = SerialSource::openable(&p.to_string_lossy()).expect_err("a regular file is not a port");
        let _ = fs::remove_file(&p);
        assert!(e.contains("not a character device"), "must say why: {e}");
    }

    /// The BSP brings UART0 up at 115200 and this crate must agree, or every
    /// capture is framing noise. Duplicated across a `no_std` boundary that
    /// cannot be imported, so it is pinned here.
    #[test]
    fn the_console_baud_matches_the_bsp() {
        assert_eq!(CONSOLE_BAUD, 115_200, "korvo1_bsp::io::console brings UART0 up at 115200");
    }
}

/// The on-target tier: what only a live board can prove.
///
/// # Prerequisite (`conventions/testing.md` §4)
///
/// Every test here is `#[ignore]`d because it needs **the rig**:
///
/// - a Korvo-1 attached over its CP2102N console, running firmware built with
///   `korvo1_bsp::app_desc!()`;
/// - `KORVO1_HIL_BOARD` set to the **CP2102N adapter serial**, or to a full
///   `/dev/serial/by-id/...` path. Never a `ttyUSB` number, which renumbers on
///   replug (§1).
///
/// ```sh
/// KORVO1_HIL_BOARD=0080687f0b72f011861dfd9e1045c30f cargo test -- --ignored
/// ```
///
/// An unset variable **fails** rather than passing vacuously: a hardware test
/// that silently skips is the "green because unrun" defect this crate exists to
/// remove, and nothing else covers this tier.
///
/// Host fakes prove every decision *about* bytes; what they cannot reach is
/// whether `stty` took effect, whether `VMIN`/`VTIME` really returns on the
/// first byte, whether `Drop` really closes an fd, whether a write reaches a
/// board, and whether the `/proc` scan sees a foreign process.
///
/// A physical port is shared mutable state and two of these assert that a
/// second opener is refused, so they take [`RIG`] and serialise themselves
/// rather than relying on `--test-threads=1` being remembered.
#[cfg(test)]
mod ontarget {
    use std::{
        process::{Child, Stdio},
        sync::{Mutex, MutexGuard},
    };

    use super::{CONSOLE_BAUD, ControlLines, DrainedSource, Duration, Instant, LineControl, SerialSource, fs};
    use crate::{
        board,
        identity::MARKER,
        listen::{Listener, Outcome, Source},
        wait,
    };

    /// One board, one test at a time. Poisoning is ignored deliberately: a
    /// panicking test has already reported, and turning that into a cascade of
    /// unrelated failures hides which one actually broke.
    static RIG: Mutex<()> = Mutex::new(());

    fn rig() -> MutexGuard<'static, ()> {
        RIG.lock().unwrap_or_else(std::sync::PoisonError::into_inner)
    }

    /// A required environment variable, or a failure that says how to run this
    /// tier.
    ///
    /// A panic rather than a silent skip, deliberately: a hardware test that
    /// quietly passes when its prerequisite is absent is the "green because
    /// unrun" defect this crate exists to remove.
    fn required(var: &str, what: &str) -> String {
        std::env::var(var).unwrap_or_else(|_| {
            panic!(
                "{var} is unset ({what}). This tier needs the rig:\n  \
                 KORVO1_HIL_BOARD=<CP2102N-serial|/dev/serial/by-id/…> cargo test -- --ignored\n\
                 The board must run firmware built with `korvo1_bsp::app_desc!()`."
            )
        })
    }

    /// The board's stable console path.
    ///
    /// Accepts **either** a CP2102N adapter serial — turned into a path the one
    /// way the crate does it, via [`crate::board::Board::korvo1`], so the tests
    /// and the tool cannot disagree about how a board is addressed — or a full
    /// `/dev/serial/by-id/...` path for a rig wired through some other bridge.
    ///
    /// Decided by shape rather than by a second variable: a leading `/` is
    /// unambiguous, and a variable nobody remembers to set is a variable that
    /// silently selects the wrong board.
    fn tty() -> String {
        let b = required("KORVO1_HIL_BOARD", "the CP2102N adapter serial, or its /dev/serial/by-id path");
        if b.starts_with('/') { b } else { crate::board::Board::korvo1(&b).port }
    }

    /// Is `name` present in `stty -a` output, and is it ON?
    ///
    /// `Some(true)` enabled, `Some(false)` disabled (`-name`), `None` absent.
    ///
    /// A plain `contains()` is NOT a test for this: `contains("clocal")` also
    /// matches `-clocal`, and `contains("-echo")` matches `-echoe`, so both
    /// assertions would pass with the setting they check switched OFF. Flags
    /// are whitespace/`;`-separated tokens, so compare tokens.
    fn flag(cfg: &str, name: &str) -> Option<bool> {
        cfg.split([' ', ';', '\t']).filter(|t| !t.is_empty()).find_map(|t| match t.strip_prefix('-') {
            Some(rest) if rest == name => Some(false),
            _ if t == name => Some(true),
            _ => None,
        })
    }

    /// How many of OUR fds point at `path`. The direct assertion that `Drop`
    /// closed the descriptor: [`SerialSource::holder`] cannot answer it,
    /// because it skips our own pid on purpose.
    fn own_fds_on(path: &str) -> usize {
        // Canonicalise: we address the board by its `/dev/serial/by-id/...`
        // symlink, but `/proc/self/fd` always resolves to the real device node,
        // so a literal comparison would count zero fds and this test would pass
        // for the wrong reason — it would stop testing `Drop` entirely.
        let want = fs::canonicalize(path).unwrap_or_else(|_| path.into());
        fs::read_dir("/proc/self/fd")
            .map_or(0, |fds| fds.flatten().filter(|fd| fs::read_link(fd.path()).is_ok_and(|t| t == want)).count())
    }

    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn a_live_port_opens_configured_and_reports_its_path() {
        let _rig = rig();
        let t = tty();
        let s = SerialSource::open(&t, CONSOLE_BAUD).expect("a live board must open");
        assert_eq!(s.path(), t, "the source must name the port it holds");
    }

    /// The settings as the kernel reports them on the real adapter, through
    /// `stty`, which reads rather than sets them here.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn stty_really_configured_raw_mode_and_the_read_timeout() {
        let _rig = rig();
        let t = tty();
        let _s = SerialSource::open(&t, CONSOLE_BAUD).expect("open");
        let out = std::process::Command::new("stty").args(["-F", &t, "-a"]).output().expect("stty -a");
        let cfg = String::from_utf8_lossy(&out.stdout).replace('\n', " ");
        assert!(cfg.contains("speed 115200 baud"), "baud must be set: {cfg}");
        assert!(cfg.contains("min = 0"), "VMIN must be 0 or a silent read blocks forever: {cfg}");
        assert!(cfg.contains("time = 1"), "VTIME must be 1 decisecond: {cfg}");
        assert!(flag(&cfg, "echo").is_some_and(|on| !on), "echo feeds our own triggers back as board output: {cfg}");
        // MUTATING THESE: delete one from `configure` and this test can still
        // pass, which is NOT a pass — termios is sticky on the device, so a
        // value an earlier run set survives until the port re-enumerates. To
        // test one, actively set its opposite (`-echo` -> `echo`) first.
        assert!(flag(&cfg, "clocal").is_some_and(|on| on), "without clocal a read can hang up on carrier: {cfg}");
        assert!(
            flag(&cfg, "hupcl").is_some_and(|on| !on),
            "hupcl lowers DTR on close, which drives IO0 on this board's auto-reset circuit: {cfg}"
        );
        assert!(flag(&cfg, "crtscts").is_some_and(|on| !on), "the BSP's UART0 enables no flow control: {cfg}");
    }

    /// The claim in this module's docs: with `VMIN=0`/`VTIME` the wait happens
    /// **in the kernel**, so a silent board costs a bounded block and not a
    /// spin. A non-blocking fd would return instantly and burn the budget
    /// in userspace.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn a_silent_read_blocks_in_the_kernel_and_honours_the_budget() {
        let _rig = rig();
        let mut s = SerialSource::open(&tty(), CONSOLE_BAUD).expect("open");
        // Drain whatever the board happened to be saying, so the timed read
        // below is measuring silence and not backlog.
        let _ = s.read_available(Duration::from_millis(300));

        let budget = Duration::from_millis(500);
        let t0 = Instant::now();
        let got = s.read_available(budget).expect("a silent port is not an error");
        let took = t0.elapsed();

        assert!(took < budget + Duration::from_millis(400), "must honour the budget, took {took:?}");
        if got.is_empty() {
            assert!(
                took >= budget.mul_f32(0.8),
                "an empty return must mean it BLOCKED for the budget, not spun: {took:?}"
            );
        }
    }

    /// The entire argument for this crate being in Rust. Asserted on our own
    /// `/proc/self/fd`, which is the only thing that can see it.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn drop_really_closes_the_descriptor() {
        let _rig = rig();
        let t = tty();
        let before = own_fds_on(&t);
        {
            let _s = SerialSource::open(&t, CONSOLE_BAUD).expect("open");
            assert_eq!(own_fds_on(&t), before + 1, "holding the port must show one fd");
        }
        assert_eq!(own_fds_on(&t), before, "Drop must close it — this is why the harness is Rust");
    }

    /// The `/proc` holder scan, which the host suite structurally cannot test:
    /// it skips our own pid, so contention needs a second *process*. This is
    /// the §8.1 half that refuses rather than reclaims — and the failure it
    /// prevents is a split byte stream, where both readers see holes. On this
    /// rig the realistic offender is a forgotten `espflash monitor`.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn a_foreign_holder_is_refused_and_named_never_killed() {
        let _rig = rig();
        let t = tty();
        // A holder that OPENS the port and then sits, rather than one that
        // reads it. `cat <tty>` is the obvious choice and it is wrong:
        // this module configures `VMIN=0`/`VTIME=1`, so a read on a
        // silent board returns zero bytes and `cat` takes that for EOF
        // and exits within ~100 ms. Holding an fd with no read is
        // deterministic and is what the real offender (an orphaned
        // reader) does anyway.
        wait::until(
            "the board to be present before squatting",
            Duration::from_secs(10),
            Duration::from_millis(50),
            || SerialSource::openable(&t),
        )
        .expect("the board must be addressable before this test can squat on it");

        let mut squatter: Child = std::process::Command::new("sh")
            // `exec sleep`, not `sleep`: it replaces the shell in place, so
            // exactly ONE process holds the fd and its pid is the one we
            // spawned. A forking shell would leave two holders and the scan
            // could name either, making the assertion below a coin toss.
            // `|| exit 1` so a squatter that could not take the fd dies instead
            // of lingering as a process that holds nothing — which is
            // indistinguishable from "not holding it YET" and burns the budget.
            .args(["-c", &format!("exec 3< '{t}' || exit 1; exec sleep 30")])
            .stdout(Stdio::null())
            .stderr(Stdio::null())
            .spawn()
            .expect("spawn a squatter");
        let pid = squatter.id();

        // Wait for it to actually hold the port — spawn returns before open().
        let held =
            wait::until("the squatter to hold the port", Duration::from_secs(5), Duration::from_millis(20), || {
                if SerialSource::open(&t, CONSOLE_BAUD).is_err() { Ok(()) } else { Err("not holding it yet".into()) }
            });

        let e = SerialSource::open(&t, CONSOLE_BAUD).err();
        let alive_after = fs::metadata(format!("/proc/{pid}")).is_ok();
        let _ = squatter.kill();
        let _ = squatter.wait();

        held.expect("the squatter never took the port");
        let e = e.expect("a foreign holder must be refused");
        assert_eq!(e.kind(), std::io::ErrorKind::AddrInUse, "must be AddrInUse, got {e:?}");
        let m = e.to_string();
        assert!(m.contains(&pid.to_string()), "must name the holder's pid: {m}");
        assert!(m.contains("NOT killing it"), "must say it is not reclaiming: {m}");
        assert!(alive_after, "§8.1: the holder must still be alive — this must refuse, never reclaim");
    }

    /// THE claim [`board::Reset::SerialLines`] rests on, and the one part of it
    /// no host test can reach: pulsing `RTS` on a **held** CP2102N port really
    /// restarts the ESP32-S31, and the capture really spans the reset instead
    /// of stopping at it.
    ///
    /// The host suite proves the *sequence* — idle, `EN` low, idle, and `DTR`
    /// never asserted — against a recorder. What it cannot prove is that the
    /// board on the far end is wired to those lines at all. That is exactly one
    /// bench run, and until it has been made, this is the test that has not
    /// been run rather than a claim that has been checked.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn a_held_line_reset_restarts_the_board_without_breaking_the_capture() {
        let _rig = rig();
        let t = tty();
        let port = DrainedSource::open(&t, CONSOLE_BAUD).expect("open");
        let mut l = Listener::new(port);

        // Consume any backlog first, so what arrives below is unambiguously the
        // boot this test caused and not something already in the buffer.
        let _ = l.wait_for("\u{0}no-such-pattern", Duration::from_millis(400));
        let before = l.bytes().len();

        board::reset_lines_sequence(l.source_mut().expect("attached"), "line-reset")
            .expect("driving RTS on a real serial port must work");

        // Seeing the identity on the SAME fd that was open before the reset is
        // the whole property: no release, no re-open, no window.
        match l.wait_for_line(MARKER, board::IDENTITY_BUDGET) {
            Outcome::Matched(line) => assert!(line.contains(MARKER), "{line}"),
            other => panic!(
                "no identity within {:?} of a line reset: {other:?}\n\
                 Either the board does not carry the standard auto-reset circuit — set \
                 `reset = \"espflash\"` for it in hil.toml — or it is running an image \
                 built without `korvo1_bsp::app_desc!()`.\ncaptured: {:?}",
                board::IDENTITY_BUDGET,
                String::from_utf8_lossy(l.bytes())
            ),
        }
        assert!(l.bytes().len() > before, "the capture must have grown across the reset, not stopped at it");
    }

    /// `DTR` must be left alone by everything on the reset path, because it
    /// drives `IO0`: a board released from reset with `IO0` low comes up in the
    /// ROM downloader — silent, and indistinguishable from an image that does
    /// not boot. Asserted against the real ioctl rather than a recorder.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn the_control_lines_can_be_driven_on_a_real_port() {
        let _rig = rig();
        let s = DrainedSource::open(&tty(), CONSOLE_BAUD).expect("open");
        for want in [ControlLines::IDLE, ControlLines::RESET, ControlLines::IDLE] {
            s.set_control_lines(want).unwrap_or_else(|e| panic!("driving {want:?} on a real tty failed: {e}"));
        }
    }

    /// The probe a bounded reset-wait is pointed at. On a board that is present
    /// it must succeed immediately — if this were slow or flaky, every
    /// re-enumeration wait built on it would inherit that.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn openable_succeeds_at_once_on_a_present_board() {
        let _rig = rig();
        let t = tty();
        let t0 = Instant::now();
        SerialSource::openable(&t).expect("a present board must be openable");
        assert!(t0.elapsed() < Duration::from_millis(500), "the probe must be cheap: {:?}", t0.elapsed());
    }

    /// The CP2102N does not reset with the SoC. That is the premise the whole
    /// `SerialLines` route rests on, so it is asserted directly: the fd count
    /// must be unchanged across a reset, and the same source must still read.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 on its CP2102N console, KORVO1_HIL_BOARD=<serial>"]
    fn the_console_bridge_survives_a_reset_of_the_soc() {
        let _rig = rig();
        let t = tty();
        let mut src = DrainedSource::open(&t, CONSOLE_BAUD).expect("open");
        let fds_before = own_fds_on(&t);
        board::reset_lines_sequence(&src, "bridge-survival").expect("pulse EN");
        assert_eq!(own_fds_on(&t), fds_before, "the CP2102N must not have re-enumerated");
        // And the very same handle must still deliver the boot it just caused.
        let got = src.read_available(board::IDENTITY_BUDGET).expect("the held descriptor must still read");
        assert!(!got.is_empty(), "a reset board must speak on the descriptor that reset it");
    }
}
