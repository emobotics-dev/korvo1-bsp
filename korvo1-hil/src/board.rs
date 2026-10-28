// SPDX-License-Identifier: MIT OR Apache-2.0
//! Addressing a board, resetting it, and reading what it says on the way up.
//!
//! Boundary: **the board as a thing that can be named, restarted and asked what
//! it is.** Deciding whether to flash it fails that sentence
//! ([`crate::flash`]), and so does judging a run ([`crate::gate`]).

use std::time::Duration;

use crate::{
    identity::{self, Identity},
    listen::{Listener, Outcome, Source},
    serial::{self, CONSOLE_BAUD, ControlLines, ControlPort, DrainedSource, LineControl},
};

/// The `by-id` name Linux gives the Korvo-1's onboard console bridge.
///
/// udev builds it from the USB descriptors, so it is **stable by construction**
/// and names the same board whatever `ttyUSB` number the kernel hands out this
/// time. The CP2102N reports a 32-hex-character serial, which is the board's
/// stable identity for both the path and the lock.
const CP2102N_PREFIX: &str = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_";
const CP2102N_SUFFIX: &str = "-if00-port0";

/// Ceiling, not an expectation. The wait returns as soon as the port opens, so
/// a generous ceiling is free. Only the `espflash` reset route and the
/// post-flash re-attach can reach it — the default route never loses the port.
pub const RETURN_BUDGET: Duration = Duration::from_secs(10);

/// How often the absent port is looked for while it is away.
pub const RETURN_GAP: Duration = Duration::from_millis(50);

/// How long to look for the banner once the identity has not appeared. They are
/// adjacent boot lines, so this is generous.
pub const IDENTITY_GAP: Duration = Duration::from_secs(2);

/// Fail-loud ceiling, not a latency budget: the identity goes out as soon as
/// `console::install` runs, so reaching this means none is coming.
///
/// Larger than a board with a faster console would need. At 115200 baud the
/// second-stage bootloader's own chatter is a real fraction of a second before
/// the application says anything, and PSRAM calibration runs before the console
/// is up at all.
pub const IDENTITY_BUDGET: Duration = Duration::from_secs(12);

/// How long the port must be silent before a reset for the boots either side of
/// it to be separable. Long enough to outlast USB latency and a log burst,
/// short enough to be free on a quiet board.
pub const QUIET_FOR: Duration = Duration::from_millis(150);

/// How long to keep trying to establish that silence before giving up and
/// saying so.
pub const QUIESCE_BUDGET: Duration = Duration::from_secs(3);

/// What `korvo1-bsp`'s panic handler writes before resetting.
///
/// `korvo1_bsp::io::console::on_panic` formats `[PANIC] {info}` into the ring
/// and then flushes it **synchronously**, going around the executor and, if the
/// drain task holds the transmitter, straight into the UART0 FIFO. So this line
/// really does reach the wire from a board that is otherwise dead — which is
/// what makes it worth gating on rather than merely logging.
///
/// Duplicated from the BSP, which is `no_std` and RISC-V-only. Pinned by
/// `tests::the_panic_marker_matches_what_the_bsp_emits`.
pub const PANIC_MARKER: &str = "[PANIC]";

/// What `korvo1-bsp`'s console writes when its ring overran.
///
/// The ring is overwrite-**oldest**, so an overrun destroys the earliest output
/// — the identity. The BSP counts the lost bytes beside the buffer and every
/// drain writes that count straight to the UART, around the ring, so neither
/// the fact nor the marker reporting it can be destroyed by further loss.
/// Duplicated from `korvo1_bsp::io::console::markers::DROP`.
///
/// **A firmware that does not emit this makes [`console_hole`] blind, not
/// safe.** An overrun then looks exactly like an image carrying no identity,
/// and the only visible symptom is a flash nobody asked for. Images built
/// before the marker existed are in that position, so treat a surprising
/// `NoIdentity` from an old image as suspect rather than as an answer.
pub const DROP_MARKER: &str = "[CONSOLE-DROP";

/// How long `EN` is held low by [`reset_lines_sequence`].
///
/// `esptool`'s own hard reset holds it for 100 ms, and this matches it rather
/// than shortening it: the value is the one every ESP32 board has been reset
/// with for years, so a board that needs longer is a board with a fault worth
/// finding, not a constant worth nudging.
pub const EN_LOW_HOLD: Duration = Duration::from_millis(100);

/// How long the control lines are left idle before `EN` is pulled.
///
/// **Not a race workaround** — a settling time for real hardware. The kernel
/// raises `DTR` and `RTS` when a tty is opened, and `EN` is pulled up through
/// an RC network (order of a millisecond on the usual `10 kΩ`/`100 nF`).
/// Driving the lines idle and pulling `EN` in the same instant would start the
/// reset pulse from an indeterminate level rather than from a known-high one,
/// so the board's *own* charge curve, not this harness, sets how long that
/// takes.
pub const LINE_SETTLE: Duration = Duration::from_millis(20);

/// Espressif's USB-Serial-JTAG `VID:PID`, which `probe-rs` prefixes to a
/// probe's serial number: `303a:1001:<MAC>`.
const ESP_JTAG_VID_PID: &str = "303a:1001";

/// The oldest `probe-rs` whose CLI contract this relies on (`reset --chip
/// --non-interactive --probe`). A subprocess cannot be pinned in `Cargo.toml`.
///
/// Checked because failure is otherwise **silent**: an older CLI hangs on an
/// interactive probe picker, or resets whichever board it chose.
pub const PROBE_RS_MIN: (u32, u32) = (0, 32);

/// The `major.minor` from a `probe-rs --version` banner, e.g.
/// `probe-rs 0.32.0 (git commit: crates.io)`.
fn parse_probe_rs_version(banner: &str) -> Option<(u32, u32)> {
    let ver = banner.split_whitespace().find(|t| t.chars().next().is_some_and(|c| c.is_ascii_digit()))?;
    let mut parts = ver.split('.');
    Some((parts.next()?.parse().ok()?, parts.next()?.parse().ok()?))
}

/// Verify the installed `probe-rs` is new enough, once per process.
///
/// # Errors
/// If `probe-rs` cannot be run, its version cannot be read, or it is older than
/// [`PROBE_RS_MIN`].
fn check_probe_rs() -> Result<(), String> {
    static CHECKED: std::sync::OnceLock<Result<(), String>> = std::sync::OnceLock::new();
    CHECKED
        .get_or_init(|| {
            let out = std::process::Command::new("probe-rs")
                .arg("--version")
                .output()
                .map_err(|e| format!("cannot run probe-rs: {e} — is it installed?"))?;
            let banner = String::from_utf8_lossy(&out.stdout);
            let got = parse_probe_rs_version(&banner)
                .ok_or_else(|| format!("could not read a version out of `probe-rs --version`: {banner:?}"))?;
            if got < PROBE_RS_MIN {
                return Err(format!(
                    "probe-rs {}.{} is too old: this needs at least {}.{} for `--non-interactive` \
                     and `--probe` selection.\nWithout them a reset can sit on an interactive \
                     picker, or restart the wrong board on a rig with several probes.",
                    got.0, got.1, PROBE_RS_MIN.0, PROBE_RS_MIN.1
                ));
            }
            Ok(())
        })
        .clone()
}

/// How a board is restarted.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Reset {
    /// Over the console tty's `RTS`/`DTR` lines, driven **in this process** on
    /// the descriptor already held. The Korvo-1 default, and the reason this
    /// board is pleasant to drive.
    ///
    /// The console is a **CP2102N, a separate chip from the ESP32-S31**. It
    /// does not reset with the SoC, so the descriptor stays valid across
    /// the pulse and the capture spans the whole boot with no gap — no
    /// re-enumeration to wait for, and no window in which output goes
    /// nowhere.
    ///
    /// `espflash reset` pulses the same lines, but as a subprocess it needs the
    /// tty to itself — so [`Reset::Espflash`] must release the port and re-open
    /// into a boot already under way, throwing away exactly the advantage
    /// above.
    ///
    /// Assumes the standard `esptool` auto-reset circuit (`RTS`→`EN`,
    /// `DTR`→`IO0`, mutually cancelling), which Espressif's own dev boards
    /// carry. If a board lacks it the pulse does nothing and the board keeps
    /// running, which surfaces as "never reached the application" rather than
    /// as a silent pass; `reset = "espflash"` is the escape hatch.
    SerialLines,
    /// Over JTAG, through the `probe-rs` CLI.
    ///
    /// The ESP32-S31 also exposes a native USB-Serial-JTAG, so a rig that has
    /// it cabled can reset through the debug unit instead — independent of
    /// whether the console bridge honours RTS/DTR. A subprocess because the
    /// `probe-rs` *library* carries no Espressif targets (see
    /// `Cargo.toml`); version-pinned by [`PROBE_RS_MIN`].
    ///
    /// **Not the default, and not assumed to work**: `probe-rs` gained ESP32-S3
    /// support long before it will have the S31's, so this route is opt-in per
    /// board in `hil.toml` and fails loudly if the CLI does not know the chip.
    ProbeRs {
        chip: String,
        /// `VID:PID:Serial`. **Matters on a rig with more than one probe**:
        /// unqualified, `probe-rs reset` prompts or picks, so it can restart
        /// somebody else's board.
        probe: Option<String>,
    },
    /// Over the console's control lines, through `espflash`.
    ///
    /// The **recovery** route: driving the tty's control lines from a
    /// subprocess still works where an in-process ioctl does not (an exotic
    /// bridge, a container without the right device permissions).
    ///
    /// It is the same two lines as [`Reset::SerialLines`], driven from a
    /// subprocess instead of in-process — which is why it alone has to release
    /// the port, and why it alone inherits the attach-after-reset race. Prefer
    /// the held route wherever it works.
    Espflash,
}

/// A board, addressed by something stable.
#[derive(Debug, Clone)]
pub struct Board {
    /// The stable identity used for the lock — the CP2102N adapter serial, or a
    /// MAC for a probe-addressed rig. **Never** a `ttyUSB` index, which
    /// renumbers on replug.
    pub id: String,
    /// The device path. Kept whole rather than re-derived, because it does not
    /// change across a reset — and on this board it does not even become
    /// unavailable.
    pub port: String,
    pub baud: u32,
    pub reset: Reset,
}

impl Board {
    /// A Korvo-1 over its onboard CP2102N console, addressed by adapter serial.
    ///
    /// udev maintains this symlink, so it is **stable by construction**: it
    /// names the same board whatever `ttyUSB` number the kernel hands out.
    /// Unlike a board behind an arbitrary bridge, the Korvo-1's console
    /// chip is fixed on the dev board, so its `by-id` name has exactly one
    /// shape and deriving it from one fact is safe — the lock key and the
    /// path cannot disagree, because there is only one of them.
    ///
    /// Baud is [`CONSOLE_BAUD`], which is what the BSP brings UART0 up at.
    #[must_use]
    pub fn korvo1(adapter_serial: &str) -> Self {
        Self {
            id: adapter_serial.to_string(),
            port: format!("{CP2102N_PREFIX}{adapter_serial}{CP2102N_SUFFIX}"),
            baud: CONSOLE_BAUD,
            // The bridge is a separate chip, so the held-line reset is both
            // available and strictly better than any route that lets go.
            reset: Reset::SerialLines,
        }
    }

    /// A board at an explicit port — for a rig wired through some other bridge,
    /// or for the SoC's own USB-Serial-JTAG. `id` must still be stable; the
    /// lock refuses a tty path.
    ///
    /// The port is **not** derived from the id the way [`Board::korvo1`]
    /// derives one, and that is deliberate: the onboard CP2102N has exactly
    /// one `by-id` shape, whereas a bench adapter could be anything.
    /// Guessing which would be a rule that is right until it is silently
    /// wrong, so the port is stated.
    #[must_use]
    pub fn at_port(id: &str, port: &str, baud: u32) -> Self {
        Self { id: id.to_string(), port: port.to_string(), baud, reset: Reset::SerialLines }
    }

    /// The `probe-rs` probe selector for a board whose SoC USB-Serial-JTAG MAC
    /// is known.
    ///
    /// Espressif's `VID:PID` is fixed and the probe's serial is the MAC, so a
    /// probe can be named exactly rather than left for `probe-rs` to choose —
    /// which on a rig with two boards can restart the wrong one.
    #[must_use]
    pub fn jtag_probe(mac: &str) -> String {
        format!("{ESP_JTAG_VID_PID}:{mac}")
    }
}

/// Pulse `EN` low and release it, leaving `IO0` high so the chip boots the
/// **application** rather than the ROM downloader.
///
/// Split out from [`hard_reset`] and generic over [`LineControl`] so the
/// sequence can be proven on the host: the ioctl either works or returns
/// `EINVAL`, but the *order* is the part that can be plausibly wrong in a way
/// that costs a bench session — assert `DTR` at the wrong moment and the board
/// comes up in download mode, silent, looking exactly like an image that does
/// not boot.
///
/// # Errors
/// If a line cannot be driven — the descriptor is not a tty, typically.
pub fn reset_lines_sequence<T: LineControl>(lines: &T, id: &str) -> Result<(), String> {
    let step = |want: ControlLines, what: &str| {
        lines.set_control_lines(want).map_err(|e| {
            format!(
                "board {id}: cannot {what}: {e}\n\
                 This resets the board by pulsing the console tty's RTS line. If the port is not a \
                 real serial device, set `reset = \"espflash\"` for this board in hil.toml."
            )
        })
    };
    // A known-idle start: the kernel raises both lines when the port is opened,
    // and on the cancelling circuit that leaves EN high but says nothing about
    // how long it has been there.
    step(ControlLines::IDLE, "release the reset lines")?;
    std::thread::sleep(LINE_SETTLE);
    step(ControlLines::RESET, "pull EN low")?;
    std::thread::sleep(EN_LOW_HOLD);
    step(ControlLines::IDLE, "release EN")?;
    Ok(())
}

/// Restart the chip, by whichever route [`Board::reset`] names.
///
/// A **hardware** reset, not a console command: the latter needs firmware alive
/// to read it, which is exactly what a recovery path cannot assume. Not
/// `esptool` either — it is a Python module and is often absent where the Rust
/// tooling is installed.
///
/// The caller must not hold the port for [`Reset::Espflash`], which opens it
/// exclusively; [`Listener::across_reset`] enforces that.
///
/// **No route falls back to another.** A board resets the way it is configured
/// to, or the run fails saying so. Quietly retrying a failed JTAG reset over
/// the control lines would hide a dead probe behind a board that still comes
/// up, which is the kind of "works more often now" that costs an afternoon
/// later.
///
/// # Errors
/// If the reset tool cannot be run, or reports failure.
pub fn hard_reset(board: &Board) -> Result<(), String> {
    let (prog, args) = match &board.reset {
        // No subprocess at all: open a control-only handle and pulse the lines.
        // This is the detached form; `reset_attached` uses the port it is
        // already holding instead, which is the one worth having.
        Reset::SerialLines => {
            let lines = ControlPort::open(&board.port).map_err(|e| format!("board {}: {e}", board.id))?;
            return reset_lines_sequence(&lines, &board.id);
        }
        Reset::ProbeRs { chip, probe } => {
            check_probe_rs()?;
            let mut a: Vec<String> = vec!["reset".into(), "--chip".into(), chip.clone(), "--non-interactive".into()];
            // Without this, a rig with two probes gets an interactive picker or
            // an arbitrary choice — either of which can reset the wrong board.
            if let Some(p) = probe {
                a.push("--probe".into());
                a.push(p.clone());
            }
            ("probe-rs", a)
        }
        Reset::Espflash => (
            "espflash",
            vec![
                "reset".into(),
                "--port".into(),
                board.port.clone(),
                "--after".into(),
                "hard-reset".into(),
                "--non-interactive".into(),
            ],
        ),
    };
    let out = std::process::Command::new(prog)
        .args(&args)
        .output()
        .map_err(|e| format!("cannot run {prog}: {e} — is it installed?"))?;
    if out.status.success() {
        Ok(())
    } else {
        Err(format!("{prog} could not reset board {}: {}", board.id, String::from_utf8_lossy(&out.stderr).trim()))
    }
}

/// Reset `board` while a listener stays attached, where the route allows it.
///
/// On the default [`Reset::SerialLines`] route the listener never lets go at
/// all: the CP2102N does not reset with the SoC, so the lines are pulsed on the
/// descriptor already held and the capture spans the boot from before the chip
/// starts. [`Reset::ProbeRs`] keeps the console attached for a different reason
/// — a JTAG reset never touches the console tty. [`Reset::Espflash`] is the
/// only route that must let go, and inherits the attach-after-reset race.
///
/// # Errors
/// If the reset fails, or (on the espflash route) the board never comes back.
pub fn reset_attached(board: &Board, l: &mut Listener<DrainedSource>) -> Result<Isolation, String> {
    // Silence FIRST, then the barrier, then the reset. The order is the whole
    // guarantee: a barrier drawn without silence still lets in-flight bytes
    // from the old boot land behind it, and one drawn *after* the reset would
    // discard the identity this reset exists to read.
    let isolation = if l.quiesce(QUIET_FOR, QUIESCE_BUDGET) { Isolation::Clean } else { Isolation::Chatty };
    l.discard_backlog();
    match &board.reset {
        Reset::SerialLines => {
            // Held, so the lines are driven through the capture rather than
            // around it. `None` means a previous reconnect failed, which is a
            // hard error and not something to reset around.
            let held = l
                .source_mut()
                .ok_or_else(|| format!("board {}: the listener has no port — an earlier reconnect failed", board.id))?;
            reset_lines_sequence(held, &board.id)
        }
        // The console is not the probe, so the port is NOT released here
        // either.
        Reset::ProbeRs { .. } => hard_reset(board),
        Reset::Espflash => l.across_reset(|| reset_and_reopen(board)),
    }?;
    Ok(isolation)
}

/// Reset `board` and come back with an open port on the other side of it.
///
/// **Not how a driver starts.** Open first, attach a [`Listener`], and reset
/// through [`reset_attached`]. This is for the `espflash` route, which must let
/// go, and for re-attaching after a flash.
///
/// What a blind `sleep 2` stands in for, each step able to fail by name. On
/// this board the wait usually returns instantly: only `espflash` closing the
/// port makes it unavailable, and the CP2102N itself never went away.
///
/// **Opening for real is the probe.** A throwaway
/// [`crate::serial::SerialSource::openable`] poll would discard what its own
/// read URBs fetched — the boot being waited for — and a failed open is
/// already the "not back yet" signal.
///
/// # Errors
/// If the reset fails, or the device never comes back.
pub fn reset_and_reopen(board: &Board) -> Result<DrainedSource, String> {
    hard_reset(board)?;
    // The PATH does not change across a reset — only its availability does — so
    // this waits for the device to be openable rather than for a new name.
    serial::open_when_back(&board.port, board.baud, RETURN_BUDGET).map_err(|e| format!("board {}: {e}", board.id))
}

/// Whether the boot a reset caused can be told apart from the one before it.
///
/// `#[must_use]` because ignoring it is the bug: a caller that drops this has
/// silently accepted that its waits may match the previous boot.
#[must_use]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Isolation {
    /// The port fell silent before the reset, so nothing from the previous boot
    /// is buffered or in flight: every later match is from this boot.
    Clean,
    /// The board never stopped talking, so a wait may still match output from
    /// before the reset. Harmless for an identity (a stale one is caught by its
    /// hash) but **not** for `--until`, where it turns a miss into a false
    /// pass.
    ///
    /// Reachable in normal use here: `examples/rgb_scanout` logs continuously
    /// while it renders, so a rig running it is genuinely chatty.
    Chatty,
}

/// What a capture of a board's boot told us about the image on it.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Capture {
    /// The board booted and named itself.
    Identified(Identity),
    /// The board booted but printed no usable identity — an image built without
    /// `app_desc!`, or one predating the identity line. A caller **may** act on
    /// this: flash it.
    NoIdentity,
    /// The banner never appeared, so the board never reached the application. A
    /// caller may **not** treat this as "old image": nothing was observed, and
    /// a bad image, a board held in the bootloader and a broken capture all
    /// look like this.
    ///
    /// Only produced when a banner was supplied — see [`read_identity`].
    NoApplication,
}

/// Read the identity a board prints **at boot**, after a reset the caller
/// controls.
///
/// The reset has to be ours: the line goes out as soon as `console::install`
/// runs, so the only way to be listening is to have caused the restart. A board
/// that booted an hour ago cannot be asked this way.
///
/// `banner` is a substring the application prints, used **only** to tell "never
/// reached the application" apart from "this image carries no identity". With
/// `None` the two collapse into [`Capture::NoIdentity`] rather than being
/// guessed at.
///
/// **The identity is waited for first**, because `console::install` prints it
/// *before* the application prints anything — the call is the last statement of
/// `install`, so the banner is necessarily the later line. Waiting on the
/// banner first would advance [`Listener::wait_for_line`]'s cursor past the
/// identity, which could then never be found.
///
/// # Errors
/// Only a dead *port* is an error, because waiting longer cannot help that. A
/// missing identity is a [`Capture`], not a failure.
pub fn read_identity<S: Source>(
    l: &mut Listener<S>,
    banner: Option<&str>,
    budget: Duration,
) -> Result<Capture, String> {
    match l.wait_for_line(identity::MARKER, budget) {
        Outcome::Matched(line) => Ok(identity::from_line(&line).map_or(Capture::NoIdentity, Capture::Identified)),
        // No identity. A banner is what distinguishes "booted, but this image
        // cannot say what it is" from "never got as far as the application".
        Outcome::DeadlineExpired => match banner {
            None => Ok(Capture::NoIdentity),
            Some(b) => match l.wait_for_line(b, IDENTITY_GAP) {
                Outcome::Matched(_) => Ok(Capture::NoIdentity),
                Outcome::DeadlineExpired => Ok(Capture::NoApplication),
                Outcome::SourceFailed(m) => Err(m),
            },
        },
        Outcome::SourceFailed(m) => Err(m),
    }
}

/// Did the board's console ring overrun during this capture?
///
/// The ring is overwrite-**oldest**, so an overrun destroys the earliest output
/// — the identity line — which looks exactly like an image that carries no
/// identity at all. The firmware marks the loss on a path that cannot itself be
/// lost, so this is evidence rather than inference. Returns the marker line so
/// a caller can quote it.
#[must_use]
pub fn console_hole<S: Source>(l: &Listener<S>) -> Option<String> {
    first_marker_line(l, DROP_MARKER)
}

/// Did the firmware panic during this capture?
///
/// `korvo1_bsp::io::console::on_panic` writes [`PANIC_MARKER`] and flushes
/// synchronously before resetting, so unlike most last words this one
/// reliably reaches the wire. A panicked board still *looks* alive to a capture
/// — it simply stops saying anything new — so without this a run that died
/// would be reported as a timeout, sending the next reader at the budget
/// instead of at the panic.
///
/// Returns the marker line, which carries the panic message and location.
#[must_use]
pub fn panic_line<S: Source>(l: &Listener<S>) -> Option<String> {
    let hay = String::from_utf8_lossy(l.bytes());
    let at = hay.find(PANIC_MARKER)?;
    let mut lines = hay[at..].lines();
    let first = lines.next().unwrap_or(PANIC_MARKER).trim_end();

    // `on_panic` emits one `writeln!("[PANIC] {info}")`, but a `PanicInfo`
    // renders as TWO lines — `panicked at <file>:<line>:<col>:` and then the
    // message. Returning only the first would quote the location and drop the
    // half a person actually reads, which is what happened on the rig: the
    // report said `[PANIC] panicked at examples/console_panic.rs:71:5:` and
    // said nothing about why.
    //
    // Keyed on the trailing colon rather than "always take two lines": that
    // colon is what marks the location line as introducing a message, so a
    // single-line panic does not swallow whatever unrelated output follows it.
    if first.ends_with(':')
        && let Some(msg) = lines.next()
    {
        let msg = msg.trim();
        if !msg.is_empty() {
            return Some(format!("{first} {msg}"));
        }
    }
    Some(first.trim().to_string())
}

/// The first line carrying `marker`, trimmed. A shared helper so a hole and a
/// panic are found the same way rather than by two near-identical scans.
///
/// Scans the raw bytes, not [`Listener::lines`]: a panic is routinely the last
/// thing on the wire and may never get its newline, and this must still find
/// it.
fn first_marker_line<S: Source>(l: &Listener<S>, marker: &str) -> Option<String> {
    let hay = String::from_utf8_lossy(l.bytes());
    let at = hay.find(marker)?;
    Some(hay[at..].lines().next().unwrap_or(marker).trim().to_string())
}

/// The same fact as a hard error, for callers that only ever *verify*.
///
/// A flash guard deliberately does **not** use this: a capture it cannot trust
/// is a reason to write the image, not a reason to stop.
///
/// # Errors
/// If the capture has a hole, with the marker quoted.
pub fn no_holes<S: Source>(l: &Listener<S>, what: &str) -> Result<(), String> {
    match console_hole(l) {
        None => Ok(()),
        Some(line) => Err(format!(
            "{what}: the board's console ring overran and discarded output — {line}\n\
             The ring overwrites the OLDEST bytes, so the earliest lines (the identity) are the \
             ones lost. Nothing may be concluded from this capture."
        )),
    }
}

/// A panic anywhere in the capture is a failed run, stated as an error.
///
/// Unconditional: there is no reading of a run under which the firmware
/// panicking is acceptable, and a panic that only appeared in the transcript
/// would be a surfaced-then-swallowed observation.
///
/// # Errors
/// If the capture contains a panic, with its message quoted.
pub fn no_panic<S: Source>(l: &Listener<S>, what: &str) -> Result<(), String> {
    match panic_line(l) {
        None => Ok(()),
        Some(line) => Err(format!(
            "{what}: the firmware PANICKED — {line}\n\
             `on_panic` flushes and then resets, so what follows in the capture is a NEW boot, \
             not the run that was being measured: anything matched after this point may belong \
             to a different one. Nothing may be concluded from this run.\n\
             If the same fault repeats, the next boot also carries a [prev-panic] line naming \
             the site and a digest of the message."
        )),
    }
}

#[cfg(test)]
mod tests {
    use std::{collections::VecDeque, io};

    use super::*;

    struct Scripted(VecDeque<Vec<u8>>);

    impl Scripted {
        fn new(chunks: &[&str]) -> Self {
            Self(chunks.iter().map(|c| c.as_bytes().to_vec()).collect())
        }
    }

    impl Source for Scripted {
        fn read_available(&mut self, budget: Duration) -> io::Result<Vec<u8>> {
            let Some(c) = self.0.pop_front() else {
                // Out of script: behave like a silent board — block for the
                // budget rather than returning instantly, so a deadline test
                // measures a deadline and not a busy loop.
                std::thread::sleep(budget.min(Duration::from_millis(40)));
                return Ok(Vec::new());
            };
            Ok(c)
        }
    }

    const SHORT: Duration = Duration::from_millis(150);
    const BANNER: &str = "rgb_scanout up";
    const ID_LINE: &str = "INFO: identity: rgb_scanout version=0.1.0 app_elf_sha256=d862a888b3f7\n";

    /// A real boot: `console::install` prints the identity as its last act,
    /// then the application prints its banner. Getting this order backwards
    /// in a fixture is how an inverted wait passes its own tests while
    /// missing every identity on hardware.
    fn boot(extra: &str) -> String {
        format!("{ID_LINE}INFO: {BANNER}\n{extra}")
    }

    /// Boot output for an image with no identity at all.
    fn boot_without_identity(extra: &str) -> String {
        format!("INFO: {BANNER}\n{extra}")
    }

    #[test]
    fn a_board_that_names_itself_yields_its_identity() {
        let mut l = Listener::new(Scripted::new(&[&boot("")]));
        match read_identity(&mut l, Some(BANNER), SHORT) {
            Ok(Capture::Identified(id)) => {
                assert_eq!(id.mark, "rgb_scanout");
                assert_eq!(id.sha256_prefix, "d862a888b3f7");
            }
            other => panic!("expected an identity, got {other:?}"),
        }
    }

    /// The identity is found with no banner supplied — the common case for a
    /// BSP-only image, where `console::install`'s line is the first thing said.
    #[test]
    fn no_banner_still_finds_the_identity() {
        let mut l = Listener::new(Scripted::new(&[ID_LINE]));
        assert!(matches!(read_identity(&mut l, None, SHORT), Ok(Capture::Identified(_))));
    }

    /// An image built without `app_desc!`: it booted, it just cannot say what
    /// it is. A caller MAY act on this — flash it.
    #[test]
    fn a_booted_board_with_no_identity_is_not_the_same_as_a_dead_one() {
        let mut l = Listener::new(Scripted::new(&[&boot_without_identity("INFO: psram 16 MiB\n")]));
        assert_eq!(read_identity(&mut l, Some(BANNER), SHORT), Ok(Capture::NoIdentity));
    }

    /// THE distinction a banner buys. Bootloader chatter and then nothing: the
    /// board never reached the application, and reporting that as "no identity"
    /// would spend a flash on a diagnosis nobody made.
    #[test]
    fn a_board_that_never_reached_the_application_is_reported_as_such() {
        let mut l = Listener::new(Scripted::new(&[
            "I (175) esp_image: segment 1: paddr=00088540\n",
            "I (377) boot: Loaded app from partition at offset 0x10000\n",
        ]));
        assert_eq!(read_identity(&mut l, Some(BANNER), SHORT), Ok(Capture::NoApplication));
    }

    /// Without a banner that distinction is not available, and this crate says
    /// so by collapsing to `NoIdentity` rather than guessing which it was.
    #[test]
    fn without_a_banner_silence_is_reported_as_no_identity_not_inferred() {
        let mut l = Listener::new(Scripted::new(&[]));
        assert_eq!(read_identity(&mut l, None, SHORT), Ok(Capture::NoIdentity));
    }

    #[test]
    fn total_silence_with_a_banner_is_no_application() {
        let mut l = Listener::new(Scripted::new(&[]));
        assert_eq!(read_identity(&mut l, Some(BANNER), SHORT), Ok(Capture::NoApplication));
    }

    /// A half-parsed identity is not an identity — the rule
    /// `identity::from_line` enforces, checked here through the capture
    /// path that actually uses it.
    #[test]
    fn a_line_missing_the_hash_does_not_count_as_identified() {
        let mut l =
            Listener::new(Scripted::new(&[&boot_without_identity("INFO: identity: rgb_scanout version=0.1.0\n")]));
        assert_eq!(read_identity(&mut l, Some(BANNER), SHORT), Ok(Capture::NoIdentity));
    }

    /// The ring overwrites the OLDEST bytes, so an overrun looks exactly like
    /// an image with no identity — and would be "fixed" by a needless flash.
    /// The marker cannot itself be lost, so its presence must veto every
    /// conclusion.
    #[test]
    fn a_capture_with_a_hole_refuses_to_support_a_conclusion() {
        let mut l = Listener::new(Scripted::new(&[&format!("{DROP_MARKER} 512B]\n"), &boot("")]));
        let _ = read_identity(&mut l, Some(BANNER), SHORT);
        let e = no_holes(&l, "board X").expect_err("a hole must veto");
        assert!(e.contains("overran"), "{e}");
        assert!(e.contains("512B"), "must quote the marker so the size is visible: {e}");
        assert!(e.contains("OLDEST"), "must say which end was lost: {e}");
    }

    #[test]
    fn a_clean_capture_passes_the_hole_check() {
        let mut l = Listener::new(Scripted::new(&[&boot(ID_LINE)]));
        let _ = read_identity(&mut l, Some(BANNER), SHORT);
        assert_eq!(no_holes(&l, "board X"), Ok(()));
    }

    /// A panicked board RESETS, so what follows belongs to a different boot.
    /// That reads as "slow" and sends the next person at the budget; the
    /// panic line is right there in the capture and must be what the run
    /// reports instead.
    /// The fixture is a **captured** panic, not an invented one, and that
    /// distinction cost a defect: this test used to use the pre-2021
    /// single-line spelling (`panicked at 'msg', file:line`) and passed while
    /// the real thing was mishandled. A modern `PanicInfo` renders as TWO
    /// lines, so `on_panic`'s single `writeln!` puts the location on one and
    /// the message on the next — and quoting only the first drops the half
    /// anybody reads. Read off the rig, 2026-08-30.
    #[test]
    fn a_panic_in_the_capture_is_an_error_naming_the_message() {
        let mut l = Listener::new(Scripted::new(&[&boot(
            "[PANIC] panicked at examples/console_panic.rs:71:5:\n\
             console_panic: deliberate — if you can read THIS TAIL, the panic flush works\n",
        )]));
        let _ = read_identity(&mut l, Some(BANNER), SHORT);
        let e = no_panic(&l, "during the capture").expect_err("a panic must fail the run");
        assert!(e.contains("PANICKED"), "{e}");
        assert!(e.contains("console_panic.rs:71:5"), "must keep the location: {e}");
        assert!(e.contains("THIS TAIL"), "must quote the message, not just the location: {e}");
    }

    /// The older single-line shape, and anything else that does not end its
    /// first line with a colon, must NOT absorb the line after it — otherwise a
    /// panic report swallows unrelated output that merely followed it.
    #[test]
    fn a_single_line_panic_does_not_swallow_the_next_line() {
        let mut l = Listener::new(Scripted::new(&[&boot(
            "[PANIC] panicked at 'index out of bounds', src/board/display.rs:212\n\
             INFO: unrelated line that must stay out of the report\n",
        )]));
        let _ = read_identity(&mut l, Some(BANNER), SHORT);
        let e = no_panic(&l, "during the capture").expect_err("must fail");
        assert!(e.contains("index out of bounds"), "{e}");
        assert!(!e.contains("unrelated line"), "must not absorb the following line: {e}");
    }

    /// The panic handler flushes and then resets, so the message can be
    /// the last thing on the wire with no trailing newline. Scanning `lines()`
    /// would still find it, but scanning raw bytes is what guarantees it.
    #[test]
    fn an_unterminated_panic_is_still_found() {
        let mut l = Listener::new(Scripted::new(&["INFO: display up\n[PANIC] panicked at 'assertion failed"]));
        let _ = read_identity(&mut l, None, SHORT);
        let e = no_panic(&l, "during the capture").expect_err("must fail");
        assert!(e.contains("assertion failed"), "{e}");
    }

    #[test]
    fn a_clean_capture_passes_the_panic_check() {
        let mut l = Listener::new(Scripted::new(&[&boot("")]));
        let _ = read_identity(&mut l, Some(BANNER), SHORT);
        assert_eq!(no_panic(&l, "during the capture"), Ok(()));
    }

    /// The two markers are duplicated across a `no_std` boundary that cannot be
    /// imported, so drift is caught by pinning the literals the BSP writes.
    #[test]
    fn the_panic_marker_matches_what_the_bsp_emits() {
        // `korvo1_bsp::io::console::on_panic`: `writeln!(RingWriter, "[PANIC]
        // {info}")`.
        assert_eq!(PANIC_MARKER, "[PANIC]");
        // Pinned against a line shaped as that `writeln!` produces one, so the
        // constant is checked against the emitted form and not just itself.
        let mut l = Listener::new(Scripted::new(&["[PANIC] panicked at 'x', src/lib.rs:9\n"]));
        let _ = l.wait_for(PANIC_MARKER, SHORT);
        assert_eq!(panic_line(&l).as_deref(), Some("[PANIC] panicked at 'x', src/lib.rs:9"));
    }

    /// The drop marker is a contract between two crates that cannot import each
    /// other, so the exact emitted shape is pinned here.
    /// `korvo1_bsp::io::console::drop_marker` formats `"{DROP} {n}B]\n"`, and a
    /// harness that looked for anything else would silently stop vetoing holed
    /// captures — a check that cannot fire, which is worse than no check.
    #[test]
    fn the_drop_marker_matches_what_the_bsp_emits() {
        assert_eq!(DROP_MARKER, "[CONSOLE-DROP");
        let emitted = "[CONSOLE-DROP 512B]\n";
        let mut l = Listener::new(Scripted::new(&[emitted]));
        let _ = l.wait_for(DROP_MARKER, SHORT);
        assert_eq!(console_hole(&l).as_deref(), Some("[CONSOLE-DROP 512B]"));
    }

    #[test]
    fn the_probe_rs_version_banner_is_parsed() {
        assert_eq!(parse_probe_rs_version("probe-rs 0.32.0 (git commit: crates.io)"), Some((0, 32)));
        assert_eq!(parse_probe_rs_version("probe-rs 1.4.7"), Some((1, 4)));
    }

    /// A banner this cannot read must be an error, not a silent pass — the
    /// whole point of the check is that the failure it prevents is quiet.
    #[test]
    fn an_unreadable_version_banner_is_none_not_a_guess() {
        assert_eq!(parse_probe_rs_version(""), None);
        assert_eq!(parse_probe_rs_version("probe-rs unknown"), None);
        assert_eq!(parse_probe_rs_version("probe-rs 0"), None);
    }

    /// The comparison is on `(major, minor)` as a tuple, so 0.9 is correctly
    /// older than 0.32 — the case a string compare gets wrong.
    #[test]
    fn version_ordering_is_numeric_not_lexicographic() {
        assert!(parse_probe_rs_version("probe-rs 0.9.0").expect("parses") < PROBE_RS_MIN);
        assert!(parse_probe_rs_version("probe-rs 0.32.0").expect("parses") >= PROBE_RS_MIN);
        assert!(parse_probe_rs_version("probe-rs 1.0.0").expect("parses") >= PROBE_RS_MIN);
    }

    /// Records every state the lines were driven to, in order. The reset
    /// sequence is pure ordering over this trait, so it is fully testable
    /// without a board — which matters, because every mistake it can make is
    /// one that looks like broken firmware from the outside.
    struct Recorder(std::cell::RefCell<Vec<ControlLines>>);

    impl Recorder {
        fn new() -> Self {
            Self(std::cell::RefCell::new(Vec::new()))
        }
        fn seen(&self) -> Vec<ControlLines> {
            self.0.borrow().clone()
        }
    }

    impl LineControl for Recorder {
        fn set_control_lines(&self, want: ControlLines) -> std::io::Result<()> {
            self.0.borrow_mut().push(want);
            Ok(())
        }
    }

    #[test]
    fn the_serial_line_reset_pulses_en_low_and_releases_it() {
        let r = Recorder::new();
        reset_lines_sequence(&r, "korvo1").expect("driving a recorder cannot fail");
        assert_eq!(
            r.seen(),
            vec![ControlLines::IDLE, ControlLines::RESET, ControlLines::IDLE],
            "must start idle, pull EN low, then release it"
        );
    }

    /// THE property worth a test. `DTR` drives `IO0`, and a chip released from
    /// reset with `IO0` low comes up in the ROM **download mode**: silent, and
    /// indistinguishable from an image that fails to boot. Asserting it at any
    /// point in the sequence would do that, so it is asserted at no point.
    #[test]
    fn the_reset_never_asserts_dtr_which_would_boot_into_download_mode() {
        let r = Recorder::new();
        reset_lines_sequence(&r, "korvo1").expect("recorder");
        assert!(
            r.seen().iter().all(|l| !l.dtr),
            "DTR pulls IO0 low; the board would come up in the ROM downloader, not the app: {:?}",
            r.seen()
        );
    }

    /// The pulse must END with the chip running. A sequence that left `EN` held
    /// low would look exactly like a dead board to everything downstream.
    #[test]
    fn the_reset_leaves_both_lines_released() {
        let r = Recorder::new();
        reset_lines_sequence(&r, "korvo1").expect("recorder");
        assert_eq!(r.seen().last().copied(), Some(ControlLines::IDLE), "the chip must be left running");
    }

    /// `EN` is held low for a real, board-sized interval rather than a
    /// same-instant toggle the hardware would never see.
    #[test]
    fn en_is_held_low_long_enough_for_the_chip_to_see_it() {
        let t0 = std::time::Instant::now();
        reset_lines_sequence(&Recorder::new(), "korvo1").expect("recorder");
        assert!(t0.elapsed() >= EN_LOW_HOLD, "EN must be held for {EN_LOW_HOLD:?}, took {:?}", t0.elapsed());
    }

    /// A failure to drive the lines must name the board and offer the way out,
    /// because the commonest cause is a `port` that is not a serial device.
    #[test]
    fn a_line_that_cannot_be_driven_reports_the_escape_hatch() {
        struct Broken;
        impl LineControl for Broken {
            fn set_control_lines(&self, _: ControlLines) -> std::io::Result<()> {
                Err(std::io::Error::from_raw_os_error(25)) // ENOTTY
            }
        }
        let e = reset_lines_sequence(&Broken, "korvo1").expect_err("must fail");
        assert!(e.contains("korvo1"), "must name the board: {e}");
        assert!(e.contains("espflash"), "must offer the fallback route: {e}");
    }

    /// The Korvo-1's console bridge is a separate chip, so the held-line reset
    /// is available and is the default. Anything that lets go of the port would
    /// be throwing that away.
    #[test]
    fn a_korvo1_defaults_to_the_held_line_reset() {
        assert_eq!(Board::korvo1("0080687f0b72f011861dfd9e1045c30f").reset, Reset::SerialLines);
        assert_eq!(Board::at_port("bench-1", "/dev/serial/by-id/x", CONSOLE_BAUD).reset, Reset::SerialLines);
    }

    /// Addressed by a stable `by-id` symlink built from the CP2102N's serial,
    /// never a tty index — those renumber on replug and would let two runs
    /// claim one board under two names.
    #[test]
    fn a_korvo1_is_addressed_by_a_stable_by_id_symlink_never_a_tty_index() {
        let serial = "0080687f0b72f011861dfd9e1045c30f";
        let b = Board::korvo1(serial);
        assert!(b.port.starts_with("/dev/serial/by-id/"), "{}", b.port);
        assert!(b.port.contains(serial), "{}", b.port);
        assert!(b.port.contains("CP2102N"), "must name the onboard bridge: {}", b.port);
        assert!(!b.port.contains("ttyUSB"), "a tty index renumbers on replug: {}", b.port);
        assert_eq!(b.id, serial, "the lock key must be the stable identity");
    }

    /// The derived path must be exactly what udev creates for this board.
    /// Pinned against a name read off the bench rig, because a prefix that
    /// is nearly right produces a board that is never found and an error
    /// that blames the hardware.
    #[test]
    fn the_derived_path_matches_a_real_udev_name() {
        // Read off the bench rig with `ls -l /dev/serial/by-id/`. Written as
        // one literal rather than a continued one, because a
        // `\`-continuation here silently swallows the indentation and
        // makes the pinned value harder to compare with what udev
        // actually printed.
        const REAL_UDEV_NAME: &str = "/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_0080687f0b72f011861dfd9e1045c30f-if00-port0";
        assert_eq!(Board::korvo1("0080687f0b72f011861dfd9e1045c30f").port, REAL_UDEV_NAME);
    }

    /// The console runs at the BSP's baud without anyone having to say so.
    #[test]
    fn a_korvo1_defaults_to_the_console_baud() {
        assert_eq!(Board::korvo1("s").baud, CONSOLE_BAUD);
    }

    /// A probe is NAMED, not left to probe-rs to choose: on a rig with two ESP
    /// JTAG probes an unqualified reset can restart the other board.
    #[test]
    fn a_jtag_probe_selector_carries_the_espressif_vid_pid() {
        assert_eq!(Board::jtag_probe("24:58:7C:E9:32:48"), "303a:1001:24:58:7C:E9:32:48");
    }
}

/// The on-target tier for the flash decision: what only a live board can prove.
///
/// # Prerequisite (`conventions/testing.md` §4)
///
/// `#[ignore]`d because it needs **the rig**:
///
/// - a Korvo-1 attached over its CP2102N console, running firmware that prints
///   an identity (built with `korvo1_bsp::app_desc!()`);
/// - `KORVO1_HIL_BOARD` set to its **CP2102N adapter serial**, or to a full
///   `/dev/serial/by-id/...` path;
/// - optionally `KORVO1_HIL_BANNER`, the substring its application prints, and
///   `KORVO1_HIL_CYCLES` (default 30).
///
/// ```sh
/// KORVO1_HIL_BOARD=0080687f0b72f011861dfd9e1045c30f cargo test -- --ignored
/// ```
///
/// # Why this cannot be a host test
///
/// The host suite drives [`read_identity`] through a [`Source`] fake, so every
/// decision *about* bytes is proven. What a fake cannot express is the thing
/// that breaks: **bytes produced while nobody was attached**, or an auto-reset
/// circuit that is not wired the way this assumes. A `Scripted` source hands
/// over its script whenever it is asked, so it cannot lose a line to a port
/// that was closed, to a reset that never happened, or to a board that came up
/// in the ROM downloader.
///
/// A 30-cycle default is deliberate. The flash decision rests entirely on this
/// parse, and below 30/30 the guard is guessing rather than deciding — a single
/// miss is the difference between a reliable reset and one that races.
#[cfg(test)]
pub(crate) mod ontarget {
    use std::time::Duration;

    use super::{Board, Capture, IDENTITY_BUDGET, no_holes, no_panic, read_identity, reset_attached};
    use crate::{flash::FlashConfig, listen::Listener, serial::DrainedSource};

    /// A required environment variable, or a failure that says how to run this
    /// tier. A panic rather than a silent skip: a hardware test that quietly
    /// passes when its prerequisite is absent is the "green because unrun"
    /// defect this crate exists to remove.
    fn required(var: &str) -> String {
        std::env::var(var).unwrap_or_else(|_| {
            panic!(
                "{var} is unset. This tier needs the rig:\n  \
                 KORVO1_HIL_BOARD=<CP2102N-serial|/dev/serial/by-id/…> cargo test -- --ignored\n\
                 The board must run firmware that prints an identity (`app_desc!`)."
            )
        })
    }

    /// The board under test, addressed the one way this crate addresses one.
    ///
    /// A leading `/` means a full path — how a board on some other bridge is
    /// named. Decided by shape rather than a second variable nobody remembers
    /// to set.
    pub(crate) fn board() -> Board {
        let b = required("KORVO1_HIL_BOARD");
        if b.starts_with('/') {
            // The id is NOT the path. `BoardLock::acquire` panics on an id
            // starting `/dev/` and would otherwise build a lockfile name out of
            // its slashes. The by-id file name is the stable part and is
            // filesystem-safe.
            let id = b.rsplit('/').next().unwrap_or(&b);
            Board::at_port(id, &b, crate::serial::CONSOLE_BAUD)
        } else {
            Board::korvo1(&b)
        }
    }

    /// How to write to the board under test. One chip on this rig, so the
    /// default is the right one; overridable for a bench that is not a Korvo-1.
    pub(crate) fn flash_config() -> FlashConfig {
        std::env::var("KORVO1_HIL_CHIP").map_or_else(|_| FlashConfig::korvo1(), |c| FlashConfig::for_chip(&c))
    }

    /// The application banner, if the caller named one. Optional on purpose:
    /// without it `read_identity` collapses "booted but cannot say what it is"
    /// into "no identity", which is a weaker answer but never a wrong one.
    pub(crate) fn banner() -> Option<String> {
        std::env::var("KORVO1_HIL_BANNER").ok()
    }

    fn cycles(var: &str, default: usize) -> usize {
        std::env::var(var).ok().and_then(|s| s.parse().ok()).unwrap_or(default)
    }

    /// Every reset must yield the identity, and yield the SAME one.
    ///
    /// The count is the point: one success proves the happy path, and the
    /// failures that matter here are intermittent — a line lost to a race shows
    /// up as 29/30, which is indistinguishable from 30/30 if you only look
    /// once.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 printing an identity, KORVO1_HIL_BOARD=<serial>"]
    fn every_reset_yields_the_identity() {
        let (board, banner) = (board(), banner());
        let n = cycles("KORVO1_HIL_CYCLES", 30);
        let port = DrainedSource::open(&board.port, board.baud).expect("open the board");
        let mut l = Listener::new(port);

        let mut first: Option<String> = None;
        for i in 1..=n {
            // Carried into the failure below rather than dropped: a reset
            // that could not be isolated is the first explanation for a missed
            // identity, and reporting it saves guessing at a race.
            let iso = reset_attached(&board, &mut l).unwrap_or_else(|e| panic!("cycle {i}: reset: {e}"));
            let cap =
                read_identity(&mut l, banner.as_deref(), IDENTITY_BUDGET).unwrap_or_else(|e| panic!("cycle {i}: {e}"));
            no_holes(&l, &format!("cycle {i}")).unwrap_or_else(|e| panic!("cycle {i}: {e}"));
            no_panic(&l, &format!("cycle {i}")).unwrap_or_else(|e| panic!("cycle {i}: {e}"));

            let Capture::Identified(id) = cap else {
                panic!(
                    "cycle {i} of {n}: no identity ({iso:?}). One miss is the defect — the flash \
                     decision rests on this parse"
                );
            };
            match &first {
                None => first = Some(id.to_string()),
                // The board did not change between cycles, so neither may this.
                // A differing identity means a stale line was matched, which is
                // the failure the isolation logic exists to prevent.
                Some(f) => assert_eq!(&id.to_string(), f, "cycle {i}: identity changed without a flash"),
            }
        }
    }

    /// A reset must isolate the boot it causes from the one before it.
    ///
    /// Asserted, not merely reported: on a board quiet enough to be a valid
    /// subject for this tier it must never happen, and when it does every later
    /// match here is suspect. A firmware that legitimately never falls silent —
    /// `rgb_scanout` while it is rendering — is not a subject for this tier;
    /// its boots cannot be told apart by any means this crate has.
    #[test]
    #[ignore = "needs the rig: a Korvo-1 printing an identity, KORVO1_HIL_BOARD=<serial>"]
    fn resets_isolate_the_boot_they_cause() {
        use super::Isolation;
        let board = board();
        let n = cycles("KORVO1_HIL_ISOLATION_CYCLES", 10);
        let port = DrainedSource::open(&board.port, board.baud).expect("open the board");
        let mut l = Listener::new(port);

        let mut chatty = 0;
        for i in 1..=n {
            let iso = reset_attached(&board, &mut l).unwrap_or_else(|e| panic!("cycle {i}: reset: {e}"));
            if iso == Isolation::Chatty {
                chatty += 1;
            }
            // Let the board finish booting, so the next cycle's quiesce is
            // measuring a settled board rather than the tail of this boot.
            let _ = read_identity(&mut l, banner().as_deref(), Duration::from_secs(5));
        }
        assert_eq!(chatty, 0, "{chatty} of {n} resets could not be isolated — a wait may match the PREVIOUS boot");
    }
}
