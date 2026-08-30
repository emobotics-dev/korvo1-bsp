// SPDX-License-Identifier: MIT OR Apache-2.0
//! `korvo1-hil` — a hardware-in-the-loop harness for the ESP32-S31-Korvo-1:
//! claim a board, drive it, preserve its evidence, judge the result.
//!
//! A **host** tool (`std`, Linux), specific to no application. Dependencies are
//! confined to parsing a command line and a config file, plus two ioctls and an
//! inotify watch; the run logic takes none, so its tests are instant. The
//! manifest says where that line falls.
//!
//! It exists rather than a shell script because a runner's failures are
//! structural: no guaranteed release leaks a tty and makes a live board look
//! dead, truncate-then-retry destroys the evidence for the failure it is
//! recovering from, and knowledge that lives in prose has no testable unit.
//! [`Drop`] and an append-only capture make the first two guarantees rather
//! than reminders; separating decisions from I/O makes the third testable.
//!
//! ## What this board gives the harness
//!
//! The Korvo-1's console is a **CP2102N, a separate chip from the ESP32-S31**.
//! Resetting the SoC does not re-enumerate the bridge, so the harness pulses
//! `EN` on the descriptor it is already holding and the capture spans the
//! entire boot — no release, no re-open, no window in which the board's first
//! words go nowhere. [`board::Reset::SerialLines`] is built on that, and it is
//! why the default route needs neither a debug probe nor a subprocess.
//!
//! ## What the board has to tell it, because nothing else can
//!
//! Two facts a capture cannot infer, so the firmware announces them and this
//! crate refuses to conclude anything past either.
//!
//! `korvo1-bsp`'s console ring is 4 KiB and overwrites its **oldest** bytes —
//! an unmarked overrun is therefore indistinguishable from an image that
//! carries no identity, and the only symptom is a flash nobody asked for. The
//! BSP counts the loss beside the buffer and every drain writes that count
//! straight to the UART ([`board::DROP_MARKER`]), so [`board::no_holes`] is
//! evidence rather than inference. Against an image built before that marker
//! existed the check is blind, not safe.
//!
//! A panicked board goes **quiet**, which every wait here reports as a deadline
//! — sending the next reader at the budget instead of at the panic. The BSP's
//! handler flushes synchronously before resetting, so the message does reach
//! the wire ([`board::PANIC_MARKER`]) and [`board::no_panic`] turns it into the
//! failure it is.
//!
//! ## Module boundaries
//!
//! Stated so each file obviously passes or fails on sight.
//!
//! - [`wait`] — an unobservable condition as a bounded wait that says why it
//!   gave up. Knowing what the condition is fails this.
//! - [`lock`] — an exclusive claim on a named resource, and its release.
//! - [`serial`] — getting bytes off a tty.
//! - [`listen`] — bytes accumulated for a run, and the decision to stop
//!   waiting.
//! - [`identity`] — bytes into an identity, from a console line or an ELF.
//! - [`config`] — a config file in, board definitions out. An adapter serial is
//!   a fact about a *rig*, so it lives in `hil.toml` and the tooling takes a
//!   name.
//! - [`board`] — the board as a thing that can be named, restarted and asked
//!   what it is.
//! - [`flash`] — deciding whether this board needs this image, and proving the
//!   write took.
//!
//! [`report`] and [`gate`] are optional and nothing else depends on them: they
//! are for consumers wanting a *measured* run judged. What a run measures, and
//! what counts as too slow, stay with the domain that knows.

pub mod board;
pub mod config;
pub mod flash;
pub mod gate;
pub mod identity;
pub mod listen;
pub mod lock;
pub mod report;
pub mod serial;
pub mod wait;
