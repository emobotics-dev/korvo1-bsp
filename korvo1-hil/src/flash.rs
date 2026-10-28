// SPDX-License-Identifier: MIT OR Apache-2.0
//! Writing an image only when the board is not already running it.
//!
//! Boundary: **deciding whether this board needs this image, acting on that,
//! and proving the action took.** Reading the identity fails that sentence
//! ([`crate::board`]).
//!
//! [`ensure_image`] resets, reads what the board is running, writes only if it
//! differs, and **re-verifies afterwards**. Asking is far cheaper than a write
//! — 16 MB of flash over a 115200-baud-console board is not a thing to spend on
//! a diagnosis nobody made. It replaces a stamp file, which answers *what do we
//! believe we flashed?* and is wrong whenever a flash went around the guard —
//! `cargo run` on this repo is exactly such a flash, since the runner is
//! `espflash flash --monitor`.
//!
//! The hash is computed here rather than read from the ELF: the descriptor's
//! `app_elf_sha256` is **all-zero in a linked ELF**, since `espflash` computes
//! it over the file and patches it in at flash time. That the two agree is a
//! property of `espflash`, and is checked rather than assumed — a verification
//! reporting a different hash fails loudly instead of being written off.

use std::{
    path::{Path, PathBuf},
    process::Command,
    time::Duration,
};

use crate::{
    board::{self, Board, Capture},
    identity::{self, Identity},
    listen::{Listener, Source},
    serial::{self, DrainedSource, SerialSource},
    wait,
};

/// The identity an image file *should* produce once it is on a board.
///
/// Carries **both** descriptor name fields, because what the board prints as
/// its "mark" depends on how the firmware was built, and an ELF cannot tell
/// which from one field alone:
///
/// - with `korvo1-bsp`'s `identity` feature, the mark is the descriptor's
///   `version` (the git build mark) and `version=` carries the crate version;
/// - without it, the mark is the descriptor's `project_name` (the binary name)
///   and `version=` carries the descriptor's `version`.
///
/// The second is what this repo builds today — `identity`'s `app_desc!` arm
/// reads `env!("KORVO1_BSP_BUILD_MARK")` and nothing sets it yet — but both
/// shapes are checked explicitly rather than guessed at, so wiring the build
/// mark up later needs no change here. See [`ExpectedImage::matched_by`].
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ExpectedImage {
    /// The descriptor's `version` field.
    pub version: String,
    /// The descriptor's `project_name` field.
    pub project_name: String,
    /// The leading hex of `sha256` over the ELF file, truncated to the width
    /// the board prints.
    pub sha256_prefix: String,
}

impl ExpectedImage {
    /// Does `have` describe this image?
    ///
    /// The hash must always match — it is the only half that can see an
    /// uncommitted edit. The name half is accepted in **either** of the two
    /// shapes above, and in the plain shape the reported `version=` is checked
    /// too, so a match still pins both descriptor fields rather than one.
    #[must_use]
    pub fn matched_by(&self, have: &Identity) -> bool {
        if have.sha256_prefix != self.sha256_prefix {
            return false;
        }
        // `identity` build: the mark IS the descriptor's version field.
        let as_identity = have.mark == self.version;
        // Plain build: the mark is the binary name, and `version=` is the
        // descriptor's version.
        let as_plain = have.mark == self.project_name && have.version == self.version;
        as_identity || as_plain
    }
}

impl core::fmt::Display for ExpectedImage {
    /// **Labelled, deliberately not mirroring** what a board prints.
    ///
    /// Which shape a board uses depends on whether its firmware carries the
    /// `identity` feature, and `fmt` has no [`Identity`] to branch on — only
    /// [`ExpectedImage::matched_by`] does. Rendering one shape unconditionally
    /// therefore mislabels the other, putting the binary name where the mark
    /// goes and the mark after `version=`, which reads as a corrupted value in
    /// the one line a person uses to judge whether a write was warranted.
    ///
    /// Labels make the two lines honestly different shapes rather than the same
    /// shape with the values shuffled.
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(f, "project_name={} version={} app_elf_sha256={}", self.project_name, self.version, self.sha256_prefix)
    }
}

/// How to write an image to this board.
///
/// Everything here is a per-project fact rather than a property of the harness,
/// so it is stated by the caller rather than guessed.
///
/// **There is deliberately no `flash_mode` field.** The ROM loads the
/// second-stage bootloader in the mode written in that bootloader's header and
/// cannot boot quad, so passing `-m qio` puts quad in the header and the image
/// stops loading — the repo's `.cargo/config.toml` records an earlier attempt
/// that did exactly that. Quad is reached by flashing a bootloader built for it
/// (`espflash flash --bootloader …`), which is a different argument and a
/// deliberate act, not a default this harness should be able to trip over.
#[derive(Debug, Clone)]
pub struct FlashConfig {
    /// `espflash`'s `--chip`, e.g. `esp32s31`.
    pub chip: String,
    /// `--flash-size`, e.g. `16mb`. `None` leaves espflash's default.
    pub flash_size: Option<String>,
    /// `--flash-freq`.
    ///
    /// Defaults to `80mhz` in [`FlashConfig::korvo1`] deliberately, matching
    /// the repo's `cargo run` runner: espflash's own default for this chip
    /// is 40 MHz, LVGL renders from flash through the cache, and doubling
    /// the clock took the benchmark from 73 ms to 50 ms a frame. A
    /// measurement must not silently depend on which tool wrote the image.
    pub flash_freq: Option<String>,
    /// `--partition-table`. `None` uses espflash's built-in layout.
    pub partition_table: Option<PathBuf>,
}

impl FlashConfig {
    /// The Korvo-1 defaults this repo builds with — the same settings the
    /// `.cargo/config.toml` runner passes, so `cargo run` and the harness write
    /// byte-identical images.
    #[must_use]
    pub fn korvo1() -> Self {
        Self { chip: "esp32s31".into(), flash_size: None, flash_freq: Some("80mhz".into()), partition_table: None }
    }

    /// Defaults for a named `espflash` chip, falling back to the Korvo-1's for
    /// anything this crate has no opinion about — with `chip` set as asked, so
    /// an unknown target is still addressable rather than silently rewritten.
    #[must_use]
    pub fn for_chip(chip: &str) -> Self {
        match chip {
            "esp32s31" => Self::korvo1(),
            other => Self { chip: other.to_string(), ..Self::korvo1() },
        }
    }
}

/// What [`ensure_image`] did.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Ensured {
    /// The board already ran the image; nothing was written.
    AlreadyCurrent(Identity),
    /// The image was written and the board then confirmed it, with the reason
    /// the write was spent.
    Flashed { why: String, now: Identity },
}

/// The identity an ELF should produce: its descriptor mark, plus `sha256` of
/// the file truncated to `hash_prefix_len` hex characters.
///
/// `sha256sum` is shelled out to for the same reason `stty` and `espflash` are:
/// the run logic takes no dependencies, and coreutils is already a hard
/// requirement of anything driving a board.
///
/// # Errors
/// If the file cannot be read, carries no application descriptor, or
/// `sha256sum` cannot be run.
pub fn identity_of_elf(elf: &Path, hash_prefix_len: usize) -> Result<ExpectedImage, String> {
    let bytes = std::fs::read(elf).map_err(|e| format!("cannot read {}: {e}", elf.display()))?;
    let desc = identity::from_elf(&bytes).ok_or_else(|| {
        format!("no esp-idf application descriptor in {} — was it built with `korvo1_bsp::app_desc!()`?", elf.display())
    })?;

    let out = Command::new("sha256sum").arg(elf).output().map_err(|e| format!("cannot run sha256sum: {e}"))?;
    if !out.status.success() {
        return Err(format!("sha256sum failed for {}", elf.display()));
    }
    let full = String::from_utf8_lossy(&out.stdout);
    let hex = full.split_whitespace().next().unwrap_or_default();
    let prefix = hex
        .get(..hash_prefix_len)
        .ok_or_else(|| format!("sha256sum gave only {} hex chars for {}", hex.len(), elf.display()))?;

    Ok(ExpectedImage {
        version: desc.version,
        project_name: desc.project_name,
        sha256_prefix: prefix.to_ascii_lowercase(),
    })
}

/// Write `elf` to the board.
///
/// The caller must not hold the port — espflash needs it exclusively.
/// [`Listener::across_reset`] is what guarantees that.
///
/// # Errors
/// If espflash cannot be run, or reports failure.
pub fn flash_image(cfg: &FlashConfig, port: &str, elf: &Path) -> Result<(), String> {
    let mut cmd = Command::new("espflash");
    cmd.args(["flash", "--chip", &cfg.chip, "--port", port, "--non-interactive"]);
    if let Some(t) = &cfg.partition_table {
        cmd.arg("--partition-table").arg(t);
    }
    if let Some(s) = &cfg.flash_size {
        cmd.args(["--flash-size", s]);
    }
    if let Some(f) = &cfg.flash_freq {
        cmd.args(["--flash-freq", f]);
    }
    let out = cmd.arg(elf).output().map_err(|e| {
        format!(
            "cannot run espflash: {e} — is it installed?\n\
             ESP32-S31 support landed after espflash 4.5.0, so a release build may not know \
             `--chip esp32s31`; install from git (see .devcontainer/Dockerfile)."
        )
    })?;
    if out.status.success() {
        return Ok(());
    }
    let err = String::from_utf8_lossy(&out.stderr);
    Err(format!(
        "espflash could not write {} to {port}: {}",
        elf.display(),
        err.lines().rev().take(5).collect::<Vec<_>>().join(" | ")
    ))
}

/// Make sure `board` is running `elf`, writing it only if it is not.
///
/// `l` must already have been reset by the caller and have had its identity
/// read — this consumes that capture rather than causing a second reset.
///
/// # Errors
/// If the port dies, the write fails, or the board does not report the expected
/// image afterwards. A capture that cannot be trusted is **not** an error here:
/// it is a reason to write the image.
pub fn ensure_image(
    l: &mut Listener<DrainedSource>,
    board: &Board,
    cfg: &FlashConfig,
    elf: &Path,
    capture: &Capture,
    banner: Option<&str>,
    hash_prefix_len: usize,
) -> Result<Ensured, String> {
    let want = identity_of_elf(elf, hash_prefix_len)?;
    let hole = board::console_hole(l);
    let panicked = board::panic_line(l);

    // Every reason to flash, decided before touching anything, so the log says
    // WHY a write is being spent. Ordered so it says the most useful thing: a
    // holed capture, a panicked board and a board that never booted are all
    // "nothing is proved", and the answer to that is to write the image, not to
    // give up.
    let why = match (capture, hole.as_deref(), panicked.as_deref()) {
        (_, Some(marker), _) => Some(format!("the capture has a hole ({marker}), so nothing is proved")),
        // A panic before the application could name itself leaves an identity
        // we cannot trust — and a firmware that panics on boot is precisely
        // what a fresh image repairs. Reported as the reason so the write is
        // not mistaken for a routine one.
        (Capture::NoIdentity | Capture::NoApplication, _, Some(line)) => {
            Some(format!("the board panicked before naming itself — {line}"))
        }
        (Capture::NoApplication, ..) => {
            Some("the board never reached the application — a bad or erased image".to_string())
        }
        (Capture::NoIdentity, ..) => Some("the board booted but printed no identity".to_string()),
        (Capture::Identified(have), ..) if !want.matched_by(have) => Some(format!("board has {have}, image is {want}")),
        (Capture::Identified(have), ..) => return Ok(Ensured::AlreadyCurrent(have.clone())),
    };
    let why = why.unwrap_or_else(|| "unknown".to_string());

    // The port must be released for espflash, which opens it exclusively. This
    // is the one place the Korvo-1's held-console advantage is given up, and it
    // is given up to a tool that cannot share a tty rather than by choice.
    let (b, e) = (board.clone(), elf.to_path_buf());
    let cfg = cfg.clone();
    l.across_reset(|| {
        // A board carrying a bad image can re-enumerate repeatedly, so espflash
        // must not be pointed at it mid-cycle. The path is stable, so the only
        // question is whether the device is present right now.
        //
        // `openable` is the RIGHT probe here, unlike below: what follows is
        // `espflash`, which wants the port to itself and does not care what the
        // board said beforehand. Discarding those bytes costs nothing. The
        // distinction is the whole rule — a throwaway open is honest in front
        // of a *tool*, and destructive in front of a *reader*.
        wait::until(
            &format!("board {} to be addressable for flashing", b.id),
            board::RETURN_BUDGET,
            board::RETURN_GAP,
            || SerialSource::openable(&b.port),
        )?;
        flash_image(&cfg, &b.port, &e)?;
        // Re-attach WITHOUT resetting. espflash resets the board itself after a
        // write, but that reset happens while nobody holds the port — so the
        // boot it produces is unobservable. Take the port back first, then
        // reset deliberately below with the listener attached.
        //
        // Opening for real IS the probe. A poll on `SerialSource::openable`
        // here would open and immediately close, discarding whatever the open's
        // read URBs fetched — so the poll in front of a reader consumes exactly
        // the boot it is waiting for. A failed open is already the "not back
        // yet" signal.
        serial::open_when_back(&b.port, b.baud, board::RETURN_BUDGET)
            .map_err(|err| format!("board {} after the write: {err}", b.id))
    })?;

    // Now attached, so this boot IS observable — the same ordering the first
    // read relies on. Verifying through a reset we caused while listening is
    // what makes "the flash took" a fact rather than espflash's opinion.
    // Isolation is deliberately not propagated here: the verification below
    // compares the content hash, so a stale identity from the pre-flash boot
    // cannot pass as the new image — it fails as "flash did not take", loudly.
    let _ = board::reset_attached(board, l)?;

    // Verify the write TOOK. A flash that reported success and left the board
    // running something else must not pass silently — that is the failure a
    // stamp file can never detect, and the whole reason for asking the board.
    board::no_holes(l, "after flashing")?;
    match board::read_identity(l, banner, board::IDENTITY_BUDGET)? {
        Capture::Identified(now) if want.matched_by(&now) => {
            // Only now: a freshly written image that panics on boot is a bad
            // image, and reporting the flash as a success would send the next
            // reader looking at the test instead of at the firmware.
            board::no_panic(l, "after flashing")?;
            Ok(Ensured::Flashed { why, now })
        }
        Capture::Identified(now) => Err(format!(
            "flash did not take: board reports {now}, image is {want}.\n\
             If the marks agree and only the hash differs, `espflash`'s app_elf_sha256 is not \
             sha256 of the ELF file, and this guard's comparison is unsound — do not paper over it."
        )),
        Capture::NoIdentity | Capture::NoApplication => {
            // A panic here says WHY the board did not name itself, which is far
            // more useful than "the image may be bad".
            board::no_panic(l, "after flashing")?;
            Err(format!(
                "board {} did not name itself after flashing {} — the image may be bad",
                board.id,
                elf.display()
            ))
        }
    }
}

/// A bounded wait for an arbitrary substring, for callers gating on bring-up.
///
/// # Errors
/// If the marker never appears, or the port dies.
pub fn await_marker<S: Source>(l: &mut Listener<S>, marker: &str, budget: Duration) -> Result<String, String> {
    match l.wait_for_line(marker, budget) {
        crate::listen::Outcome::Matched(line) => Ok(line),
        crate::listen::Outcome::DeadlineExpired => {
            // A panicked board goes quiet, so this deadline is the shape a
            // panic takes if nothing looks for it. Say which it
            // was.
            board::no_panic(l, &format!("waiting for {marker:?}"))?;
            Err(format!("never printed {marker:?} within {budget:?} of a reset — it did not come up"))
        }
        crate::listen::Outcome::SourceFailed(m) => Err(m),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn ident(mark: &str, version: &str, sha: &str) -> Identity {
        Identity { mark: mark.into(), version: version.into(), sha256_prefix: sha.into() }
    }

    /// An `identity`-feature build: the descriptor's version field holds the
    /// git build mark, and `project_name` is the binary name.
    fn want_identity() -> ExpectedImage {
        ExpectedImage {
            version: "korvo1-bsp/rgb_scanout/3e42489".into(),
            project_name: "rgb_scanout".into(),
            sha256_prefix: "d862a888b3f7".into(),
        }
    }

    /// A plain build — what this repo produces today, since nothing sets
    /// `KORVO1_BSP_BUILD_MARK`.
    fn want_plain() -> ExpectedImage {
        ExpectedImage {
            version: "0.1.0".into(),
            project_name: "rgb_scanout".into(),
            sha256_prefix: "515d5577fa8e".into(),
        }
    }

    #[test]
    fn an_identity_build_matches_on_the_mark() {
        assert!(want_identity().matched_by(&ident("korvo1-bsp/rgb_scanout/3e42489", "0.1.0", "d862a888b3f7")));
    }

    /// THE case that matters most here, because it is the only shape this repo
    /// currently builds. Without the `identity` feature the board prints its
    /// BINARY NAME as the mark and the descriptor's version as `version=` — so
    /// a comparison that only ever looked at the descriptor's version field
    /// would see `rgb_scanout` vs `0.1.0`, declare a mismatch, and reflash
    /// a board that was already correct. Every time.
    #[test]
    fn a_plain_build_matches_on_the_binary_name_and_version() {
        assert!(want_plain().matched_by(&ident("rgb_scanout", "0.1.0", "515d5577fa8e")));
    }

    /// THE case the hash exists for: same names, different uncommitted edits.
    #[test]
    fn one_mark_with_two_contents_does_not_match() {
        assert!(!want_identity().matched_by(&ident("korvo1-bsp/rgb_scanout/3e42489", "0.1.0", "0102030405ff")));
        assert!(!want_plain().matched_by(&ident("rgb_scanout", "0.1.0", "0102030405ff")));
    }

    /// The hash alone must not carry a match — it does not say which program.
    /// This repo ships three examples, so the case is real.
    #[test]
    fn one_content_with_two_marks_does_not_match() {
        assert!(!want_identity().matched_by(&ident("korvo1-bsp/ppa_compose/3e42489", "0.1.0", "d862a888b3f7")));
        assert!(!want_plain().matched_by(&ident("ppa_compose", "0.1.0", "515d5577fa8e")));
    }

    /// In the plain shape the reported `version=` is checked too, so a match
    /// pins both descriptor fields rather than just the binary name.
    #[test]
    fn a_plain_build_with_the_wrong_version_does_not_match() {
        assert!(!want_plain().matched_by(&ident("rgb_scanout", "0.2.0", "515d5577fa8e")));
    }

    #[test]
    fn the_expected_image_names_both_halves_when_displayed() {
        let s = want_identity().to_string();
        assert!(s.contains("korvo1-bsp/rgb_scanout/3e42489"), "{s}");
        assert!(s.contains("d862a888b3f7"), "{s}");
    }

    /// Every field is **labelled**, so an `identity` build cannot render as the
    /// plain shape with its values shuffled — which reads as a corrupted value
    /// rather than as a mismatch.
    #[test]
    fn every_field_is_labelled_so_the_shape_cannot_be_misread() {
        let s = want_identity().to_string();
        assert!(s.starts_with("project_name="), "the leading field must say what it is: {s}");
        assert!(s.contains("version=korvo1-bsp/rgb_scanout/3e42489"), "the mark is the descriptor's version here: {s}");
        assert!(s.contains("app_elf_sha256=d862a888b3f7"), "{s}");
    }

    #[test]
    fn a_missing_elf_is_named_in_the_error() {
        let e = identity_of_elf(Path::new("/definitely/not/an/elf"), 12).expect_err("must fail");
        assert!(e.contains("/definitely/not/an/elf"), "the error must name the file: {e}");
    }

    /// A file with no descriptor is refused with an actionable message rather
    /// than yielding an empty mark that would mismatch forever.
    #[test]
    fn a_file_without_a_descriptor_is_refused_with_a_reason() {
        let p = std::env::temp_dir().join(format!("korvo1-hil-noelf-{}", std::process::id()));
        std::fs::write(&p, b"not an elf, no magic word here").expect("write temp");
        let e = identity_of_elf(&p, 12).expect_err("must fail");
        let _ = std::fs::remove_file(&p);
        assert!(e.contains("app_desc!"), "must say what is missing: {e}");
    }

    /// The harness must write the same image `cargo run` does, or a measurement
    /// silently depends on which tool flashed it. Both are 80 MHz on esp32s31.
    #[test]
    fn the_korvo1_default_matches_the_repos_cargo_runner() {
        assert_eq!(FlashConfig::korvo1().chip, "esp32s31");
        assert_eq!(FlashConfig::korvo1().flash_freq.as_deref(), Some("80mhz"));
    }

    /// An unknown chip stays addressable rather than being silently rewritten
    /// to the S31 — the harness has no opinion about a board it does not
    /// know.
    #[test]
    fn an_unknown_chip_keeps_its_own_name() {
        assert_eq!(FlashConfig::for_chip("esp32c6").chip, "esp32c6");
    }
}

/// The on-target tier for [`ensure_image`]: the decision that spends a flash.
///
/// # Prerequisite (`conventions/testing.md` §4)
///
/// `#[ignore]`d because it needs **the rig**, plus the image the board runs:
///
/// - `KORVO1_HIL_BOARD` — the CP2102N adapter serial, or a full
///   `/dev/serial/by-id` path;
/// - `KORVO1_HIL_IMAGE` — the ELF to ensure. Any image the board can run; the
///   first cycle writes it if it differs, which is what establishes the state
///   the rest of the test is about;
/// - optionally `KORVO1_HIL_BANNER`, and `KORVO1_HIL_SKIP_RUNS` (default 10).
///
/// ```sh
/// KORVO1_HIL_BOARD=0080687f0b72f011861dfd9e1045c30f \
///   KORVO1_HIL_IMAGE=target/riscv32imafc-unknown-none-elf/release/examples/rgb_scanout \
///   cargo test -- --ignored
/// ```
///
/// # What it catches that a host test cannot
///
/// A subtly wrong comparison does not fail — it **flashes**, correctly-looking,
/// on every run. That costs wall-clock and NOR endurance each time and is
/// invisible unless someone counts. The host suite proves `matched_by` against
/// constructed pairs; it cannot prove that the pair `ensure_image` builds from
/// a real board and a real ELF agrees.
#[cfg(test)]
mod ontarget {
    use std::path::PathBuf;

    use super::{Ensured, ensure_image};
    use crate::{
        board::{
            self, IDENTITY_BUDGET,
            ontarget::{banner, board, flash_config},
        },
        listen::Listener,
        serial::DrainedSource,
    };

    /// Consecutive `ensure_image` runs on an unchanged image must all skip.
    ///
    /// Cycle 1 may write — that is how the state is established without
    /// requiring the caller to have flashed by hand first. Every cycle after it
    /// must skip, because nothing changed in between. One spurious flash is the
    /// whole defect: it means the comparison is wrong in a way that still
    /// produces a working board, so nothing else will ever complain.
    #[test]
    #[ignore = "needs the rig: KORVO1_HIL_BOARD=<serial> KORVO1_HIL_IMAGE=<ELF>"]
    fn an_unchanged_image_is_never_reflashed() {
        let elf = PathBuf::from(
            std::env::var("KORVO1_HIL_IMAGE")
                .expect("KORVO1_HIL_IMAGE is unset — this tier needs the ELF the board runs"),
        );
        let (b, banner) = (board(), banner());
        let runs: usize = std::env::var("KORVO1_HIL_SKIP_RUNS").ok().and_then(|s| s.parse().ok()).unwrap_or(10);
        let cfg = flash_config();

        let mut flashed = 0;
        for i in 1..=runs {
            let port = DrainedSource::open(&b.port, b.baud).expect("open the board");
            let mut l = Listener::new(port);
            // A reset that could not be isolated makes the identity read below
            // suspect, and a suspect read is what spends a flash — so it fails
            // here rather than being discovered as a spurious write.
            let iso = board::reset_attached(&b, &mut l).unwrap_or_else(|e| panic!("run {i}: reset: {e}"));
            assert_eq!(iso, board::Isolation::Clean, "run {i}: reset not isolated; a stale line may be read");
            let cap = board::read_identity(&mut l, banner.as_deref(), IDENTITY_BUDGET)
                .unwrap_or_else(|e| panic!("run {i}: {e}"));

            // The board decides the comparison width, so read it back rather
            // than assuming: the ELF side truncates to match what the board
            // prints, never the other way round.
            let width = match &cap {
                board::Capture::Identified(id) => id.hash_prefix_len(),
                _ => crate::identity::HASH_PREFIX_LEN,
            };
            match ensure_image(&mut l, &b, &cfg, &elf, &cap, banner.as_deref(), width)
                .unwrap_or_else(|e| panic!("run {i}: {e}"))
            {
                Ensured::AlreadyCurrent(_) => {}
                Ensured::Flashed { why, .. } => {
                    flashed += 1;
                    assert_eq!(i, 1, "run {i} of {runs} flashed an UNCHANGED image — {why}");
                }
            }
        }
        assert!(flashed <= 1, "{flashed} writes across {runs} runs on one image");
    }
}
