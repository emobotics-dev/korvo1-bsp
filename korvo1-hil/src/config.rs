// SPDX-License-Identifier: MIT OR Apache-2.0
//! Which boards this rig has, and how to reach them — kept out of the source.
//!
//! Boundary: **a config file in, board definitions out.** Opening a port fails
//! that sentence ([`crate::serial`]).
//!
//! A board's adapter serial, and the `/dev/serial/by-id/...` name derived from
//! it, is a fact about **a rig** rather than about this crate: hardware gets
//! swapped and there may be a second rig. Baking either into source or a
//! wrapper script makes every such change a code change — the per-run editing
//! this harness exists to end. So boards are named here and the tooling takes a
//! name.
//!
//! Every table is `deny_unknown_fields`: a typo **fails the run naming the
//! line** rather than leaving a setting at a default its author thought they
//! had overridden.
//!
//! ```toml
//! default_rig = "bench"
//!
//! [rigs.bench.korvo1]
//! serial = "0080687f0b72f011861dfd9e1045c30f"  # the CP2102N's; the by-id path
//!                                              # is derived from it
//! banner = "rgb_scanout"                       # optional: buys the
//!                                              # did-it-boot distinction
//!
//! [rigs.bench.other]        # some other bridge: name the port, and give it a
//! port = "/dev/serial/by-id/usb-FTDI_FT232R_A50285BI-if00-port0"
//! id   = "bench-ft232-A50285BI"                # stable id of its own
//! baud = 115200
//! ```

use std::{
    collections::BTreeMap,
    path::{Path, PathBuf},
};

use serde::Deserialize;

use crate::{
    board::{Board, Reset},
    flash::FlashConfig,
    serial::CONSOLE_BAUD,
};

/// The file name looked for when none is given.
pub const FILE_NAME: &str = "hil.toml";

/// The environment variable naming a config file explicitly.
pub const ENV_VAR: &str = "KORVO1_HIL_CONFIG";

/// One board, as the config describes it.
///
/// Every field is optional because a board is addressed one of two ways, and
/// because the flash settings only matter to callers that flash.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct BoardConfig {
    /// The onboard CP2102N's USB serial number. The `by-id` path is derived
    /// from it, so it is not restated.
    pub serial: Option<String>,
    /// An explicit device path, for a board whose `by-id` name this crate does
    /// not construct.
    pub port: Option<String>,
    /// The stable lock key. Required with `port`; derived from `serial`
    /// otherwise.
    pub id: Option<String>,
    /// Console baud. Defaults to [`CONSOLE_BAUD`], which is what the BSP brings
    /// UART0 up at — override only for firmware that changed it.
    pub baud: Option<u32>,
    /// A substring the application prints after its identity. Optional, and
    /// what it buys is the "never reached the application" distinction — see
    /// [`crate::board::read_identity`].
    pub banner: Option<String>,
    /// How to restart the board:
    ///
    /// - `"serial-lines"` — pulse the console tty's `RTS` line from this
    ///   process, **without letting go of the port**. The default, and on this
    ///   board strictly the best: the CP2102N does not reset with the SoC.
    /// - `"probe-rs"` — over JTAG, through the SoC's USB-Serial-JTAG. Needs
    ///   `chip`, and needs a `probe-rs` that knows the ESP32-S31.
    /// - `"espflash"` — the same RTS pulse, but from a subprocess that needs
    ///   the port to itself. The recovery route, because releasing the port
    ///   across a reset loses the boot output that the reset exists to read.
    pub reset: Option<String>,
    /// Which debug probe, as `VID:PID:Serial`. Only meaningful with
    /// `reset = "probe-rs"` — a rig with several probes must say which, or a
    /// reset can hit the wrong board.
    pub probe: Option<String>,
    /// `espflash --chip`. Defaults to `esp32s31`.
    pub chip: Option<String>,
    pub flash_size: Option<String>,
    pub flash_freq: Option<String>,
    pub partition_table: Option<String>,
}

impl BoardConfig {
    /// Turn this into an addressable board.
    ///
    /// # Errors
    /// If neither `serial` nor `port` is given, if both are, or if `port` is
    /// given without `id` — a lock keyed to a tty path would let two runs claim
    /// one board under two names, so the stable id is required rather than
    /// invented.
    pub fn to_board(&self) -> Result<Board, String> {
        let mut b = match (&self.serial, &self.port) {
            (Some(serial), None) => Board::korvo1(serial),
            (None, Some(port)) => {
                let id = self.id.as_ref().ok_or_else(|| {
                    "a board given by `port` also needs `id` (a stable key for the lock — never a tty index)"
                        .to_string()
                })?;
                Board::at_port(id, port, CONSOLE_BAUD)
            }
            (Some(_), Some(_)) => return Err("`serial` and `port` are alternatives — give one".into()),
            (None, None) => return Err("a board needs either `serial` or `port`".into()),
        };
        if let Some(id) = &self.id {
            b.id.clone_from(id);
        }
        if let Some(n) = self.baud {
            b.baud = n;
        }
        match self.reset.as_deref() {
            None => {}
            Some("serial-lines") => b.reset = Reset::SerialLines,
            Some("probe-rs") => {
                let chip = self.chip.clone().ok_or_else(|| {
                    "`reset = \"probe-rs\"` also needs `chip` (probe-rs addresses a target by \
                     name, e.g. chip = \"esp32s31\")"
                        .to_string()
                })?;
                b.reset = Reset::ProbeRs { chip, probe: self.probe.clone() };
            }
            Some("espflash") => b.reset = Reset::Espflash,
            Some(other) => {
                return Err(format!(
                    "unknown `reset` value `{other}`; use \"serial-lines\", \"probe-rs\" or \"espflash\""
                ));
            }
        }
        Ok(b)
    }

    /// The flash settings for this board, over the defaults for its chip.
    ///
    /// The base is chosen by `chip` rather than always starting from the
    /// Korvo-1's, so a rig with a second, different ESP32 on it does not
    /// silently inherit the S31's settings.
    #[must_use]
    pub fn to_flash_config(&self) -> FlashConfig {
        let mut c = self.chip.as_deref().map_or_else(FlashConfig::korvo1, FlashConfig::for_chip);
        if let Some(v) = &self.flash_size {
            c.flash_size = Some(v.clone());
        }
        if let Some(v) = &self.flash_freq {
            c.flash_freq = Some(v.clone());
        }
        if let Some(v) = &self.partition_table {
            c.partition_table = Some(PathBuf::from(v));
        }
        c
    }
}

/// A parsed config: a default rig, and boards grouped by rig.
#[derive(Debug, Clone, Default, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Config {
    /// The rig used when none is named on the command line.
    pub default_rig: Option<String>,
    /// `rigs.<rig>.<board>`.
    #[serde(default)]
    pub rigs: BTreeMap<String, BTreeMap<String, BoardConfig>>,
}

impl Config {
    /// Look a board up by rig and name.
    ///
    /// `rig` falls back to `default_rig`. A miss lists what *is* defined — a
    /// bare "not found" for a typo'd board name is the message that costs five
    /// minutes.
    ///
    /// # Errors
    /// If no rig can be determined, or the board is not defined.
    pub fn board(&self, rig: Option<&str>, name: &str) -> Result<&BoardConfig, String> {
        let rig = rig.or(self.default_rig.as_deref()).ok_or_else(|| {
            format!("no rig given and no `default_rig` in the config; known boards: {}", self.known())
        })?;
        self.rigs
            .get(rig)
            .ok_or_else(|| format!("no rig `{rig}` in the config; known boards: {}", self.known()))?
            .get(name)
            .ok_or_else(|| format!("no board `{rig}.{name}` in the config; known boards: {}", self.known()))
    }

    /// Every board defined, as `rig.board`, for error messages.
    #[must_use]
    pub fn known(&self) -> String {
        let all: Vec<String> =
            self.rigs.iter().flat_map(|(r, bs)| bs.keys().map(move |b| format!("{r}.{b}"))).collect();
        if all.is_empty() { "(none)".into() } else { all.join(", ") }
    }

    /// Find and load a config: `$KORVO1_HIL_CONFIG`, else `hil.toml` in `dir`
    /// or any ancestor of it, else `~/.config/korvo1-hil/hil.toml`.
    ///
    /// Walking up from `dir` is what lets one config at the top of a checkout
    /// serve every directory inside it — including `korvo1-hil/` itself, which
    /// is its own workspace.
    ///
    /// # Errors
    /// If a file is found but cannot be read or parsed. A config that is simply
    /// absent is `Ok(None)` — not every invocation needs one.
    pub fn discover(dir: &Path) -> Result<Option<(PathBuf, Self)>, String> {
        // Named explicitly and missing is an error, never a silent fallback to
        // some other file: the caller said which one they meant.
        if let Ok(explicit) = std::env::var(ENV_VAR) {
            let p = PathBuf::from(&explicit);
            let text = std::fs::read_to_string(&p).map_err(|e| format!("{ENV_VAR}={explicit}: {e}"))?;
            return Ok(Some((p.clone(), Self::parse(&text).map_err(|e| format!("{}: {e}", p.display()))?)));
        }
        let mut candidates: Vec<PathBuf> = dir.ancestors().map(|b| b.join(FILE_NAME)).collect();
        if let Some(home) = std::env::var_os("HOME") {
            candidates.push(PathBuf::from(home).join(".config/korvo1-hil").join(FILE_NAME));
        }
        for p in candidates {
            if p.is_file() {
                let text = std::fs::read_to_string(&p).map_err(|e| format!("{}: {e}", p.display()))?;
                return Ok(Some((p.clone(), Self::parse(&text).map_err(|e| format!("{}: {e}", p.display()))?)));
            }
        }
        Ok(None)
    }

    /// Parse a config.
    ///
    /// # Errors
    /// On malformed TOML, or on any key this crate does not recognise — see the
    /// module docs on why an unknown key is an error rather than noise.
    pub fn parse(text: &str) -> Result<Self, String> {
        toml::from_str(text).map_err(|e| e.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const SAMPLE: &str = r#"
# the rig this checkout talks to
default_rig = "bench"

[rigs.bench.korvo1]
serial = "0080687f0b72f011861dfd9e1045c30f"
banner = "rgb_scanout"

[rigs.bench.ft232]
port = "/dev/serial/by-id/usb-FTDI_FT232R_A50285BI-if00-port0"
id   = "bench-ft232-A50285BI"
baud = 921600

[rigs.lab2.korvo1]
serial = "ffffffffffffffffffffffffffffffff"
"#;

    #[test]
    fn a_board_is_found_by_rig_and_name() {
        let c = Config::parse(SAMPLE).expect("parses");
        let b = c.board(Some("bench"), "korvo1").expect("defined");
        assert_eq!(b.serial.as_deref(), Some("0080687f0b72f011861dfd9e1045c30f"));
        assert_eq!(b.banner.as_deref(), Some("rgb_scanout"));
    }

    #[test]
    fn the_default_rig_is_used_when_none_is_named() {
        let c = Config::parse(SAMPLE).expect("parses");
        assert_eq!(
            c.board(None, "korvo1").expect("defined").serial.as_deref(),
            Some("0080687f0b72f011861dfd9e1045c30f")
        );
    }

    /// More than one rig is the point — the same board name resolves
    /// differently per rig, so a second bench needs no code change.
    #[test]
    fn two_rigs_can_define_the_same_board_name() {
        let c = Config::parse(SAMPLE).expect("parses");
        let a = c.board(Some("bench"), "korvo1").expect("defined").serial.clone();
        let b = c.board(Some("lab2"), "korvo1").expect("defined").serial.clone();
        assert_ne!(a, b);
    }

    /// A typo must say what IS defined. A bare "not found" is the message that
    /// costs five minutes.
    #[test]
    fn an_unknown_board_lists_the_known_ones() {
        let c = Config::parse(SAMPLE).expect("parses");
        let e = c.board(Some("bench"), "korvo2").expect_err("not defined");
        assert!(e.contains("bench.korvo1"), "must list what exists: {e}");
        assert!(e.contains("bench.ft232"), "{e}");
        assert!(e.contains("lab2.korvo1"), "{e}");
    }

    #[test]
    fn an_unknown_rig_is_named_too() {
        let c = Config::parse(SAMPLE).expect("parses");
        assert!(c.board(Some("nope"), "korvo1").expect_err("no rig").contains("nope"));
    }

    #[test]
    fn a_serial_board_becomes_a_by_id_path() {
        let c = Config::parse(SAMPLE).expect("parses");
        let b = c.board(None, "korvo1").expect("defined").to_board().expect("addressable");
        assert!(b.port.contains("0080687f0b72f011861dfd9e1045c30f"), "{}", b.port);
        assert!(b.port.contains("CP2102N"), "{}", b.port);
        assert_eq!(b.id, "0080687f0b72f011861dfd9e1045c30f");
        assert!(!b.port.contains("ttyUSB"), "must not be a renumbering index: {}", b.port);
    }

    /// A board that says nothing about baud gets the BSP's console rate, so the
    /// common config entry is two lines rather than three.
    #[test]
    fn a_serial_board_defaults_to_the_console_baud() {
        let c = Config::parse(SAMPLE).expect("parses");
        assert_eq!(c.board(None, "korvo1").expect("defined").to_board().expect("ok").baud, CONSOLE_BAUD);
    }

    #[test]
    fn an_explicit_port_board_keeps_its_own_id_and_baud() {
        let c = Config::parse(SAMPLE).expect("parses");
        let b = c.board(None, "ft232").expect("defined").to_board().expect("addressable");
        assert_eq!(b.id, "bench-ft232-A50285BI");
        assert_eq!(b.baud, 921_600);
        assert!(b.port.contains("FT232R"), "{}", b.port);
    }

    #[test]
    fn per_board_flash_settings_override_the_defaults() {
        let c = Config::parse(SAMPLE).expect("parses");
        // A board that says nothing keeps the Korvo-1 default, including the
        // 80 MHz flash clock espflash would otherwise set to 40.
        let k = c.board(None, "korvo1").expect("defined").to_flash_config();
        assert_eq!(k.chip, "esp32s31");
        assert_eq!(k.flash_freq.as_deref(), Some("80mhz"));

        let overridden = Config::parse("[rigs.r.b]\nserial = \"s\"\nflash_freq = \"40mhz\"\nflash_size = \"16mb\"\n")
            .expect("parses");
        let f = overridden.board(Some("r"), "b").expect("defined").to_flash_config();
        assert_eq!(f.flash_freq.as_deref(), Some("40mhz"));
        assert_eq!(f.flash_size.as_deref(), Some("16mb"));
    }

    /// A `chip` picks the whole base, not just the `--chip` argument: a
    /// different ESP32 on the same rig must not inherit the S31's settings.
    #[test]
    fn naming_a_chip_selects_that_chips_defaults() {
        let c = Config::parse("[rigs.r.b]\nport = \"/dev/x\"\nid = \"i\"\nchip = \"esp32s3\"\n").expect("parses");
        assert_eq!(c.board(Some("r"), "b").expect("defined").to_flash_config().chip, "esp32s3");
    }

    /// A port with no id would have to be locked by its tty path, and a lock
    /// keyed to a tty index lets two runs claim one board under two names.
    #[test]
    fn a_port_without_an_id_is_refused_rather_than_invented() {
        let c = Config::parse("[rigs.r.b]\nport = \"/dev/ttyUSB5\"\n").expect("parses");
        let e = c.board(Some("r"), "b").expect("defined").to_board().expect_err("must refuse");
        assert!(e.contains("id"), "{e}");
    }

    /// The Korvo-1's console bridge is a separate chip from the SoC, so the
    /// held-line reset is available and is the default for every shape of
    /// entry.
    #[test]
    fn every_board_shape_defaults_to_the_held_line_reset() {
        let c = Config::parse(SAMPLE).expect("parses");
        assert_eq!(c.board(None, "korvo1").expect("defined").to_board().expect("ok").reset, Reset::SerialLines);
        assert_eq!(c.board(None, "ft232").expect("defined").to_board().expect("ok").reset, Reset::SerialLines);
    }

    #[test]
    fn the_reset_route_can_be_overridden() {
        let c = Config::parse("[rigs.r.b]\nserial = \"s\"\nreset = \"espflash\"\n").expect("parses");
        assert_eq!(c.board(Some("r"), "b").expect("defined").to_board().expect("ok").reset, Reset::Espflash);
    }

    /// The JTAG route is opt-in and carries its probe selector, so a rig with
    /// two ESP probes cannot reset the wrong board.
    #[test]
    fn the_probe_route_carries_its_chip_and_probe() {
        let c = Config::parse(
            "[rigs.r.b]\nserial = \"s\"\nreset = \"probe-rs\"\nchip = \"esp32s31\"\n\
             probe = \"303a:1001:24:58:7C:E9:32:48\"\n",
        )
        .expect("parses");
        assert_eq!(
            c.board(Some("r"), "b").expect("defined").to_board().expect("ok").reset,
            Reset::ProbeRs { chip: "esp32s31".into(), probe: Some("303a:1001:24:58:7C:E9:32:48".into()) }
        );
    }

    /// probe-rs addresses a target by name, so asking for it without saying
    /// which chip is refused rather than guessed at.
    #[test]
    fn probe_rs_without_a_chip_is_refused() {
        let c = Config::parse("[rigs.r.b]\nserial = \"s\"\nreset = \"probe-rs\"\n").expect("parses");
        let e = c.board(Some("r"), "b").expect("defined").to_board().expect_err("must refuse");
        assert!(e.contains("chip"), "{e}");
    }

    #[test]
    fn an_unknown_reset_route_is_refused_with_the_alternatives() {
        let c = Config::parse("[rigs.r.b]\nserial = \"s\"\nreset = \"openocd\"\n").expect("parses");
        let e = c.board(Some("r"), "b").expect("defined").to_board().expect_err("must refuse");
        assert!(e.contains("openocd"), "must name what was given: {e}");
        assert!(
            e.contains("serial-lines") && e.contains("probe-rs") && e.contains("espflash"),
            "must list every route: {e}"
        );
    }

    #[test]
    fn a_board_with_neither_serial_nor_port_is_refused() {
        let c = Config::parse("[rigs.r.b]\nbaud = 115200\n").expect("parses");
        assert!(c.board(Some("r"), "b").expect("defined").to_board().is_err());
    }

    #[test]
    fn a_board_with_both_serial_and_port_is_refused_rather_than_one_winning() {
        let c = Config::parse("[rigs.r.b]\nserial = \"s\"\nport = \"/dev/x\"\nid = \"i\"\n").expect("parses");
        assert!(c.board(Some("r"), "b").expect("defined").to_board().is_err());
    }

    /// THE property that makes a config safe to edit: a key nobody recognises
    /// is an error, not something to skip. A parser that ignored a typo would
    /// run with settings the author believed were in effect.
    #[test]
    fn an_unknown_board_key_is_refused_not_ignored() {
        let e = Config::parse("[rigs.r.b]\nserial = \"x\"\nflash_frequency = \"80mhz\"\n").expect_err("must refuse");
        assert!(e.contains("flash_frequency"), "must name the offending key: {e}");
    }

    /// The likeliest typo of all here, and the one that would otherwise address
    /// no board at all: this crate takes `serial`, not the `mac` its sibling
    /// harness uses.
    #[test]
    fn the_sibling_harnesses_mac_key_is_refused_rather_than_ignored() {
        let e = Config::parse("[rigs.r.b]\nmac = \"1C:DB:D4:BA:83:38\"\n").expect_err("must refuse");
        assert!(e.contains("mac"), "must name the offending key: {e}");
    }

    #[test]
    fn an_unknown_top_level_key_is_refused_too() {
        let e = Config::parse("defalt_rig = \"bench\"\n").expect_err("must refuse");
        assert!(e.contains("defalt_rig"), "must name the offending key: {e}");
    }

    #[test]
    fn a_wrongly_typed_value_is_refused() {
        assert!(Config::parse("[rigs.r.b]\nbaud = \"fast\"\n").is_err());
        assert!(Config::parse("default_rig = 7\n").is_err());
    }

    #[test]
    fn an_empty_config_is_valid_and_says_so() {
        let c = Config::parse("").expect("parses");
        assert_eq!(c.known(), "(none)");
        assert!(c.board(None, "korvo1").expect_err("no rig").contains("default_rig"));
    }

    /// Real TOML, not a subset — the reason this took a dependency. An author
    /// reasonably expects these to work, and a hand-rolled parser would have
    /// rejected every one of them.
    #[test]
    fn ordinary_toml_spellings_are_accepted() {
        let c = Config::parse(
            "default_rig = 'bench'\n\
             [rigs.bench.korvo1]\n\
             serial = '0080687f0b72f011861dfd9e1045c30f'\n\
             banner = \"\"\"multi\nline\"\"\"\n\
             id = \"esc\\\"aped\"\n",
        )
        .expect("real TOML must parse");
        let b = c.board(None, "korvo1").expect("defined");
        assert_eq!(b.serial.as_deref(), Some("0080687f0b72f011861dfd9e1045c30f"));
        assert_eq!(b.banner.as_deref(), Some("multi\nline"));
        assert_eq!(b.id.as_deref(), Some("esc\"aped"));
    }

    /// The inline-table spelling of the same thing, which authors do reach for.
    #[test]
    fn an_inline_table_board_is_accepted() {
        let c = Config::parse("[rigs.bench]\nkorvo1 = { serial = \"abc\" }\n").expect("parses");
        assert_eq!(c.board(Some("bench"), "korvo1").expect("defined").serial.as_deref(), Some("abc"));
    }
}
