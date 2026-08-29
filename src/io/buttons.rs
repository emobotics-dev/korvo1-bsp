// SPDX-License-Identifier: MIT OR Apache-2.0
//! Unified front-panel button events.
//!
//! Mirrors `m5stack_core::io::buttons` so an application's input router maps
//! both boards identically: the event carries only *where* and *what kind*,
//! never app meaning.

use esp_hal::{
    Blocking,
    analog::adc::{Adc, AdcConfig, AdcPin, Attenuation},
    peripherals::{ADC1, GPIO42},
};

/// Which front-panel button fired. The Korvo-1 carries four below the display,
/// wired as one ADC resistor ladder (see [`Buttons`]).
///
/// Named after the board, not after any app meaning: a consumer's input router
/// decides what a press *does*. Do not add app-vocabulary variants here.
///
/// Declared in the order they sit on the board, left to right. The silkscreen
/// reads SET, MODE, VOL-, VOL+ — the V1.1 schematic's names, not the user
/// guide's, which calls the 1.34 V switch PLAY.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButtonId {
    /// `SET` — 13 kOhm shunt, ~1.87 V.
    Set,
    /// `MODE` (`PLAY` in the user guide) — 6.8 kOhm shunt, ~1.34 V.
    Mode,
    /// `VOL-` — 3.3 kOhm shunt, ~0.82 V.
    VolDown,
    /// `VOL+` — 1.3 kOhm shunt, ~0.38 V.
    VolUp,
}

/// Press kind. `Short` carries the number of consecutive taps.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ButtonAction {
    /// Short press(es); the count is the number of consecutive taps.
    Short(usize),
    Long,
}

/// A generic, positional input event: it carries only *where* (`id`) and *what
/// kind* (`action`), never app semantics (no Inc/Dec/Ok, no nav). A consumer's
/// input router maps it to meaning; the BSP never does. Do not add
/// app-vocabulary variants here.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonEvent {
    pub id: ButtonId,
    pub action: ButtonAction,
}

/// Press-decoding timing, in milliseconds.
///
/// The knob that matters for latency is `multi_tap_ms`: counting consecutive
/// taps delays *every* single press by that window. Set it to `0` (see
/// [`immediate_single_press`](Self::immediate_single_press)) for
/// latency-sensitive input like an encoder — a downstream accumulator can still
/// sum immediate `Short(1)` events into multi-step.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ButtonTiming {
    /// Hold time before a press becomes [`ButtonAction::Long`].
    pub long_press_ms: u64,
    /// Max gap between consecutive taps still counted as one multi-tap
    /// sequence. `0` disables counting: each press emits
    /// [`Short(1)`](ButtonAction::Short) as soon as it is debounced.
    pub multi_tap_ms: u64,
}

impl ButtonTiming {
    /// Count multi-taps: a single press is delayed by the `multi_tap_ms` window
    /// so consecutive taps can be counted. 500 ms long-press, 300 ms window.
    #[must_use]
    pub const fn multi_tap() -> Self {
        Self { long_press_ms: 500, multi_tap_ms: 300 }
    }

    /// Report every press immediately — multi-tap counting disabled. For
    /// latency-sensitive input (e.g. an encoder). Keeps the
    /// [`multi_tap`](Self::multi_tap) long-press threshold.
    #[must_use]
    pub const fn immediate_single_press() -> Self {
        Self { long_press_ms: Self::multi_tap().long_press_ms, multi_tap_ms: 0 }
    }
}

impl Default for ButtonTiming {
    fn default() -> Self {
        Self::multi_tap()
    }
}

/// Raw-code ↔ millivolt mapping for the ladder.
///
/// The ESP32-S31 SAR is differential and has a single, fixed attenuation
/// (esp-hal: "the attenuation given per pin has no effect"), so a conversion
/// cannot be derived from an attenuation setting the way it can on earlier
/// chips. Neither the datasheet nor ESP-IDF states the full-scale voltage, so
/// it is a calibration input here rather than a constant pretending to be a
/// fact — measure it with the `buttons` example and pass the result.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Calibration {
    /// Raw code an input tied to ground produces.
    pub zero: u16,
    /// Raw code produced at [`full_mv`](Self::full_mv).
    pub full: u16,
    /// The voltage [`full`](Self::full) corresponds to, in millivolts.
    pub full_mv: u16,
}

impl Calibration {
    /// esp-hal's documented endpoints for the S31 SAR, with the full-scale
    /// voltage taken from the Korvo-1 schematic's "ADC:0~2V" note.
    ///
    /// The endpoints are exact; `full_mv` is the note's figure and is the one
    /// number worth re-measuring per board.
    pub const DEFAULT: Self = Self { zero: 2198, full: 4393, full_mv: 2000 };

    /// Convert a raw conversion to millivolts, saturating at both ends.
    #[must_use]
    pub const fn to_mv(self, raw: u16) -> u16 {
        if raw <= self.zero {
            return 0;
        }
        let span = self.full.saturating_sub(self.zero);
        if span == 0 {
            return 0;
        }
        let above = (raw - self.zero) as u32;
        // Cap the numerator first, so the quotient cannot exceed `full_mv`
        // and the conversion below is exact. An over-range sample must read as
        // a high voltage (released), never wrap to a low one (a phantom press).
        let above = if above > span as u32 { span as u32 } else { above };
        // Bounded by `full_mv`, itself a `u16`, so this cannot truncate;
        // `try_from` is not const-stable yet.
        #[allow(clippy::cast_possible_truncation)]
        let mv = (above * self.full_mv as u32 / span as u32) as u16;
        mv
    }
}

impl Default for Calibration {
    fn default() -> Self {
        Self::DEFAULT
    }
}

/// The four switches and the voltage each produces, from the V1.1 schematic:
/// a 10 kOhm pull-up to 3V3 that each switch shunts to ground through its own
/// resistor, so `V = 3300 * R / (R + 10000)`.
const LEVELS: [(ButtonId, u16); 4] = [
    (ButtonId::VolUp, 380),   // 1.3 kOhm
    (ButtonId::VolDown, 820), // 3.3 kOhm
    (ButtonId::Mode, 1340),   // 6.8 kOhm
    (ButtonId::Set, 1870),    // 13 kOhm
];

/// Above this, no switch is closed and the node sits at the 3V3 rail.
///
/// Deliberately just above `SET`, not half-way to 3300 mV: if the converter's
/// full scale really is the schematic's 2 V, the idle rail *saturates* and an
/// idle sample reads ~2000 mV, so a half-way threshold would never be crossed
/// and idle would decode as a stuck `SET`.
const RELEASED_MV: u16 = 1950;

/// How far a sample may sit from a switch's nominal voltage and still count as
/// that switch. Under half the smallest gap between neighbouring levels
/// (440 mV, VOL+ to VOL-), so the windows cannot overlap.
const TOLERANCE_MV: u16 = 200;

/// Decodes one ladder sample into the switch that produced it.
#[derive(Debug, Clone, Copy, Default)]
pub struct Ladder {
    cal: Calibration,
}

impl Ladder {
    #[must_use]
    pub const fn new(cal: Calibration) -> Self {
        Self { cal }
    }

    /// Which switch a raw conversion represents, or `None` for released.
    ///
    /// Nearest matching level rather than a chain of ranges: a systematic scale
    /// error shifts every level together, which nearest-match tolerates and
    /// fixed windows do not. A sample near no level at all is rejected, so a
    /// half-pressed switch reads as released instead of as its neighbour.
    #[must_use]
    pub fn classify(&self, raw: u16) -> Option<ButtonId> {
        let mv = self.cal.to_mv(raw);
        if mv >= RELEASED_MV {
            return None;
        }
        let mut best: Option<(ButtonId, u16)> = None;
        for (id, nominal) in LEVELS {
            let dist = mv.abs_diff(nominal);
            if dist <= TOLERANCE_MV && best.is_none_or(|(_, b)| dist < b) {
                best = Some((id, dist));
            }
        }
        best.map(|(id, _)| id)
    }
}

/// Debounce / multi-tap / long-press decoder over a stream of level samples.
///
/// Shared by every front-panel flavour: it consumes "which button is down right
/// now" and emits [`ButtonEvent`]s, so the ADC ladder and a discrete-GPIO panel
/// decode presses identically. Time is passed in rather than read, so the
/// decoder itself is pure and unit-testable.
pub(crate) struct Decoder {
    timing: ButtonTiming,
    /// Button currently held, and when the press started.
    held: Option<(ButtonId, u64)>,
    /// Whether the current hold already emitted its [`ButtonAction::Long`].
    long_sent: bool,
    /// Tap run being counted: the button, the count, and when it last ended.
    taps: Option<(ButtonId, usize, u64)>,
}

impl Decoder {
    pub(crate) const fn new(timing: ButtonTiming) -> Self {
        Self { timing, held: None, long_sent: false, taps: None }
    }

    /// Feed one debounced sample taken at `now_ms`. Returns an event when the
    /// sample completes one.
    pub(crate) fn sample(&mut self, down: Option<ButtonId>, now_ms: u64) -> Option<ButtonEvent> {
        // A run of taps that nothing extended is now final.
        if let Some((id, count, ended)) = self.taps
            && down.is_none()
            && self.timing.multi_tap_ms > 0
            && now_ms.saturating_sub(ended) >= self.timing.multi_tap_ms
        {
            self.taps = None;
            return Some(ButtonEvent { id, action: ButtonAction::Short(count) });
        }

        match (self.held, down) {
            // Idle.
            (None, None) => None,
            // Press starts. A different button ends any run in progress.
            (None, Some(id)) => {
                if self.taps.is_some_and(|(prev, ..)| prev != id) {
                    self.taps = None;
                }
                self.held = Some((id, now_ms));
                self.long_sent = false;
                None
            }
            // Held. Emit the long press once, as soon as it is earned.
            (Some((id, since)), Some(now_id)) if now_id == id => {
                if !self.long_sent && now_ms.saturating_sub(since) >= self.timing.long_press_ms {
                    self.long_sent = true;
                    self.taps = None;
                    return Some(ButtonEvent { id, action: ButtonAction::Long });
                }
                None
            }
            // Released, or slid onto another button: close the current press.
            (Some((id, _)), next) => {
                self.held = next.map(|n| (n, now_ms));
                let was_long = self.long_sent;
                self.long_sent = false;
                if was_long {
                    // The long press was already reported; the release adds nothing.
                    return None;
                }
                if self.timing.multi_tap_ms == 0 {
                    return Some(ButtonEvent { id, action: ButtonAction::Short(1) });
                }
                // Extend the run and wait: a further tap may still arrive.
                let count = match self.taps {
                    Some((prev, count, _)) if prev == id => count + 1,
                    _ => 1,
                };
                self.taps = Some((id, count, now_ms));
                None
            }
        }
    }

    /// When the decoder next needs to be sampled even if nothing changes, as a
    /// delay from `now_ms`: a pending long press or an open tap run both expire
    /// on a deadline. `None` when the decoder is idle and only an input
    /// matters.
    pub(crate) fn next_deadline_ms(&self, now_ms: u64) -> Option<u64> {
        let long = match self.held {
            Some((_, since)) if !self.long_sent => Some((since + self.timing.long_press_ms).saturating_sub(now_ms)),
            _ => None,
        };
        let tap = match self.taps {
            Some((.., ended)) if self.timing.multi_tap_ms > 0 => {
                Some((ended + self.timing.multi_tap_ms).saturating_sub(now_ms))
            }
            _ => None,
        };
        match (long, tap) {
            (Some(a), Some(b)) => Some(a.min(b)),
            (a, b) => a.or(b),
        }
    }
}

/// How often the ladder is sampled while a press is being tracked, in ms.
///
/// A resistor ladder produces no edge, so unlike a discrete-GPIO panel it has
/// to be sampled rather than awaited. Two agreeing samples are required for a
/// level change ([`DEBOUNCE_SAMPLES`]), which puts the effective debounce at
/// `POLL_MS * DEBOUNCE_SAMPLES` — 20 ms, comfortably past tact-switch bounce.
const POLL_MS: u64 = 10;

/// Consecutive agreeing samples before a level change is believed.
const DEBOUNCE_SAMPLES: u8 = 2;

/// Rejects the contact bounce of a mechanical switch.
///
/// A bouncing switch walks the ladder node through intermediate voltages, which
/// [`Ladder::classify`] may read as a *neighbouring* button rather than as
/// noise. Requiring agreement before believing a change keeps a bounce from
/// being reported as a real press of the wrong button.
struct Debounce {
    /// The level currently believed, and the one reported.
    stable: Option<ButtonId>,
    /// The most recent raw sample, and how many in a row have agreed with it.
    last: Option<ButtonId>,
    agree: u8,
}

impl Debounce {
    const fn new() -> Self {
        Self { stable: None, last: None, agree: 0 }
    }

    /// The level currently believed.
    const fn level(&self) -> Option<ButtonId> {
        self.stable
    }

    /// Feed one raw classification; returns the debounced level.
    fn update(&mut self, sample: Option<ButtonId>) -> Option<ButtonId> {
        if sample == self.last {
            self.agree = self.agree.saturating_add(1);
        } else {
            self.last = sample;
            self.agree = 1;
        }
        if sample != self.stable && self.agree >= DEBOUNCE_SAMPLES {
            self.stable = sample;
        }
        self.stable
    }
}

/// The ADC pin and unit behind the front-panel ladder (GPIO42, ADC1 channel 0).
/// Wired by [`crate::board::Board::split`].
pub struct ButtonResources {
    pub adc: ADC1<'static>,
    pub pin: GPIO42<'static>,
}

impl ButtonResources {
    /// Take the ladder with the default timing ([`ButtonTiming::multi_tap`]).
    #[must_use]
    pub fn into_buttons(self) -> Buttons {
        self.into_buttons_with_timing(ButtonTiming::default())
    }

    /// Take the ladder with explicit press-decoding timing. Pass
    /// [`ButtonTiming::immediate_single_press`] to trade multi-tap counting for
    /// latency, which is what an encoder mapping wants.
    #[must_use]
    pub fn into_buttons_with_timing(self, timing: ButtonTiming) -> Buttons {
        let mut config = AdcConfig::new();
        // The S31 SAR has a single fixed attenuation, so this argument has no
        // effect; the signature requires one.
        let pin = config.enable_pin(self.pin, Attenuation::_11dB);
        Buttons {
            adc: Adc::new(self.adc, config),
            pin,
            ladder: Ladder::new(Calibration::DEFAULT),
            decoder: Decoder::new(timing),
            debounce: Debounce::new(),
            level_raw: 0,
        }
    }
}

/// The four front-panel buttons, decoded from the ADC ladder.
pub struct Buttons {
    adc: Adc<'static, ADC1<'static>, Blocking>,
    pin: AdcPin<GPIO42<'static>, ADC1<'static>>,
    ladder: Ladder,
    decoder: Decoder,
    debounce: Debounce,
    level_raw: u16,
}

impl Buttons {
    /// Wait for the next decoded button event.
    pub async fn next_event(&mut self) -> ButtonEvent {
        loop {
            let raw = self.adc.read_blocking(&mut self.pin);
            let before = self.debounce.level();
            let level = self.debounce.update(self.ladder.classify(raw));
            // Remember the conversion that carried the ladder onto a button, so
            // the value behind a press can be reported with it. Sampled at the
            // moment the level was believed, not at release, when the node has
            // already returned to the idle rail.
            if level.is_some() && level != before {
                self.level_raw = raw;
            }
            let now = embassy_time::Instant::now().as_millis();
            if let Some(event) = self.decoder.sample(level, now) {
                return event;
            }
            // Sleep until the next sample, or until a pending long press or
            // tap-run expires — whichever is sooner.
            let wait = self.decoder.next_deadline_ms(now).map_or(POLL_MS, |d| d.min(POLL_MS));
            embassy_time::Timer::after(embassy_time::Duration::from_millis(wait.max(1))).await;
        }
    }

    /// One raw conversion, for calibrating [`Calibration::full_mv`] against the
    /// board: hold each button and record the value.
    pub fn read_raw(&mut self) -> u16 {
        self.adc.read_blocking(&mut self.pin)
    }

    /// The raw conversion behind the most recent press, or `0` before the first.
    ///
    /// Reported alongside an event, this is what turns a bring-up run into the
    /// ladder measurement: the nominal voltages are known exactly from the
    /// resistors, so one raw code per button pins the scale that
    /// [`Calibration`] cannot derive.
    #[must_use]
    pub fn level_raw(&self) -> u16 {
        self.level_raw
    }

    /// Replace the ladder calibration determined by [`read_raw`].
    pub fn set_calibration(&mut self, cal: Calibration) {
        self.ladder = Ladder::new(cal);
    }
}
