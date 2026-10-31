// SPDX-License-Identifier: MIT OR Apache-2.0
//! Unified front-panel button events.
//!
//! Mirrors `m5stack_core::io::buttons` so an application's input router maps
//! both boards identically: the event carries only *where* and *what kind*,
//! never app meaning.

use esp_hal::{
    Async,
    analog::adc::{self, Adc, AdcConfig, AdcPin, Attenuation},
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

/// The ladder levels, in raw conversion counts, measured on the board.
///
/// Deliberately *not* derived from the divider voltages. The schematic gives
/// those exactly (idle 3.3 V, SET 1.87, MODE 1.34, VOL- 0.82, VOL+ 0.38), but
/// the converter does not report them the way a single-ended reading would:
/// pressing a switch pulls the node *down* and drives the count *up*, roughly
/// 700 counts a volt, with ground reading ~2198 rather than 0. So the codes
/// here are what the hardware actually produces, and the volt column is only a
/// cross-reference.
///
/// Ordered by increasing count, which is decreasing voltage.
const LEVELS: [(ButtonId, u16); 4] = [
    (ButtonId::Set, 3296),     // 1.87 V
    (ButtonId::Mode, 3680),    // 1.34 V
    (ButtonId::VolDown, 4209), // 0.82 V
    (ButtonId::VolUp, 4393),   // 0.38 V, at the converter's ceiling
];

/// Idle, with no switch closed: the node sits at the 3V3 rail.
const IDLE_RAW: u16 = 2345;

/// Below this, no switch is closed. Half way between idle and the nearest
/// level, so neither noise on the rail nor a slow release can cross it.
const RELEASED_BELOW: u16 = u16::midpoint(IDLE_RAW, LEVELS[0].1);

/// A conversion below this did not happen: the SAR reports ground as ~2198, so
/// anything under it is not a measurement of the pad at all. Every other
/// conversion comes back this way, and feeding those to the decoder would look
/// exactly like a button being released and pressed again at the sample rate.
const CONVERSION_FLOOR: u16 = 2198;

/// How far a sample may sit from a level and still count as that switch.
/// Under half the smallest gap between neighbours (184 counts, VOL- to VOL+),
/// so the windows cannot overlap.
const TOLERANCE: u16 = 90;

/// Decodes one ladder sample into the switch that produced it.
#[derive(Debug, Clone, Copy, Default)]
pub struct Ladder;

impl Ladder {
    #[must_use]
    pub const fn new() -> Self {
        Self
    }

    /// Which switch a raw conversion represents.
    ///
    /// `None` means released; `Err` means the conversion was invalid and the
    /// caller should keep whatever it had rather than treat it as a release.
    ///
    /// Nearest matching level rather than a chain of ranges: a systematic scale
    /// error shifts every level together, which nearest-match tolerates and
    /// fixed windows do not.
    ///
    /// # Errors
    ///
    /// [`InvalidSample`] when `raw` is below [`CONVERSION_FLOOR`], i.e. no
    /// conversion of the pad took place.
    pub fn classify(&self, raw: u16) -> Result<Option<ButtonId>, InvalidSample> {
        if raw < CONVERSION_FLOOR {
            return Err(InvalidSample);
        }
        if raw < RELEASED_BELOW {
            return Ok(None);
        }
        let mut best: Option<(ButtonId, u16)> = None;
        for (id, level) in LEVELS {
            let dist = raw.abs_diff(level);
            if dist <= TOLERANCE && best.is_none_or(|(_, b)| dist < b) {
                best = Some((id, dist));
            }
        }
        Ok(best.map(|(id, _)| id))
    }
}

/// A conversion that did not produce a reading; see [`CONVERSION_FLOOR`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct InvalidSample;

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
                    // The long press was already reported; the release adds
                    // nothing.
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
    ///
    /// # Errors
    /// The ADC driver refused the unit.
    pub fn into_buttons(self) -> Result<Buttons, adc::Error> {
        self.into_buttons_with_timing(ButtonTiming::default())
    }

    /// Take the ladder with explicit press-decoding timing. Pass
    /// [`ButtonTiming::immediate_single_press`] to trade multi-tap counting for
    /// latency, which is what an encoder mapping wants.
    ///
    /// # Errors
    /// The ADC driver refused the unit.
    pub fn into_buttons_with_timing(self, timing: ButtonTiming) -> Result<Buttons, adc::Error> {
        let mut config = AdcConfig::new();
        // The S31 SAR has a single fixed attenuation, so this argument has no
        // effect; the signature requires one.
        let pin = config.enable_pin(self.pin, Attenuation::_11dB);
        Ok(Buttons {
            // Async, so a conversion is awaited on its completion interrupt.
            // The blocking read spins on the done flag, and this driver is
            // polled from a task - a spin there stalls every other task on the
            // executor for the duration of the conversion.
            adc: Adc::new(self.adc, config)?.into_async(),
            pin,
            ladder: Ladder::new(),
            decoder: Decoder::new(timing),
            debounce: Debounce::new(),
            level_raw: 0,
            sample_raw: 0,
        })
    }
}

/// The four front-panel buttons, decoded from the ADC ladder.
pub struct Buttons {
    adc: Adc<'static, ADC1<'static>, Async>,
    pin: AdcPin<GPIO42<'static>, ADC1<'static>>,
    ladder: Ladder,
    decoder: Decoder,
    debounce: Debounce,
    level_raw: u16,
    sample_raw: u16,
}

impl Buttons {
    /// Take one sample and advance the decoder, without waiting.
    ///
    /// Returns the event this sample completed, if any, and how long the caller
    /// should wait before sampling again. Exposed separately from
    /// [`next_event`](Self::next_event) so a caller can observe the raw ladder
    /// between events - during bring-up that is the only way to see what the
    /// converter is actually doing.
    pub async fn poll(&mut self) -> (Option<ButtonEvent>, u64) {
        // Two conversions, and the second is the one that counts. The
        // converter returns the *previous* conversion's data, so a single read
        // reports the pad as it was one sample ago: while a button is held the
        // value alternates between the level and the idle rail, which decodes
        // as a burst of taps rather than one press.
        let _ = self.adc.read_oneshot(&mut self.pin).await;
        // A failed or invalid conversion is not a release: keep the level and
        // try again on the next sample, or a held button would decode as a
        // burst of taps.
        let Ok(raw) = self.adc.read_oneshot(&mut self.pin).await else {
            return (None, 1);
        };
        let Ok(sample) = self.ladder.classify(raw) else {
            return (None, 1);
        };
        self.sample_raw = raw;
        let before = self.debounce.level();
        let level = self.debounce.update(sample);
        if level.is_some() && level != before {
            self.level_raw = raw;
        }
        let now = embassy_time::Instant::now().as_millis();
        let event = self.decoder.sample(level, now);
        let wait = self.decoder.next_deadline_ms(now).map_or(POLL_MS, |d| d.min(POLL_MS));
        (event, wait.max(1))
    }

    /// The most recent raw conversion, whatever it decoded to.
    #[must_use]
    pub fn sample_raw(&self) -> u16 {
        self.sample_raw
    }

    /// The debounced level currently held, if any.
    #[must_use]
    pub fn level(&self) -> Option<ButtonId> {
        self.debounce.level()
    }

    /// Wait for the next decoded button event.
    pub async fn next_event(&mut self) -> ButtonEvent {
        loop {
            let (event, wait) = self.poll().await;
            if let Some(event) = event {
                return event;
            }
            embassy_time::Timer::after(embassy_time::Duration::from_millis(wait)).await;
        }
    }

    /// One raw conversion, for re-measuring the ladder against a board.
    ///
    /// Takes two, for the same reason [`poll`](Self::poll) does: a single read
    /// returns the previous conversion's data, so on its own it reports the pad
    /// as it was one sample ago.
    ///
    /// Still returns 0 for a short while after construction - the converter
    /// needs longer to settle than a couple of milliseconds, and how much
    /// longer is not established. Sample until it reads above the conversion
    /// floor rather than trusting the first answer.
    ///
    /// # Errors
    /// The converter's, for a conversion that failed.
    pub async fn read_raw(&mut self) -> Result<u16, adc::Error> {
        let _ = self.adc.read_oneshot(&mut self.pin).await;
        self.adc.read_oneshot(&mut self.pin).await
    }

    /// The raw conversion behind the most recent press, or `0` before the
    /// first.
    ///
    /// Reported alongside an event, this is what turns a bring-up run into the
    /// ladder measurement: one raw code per button is what [`LEVELS`] is made
    /// of, and the only way to check it against a given board.
    #[must_use]
    pub fn level_raw(&self) -> u16 {
        self.level_raw
    }
}
