// SPDX-License-Identifier: MIT OR Apache-2.0

use crate::board::{SCREEN_H, SCREEN_W};

/// What input model a board exposes, so a consumer can install the matching
/// LVGL indev (keypad vs pointer) instead of assuming a particular widget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputCaps {
    /// Buttons only. Drive an LVGL keypad or encoder indev from the
    /// [`buttons::ButtonEvent`] stream.
    Keypad { buttons: u8 },
    /// A touch panel of the given pixel size (GT1151 on SUB3). Drive an LVGL
    /// pointer indev from [`crate::driver::gt1151::read_touch`].
    Pointer { width: u16, height: u16 },
}

/// The running board's input capability.
///
/// Korvo-1 + SUB3 reports its touch panel: it *also* carries the four-button
/// ladder in [`buttons`], but a capability descriptor names one input model and
/// the panel is the one a view cannot be built without. Read the buttons
/// directly rather than inferring them from here.
#[must_use]
pub const fn input_caps() -> InputCaps {
    InputCaps::Pointer { width: SCREEN_W, height: SCREEN_H }
}

pub mod buttons;
pub mod console;
/// The console's tap, a twin of `m5stack-core`'s.
#[cfg(feature = "console-serial")]
pub mod console_tap;
pub mod shared_i2c;
