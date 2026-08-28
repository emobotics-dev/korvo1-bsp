// SPDX-License-Identifier: MIT OR Apache-2.0

use crate::board::{SCREEN_H, SCREEN_W};

/// What input model a board exposes, so a consumer can install the matching
/// LVGL indev (keypad vs pointer) instead of assuming a particular widget.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InputCaps {
    /// Discrete buttons (ADC resistor ladder: PLAY/SET/VOL±).
    Keypad { buttons: u8 },
    /// A touch panel of the given pixel size (GT1151 on SUB3).
    Pointer { width: u16, height: u16 },
}

/// The running board's input capability. Korvo-1 + SUB3 is a pointer.
pub const fn input_caps() -> InputCaps {
    InputCaps::Pointer { width: SCREEN_W, height: SCREEN_H }
}

pub mod console;
pub mod shared_i2c;
