// SPDX-License-Identifier: MIT OR Apache-2.0
//! Live LVGL plumbing.

pub mod driver;

pub use driver::DisplayDriver;
pub use korvo1_bsp::board::{SCREEN_H, SCREEN_W};
use oxivgl::display::COLOR_BUF_LINES;

/// LVGL render-buffer size in bytes: full width × `COLOR_BUF_LINES` × RGB565.
pub const LVGL_BUF_BYTES: usize = SCREEN_W as usize * COLOR_BUF_LINES * 2;
