// SPDX-License-Identifier: MIT OR Apache-2.0
//! Live LVGL plumbing.

pub mod driver;

pub use driver::ScanDriver;
pub use korvo1_bsp::board::{SCREEN_H, SCREEN_W};
