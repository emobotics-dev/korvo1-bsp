// SPDX-License-Identifier: MIT OR Apache-2.0
//! Per-board bring-up on top of the BSP's `Board::split`.

pub use korvo1_bsp::{
    board::{Board, init},
    io::{InputCaps, input_caps},
};

pub const NAME: &str = "Korvo-1";
