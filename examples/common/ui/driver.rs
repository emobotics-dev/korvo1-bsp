// SPDX-License-Identifier: MIT OR Apache-2.0
//! oxivgl flush glue over the BSP's RGB panel.

use korvo1_bsp::board::display::RgbPanel;
use oxivgl::flush_pipeline::{DisplayOutput, UiError};

/// Owns the BSP panel. The single [`DisplayOutput`] method is what LVGL's
/// flush task calls with each dirty rectangle.
pub struct DisplayDriver {
    display: RgbPanel,
}

// SAFETY: sole owner on the flush thread.
unsafe impl Send for DisplayDriver {}

impl DisplayDriver {
    pub fn new(display: RgbPanel) -> Self {
        Self { display }
    }
}

impl DisplayOutput for DisplayDriver {
    async fn show_raw_data(&mut self, x: u16, y: u16, w: u16, h: u16, data: &[u8]) -> Result<(), UiError> {
        self.display.show_raw_data(x, y, w, h, data).await.map_err(|_| UiError::Display)
    }
}
