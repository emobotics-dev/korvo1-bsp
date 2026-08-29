// SPDX-License-Identifier: MIT OR Apache-2.0
//! GT1151 capacitive touch controller (I2C `0x14`) on the SUB3 panel.
//!
//! Reads only touch point 0 (single finger), which is what an LVGL pointer
//! consumes. Register-compatible with the GT911 apart from the product ID and
//! the config block, neither of which is needed to read coordinates.
//!
//! **Polled, and never reset.** On the SUB3 v1.1 the panel's `LCD_TP_INT` ends
//! at a test point and `LCD_TP_RST` at a pull-up; neither reaches the ESP32 and
//! neither is on the 2×20 header. So there is no interrupt to wait on and no
//! way to reset the controller — the driver samples on a timer and must
//! tolerate whatever state the panel powered up in.
//!
//! Register map (GT1151 programming guide; matches esp-bsp
//! `esp_lcd_touch_gt1151.c` and Linux `goodix.c`), 16-bit big-endian addresses:
//!   0x8140  product ID, 4 ASCII bytes — `"1151"`
//!   0x814E  status: bit7 buffer ready, bits[3:0] touch count. Cleared by
//!           writing 0 back, which the controller needs before the next frame.
//!   0x814F  point 0, 8 bytes: id, x LE16, y LE16, size LE16, reserved

use crate::io::shared_i2c::SharedI2cBus;

/// I2C address. The GT1151 straps its address from the INT level held during
/// reset: high selects `0x14`, low selects `0x5D`. Neither line is host-driven
/// here, so the panel always comes up at `0x14` and cannot be re-strapped.
pub const ADDR: u8 = 0x14;

const REG_PRODUCT_ID: u16 = 0x8140;
const REG_STATUS: u16 = 0x814E;
const REG_POINT0: u16 = 0x814F;

/// `bit7` of [`REG_STATUS`]: a coordinate frame is ready to read.
const STATUS_READY: u8 = 0x80;
/// `bits[3:0]` of [`REG_STATUS`]: how many points the frame carries.
const STATUS_COUNT: u8 = 0x0F;

/// One point entry: id, x LE16, y LE16, size LE16, reserved.
const POINT_LEN: usize = 8;

pub type Error = esp_hal::i2c::master::Error;

async fn read(i2c: &SharedI2cBus, reg: u16, buf: &mut [u8]) -> Result<(), Error> {
    i2c.lock().await.write_read_async(ADDR, &reg.to_be_bytes(), buf).await
}

/// Clear the frame flag so the controller may publish the next one.
///
/// Skipping this wedges the panel: it keeps `bit7` set and never refreshes the
/// coordinates, so touch appears to freeze after exactly one sample.
async fn clear_status(i2c: &SharedI2cBus) -> Result<(), Error> {
    let [hi, lo] = REG_STATUS.to_be_bytes();
    i2c.lock().await.write_async(ADDR, &[hi, lo, 0]).await
}

/// Read the 4-byte product ID, for bring-up: a GT1151 answers `"1151"`.
///
/// The panel has no reset line, so this is the only way to tell "absent or
/// wedged" from "present and idle" — a released panel and a missing one both
/// report no touch.
///
/// # Errors
/// Propagates the I2C transaction error.
pub async fn product_id(i2c: &SharedI2cBus) -> Result<[u8; 4], Error> {
    let mut id = [0u8; 4];
    read(i2c, REG_PRODUCT_ID, &mut id).await?;
    Ok(id)
}

/// Read the first touch point.
///
/// `Ok(Some((x, y)))` while touched, `Ok(None)` on release **or** when no new
/// frame is ready. Treating "not ready" as a release is deliberate: `bit7` lags
/// an event by up to ~10 ms, so at a poll interval near that lag an occasional
/// frame is simply missed, and reporting the stale point instead would make a
/// release stick.
///
/// # Errors
/// Propagates the I2C transaction error.
pub async fn read_touch(i2c: &SharedI2cBus) -> Result<Option<(u16, u16)>, Error> {
    let mut status = [0u8; 1];
    read(i2c, REG_STATUS, &mut status).await?;
    if status[0] & STATUS_READY == 0 {
        return Ok(None);
    }

    let touched = status[0] & STATUS_COUNT > 0;
    let point = if touched {
        let mut buf = [0u8; POINT_LEN];
        read(i2c, REG_POINT0, &mut buf).await?;
        // Coordinates are little-endian within the entry, unlike the big-endian
        // register address used to reach it.
        Some((u16::from_le_bytes([buf[1], buf[2]]), u16::from_le_bytes([buf[3], buf[4]])))
    } else {
        None
    };

    // Clear even when the frame carried no point: the flag gates the next one.
    clear_status(i2c).await?;
    Ok(point)
}
