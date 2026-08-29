// SPDX-License-Identifier: MIT OR Apache-2.0
//! Shared I2C0 bus: the ES8389 codec and the GT1151 touch panel sit on it.

use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, mutex::Mutex};
use esp_hal::{Async, i2c::master::I2c};

/// Shared I2C bus for cooperative tasks on one core.
///
/// NOT `Send`/`Sync`, deliberately: `I2c<'static, Async>` is `!Send` in esp-hal
/// because an async peripheral's wakers and interrupt state belong to the core
/// that armed it with `into_async()`. Moving the bus to another core is a build
/// error rather than silent, unchecked breakage.
///
/// `CriticalSectionRawMutex` guards the flag check against preemption from any
/// context; the critical section is not held across the transaction, since the
/// guard is released at the next `.await`.
pub struct SharedI2cBus(Mutex<CriticalSectionRawMutex, I2c<'static, Async>>);

impl SharedI2cBus {
    #[must_use]
    pub const fn new(i2c: I2c<'static, Async>) -> Self {
        Self(Mutex::new(i2c))
    }

    pub fn lock(
        &self,
    ) -> impl core::future::Future<Output = embassy_sync::mutex::MutexGuard<'_, CriticalSectionRawMutex, I2c<'static, Async>>>
    {
        self.0.lock()
    }
}
