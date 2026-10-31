// SPDX-License-Identifier: MIT OR Apache-2.0
//! The console's tap. A twin of `m5stack-core`'s, which tests it on the host;
//! this crate's library has no host target.

use core::cell::Cell;

use embassy_sync::blocking_mutex::{Mutex, raw::RawMutex};

/// A second reader of the console's output. The drain hands it every slice it
/// writes to the transmitter, markers included, in order and without gaps.
///
/// Called from the drain task before the transmitter write, outside the ring's
/// lock. It must not block: the drain waits for it.
pub trait Tap: Sync {
    fn bytes(&self, data: &[u8]);
}

/// The one registered tap, if any.
pub(crate) struct TapSlot<M: RawMutex>(Mutex<M, Cell<Option<&'static dyn Tap>>>);

impl<M: RawMutex> TapSlot<M> {
    pub(crate) const fn new() -> Self {
        Self(Mutex::new(Cell::new(None)))
    }

    /// Replaces the registered tap.
    pub(crate) fn set(&self, tap: &'static dyn Tap) {
        self.0.lock(|slot| slot.set(Some(tap)));
    }

    /// Hands `data` to the registered tap; nothing without one.
    pub(crate) fn feed(&self, data: &[u8]) {
        if let Some(tap) = self.0.lock(Cell::get) {
            tap.bytes(data);
        }
    }
}
