// SPDX-License-Identifier: MIT OR Apache-2.0
//! oxivgl scan-out glue over the BSP RGB panel.

extern crate alloc;

use alloc::boxed::Box;
use core::ptr::NonNull;

use esp_radio_rtos_driver::semaphore::{SemaphoreHandle, SemaphoreKind, SemaphorePtr};
use korvo1_bsp::board::display::RgbPanel;
use oxivgl::scanout::ScanOut;

/// Owns the panel and a vblank semaphore. Leaked for the program life.
pub struct ScanDriver {
    panel: RgbPanel,
    sem: SemaphorePtr,
}

// SAFETY: semaphore and panel IRQ state are meant to be shared with the ISR.
unsafe impl Sync for ScanDriver {}
unsafe impl Send for ScanDriver {}

impl ScanDriver {
    /// Leak the driver, install the vblank hook, register it with oxivgl.
    pub fn leak(panel: RgbPanel) -> &'static Self {
        let sem = SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 });
        let this = Box::leak(Box::new(Self { panel, sem: sem.leak() }));
        this.panel.set_vblank_hook(vblank_give, core::ptr::from_ref(this).cast_mut().cast());
        this
    }

    fn handle(&self) -> &SemaphoreHandle {
        // SAFETY: `sem` came from `SemaphoreHandle::leak` and is never deleted.
        unsafe { SemaphoreHandle::ref_from_ptr(&self.sem) }
    }
}

fn vblank_give(ctx: *mut ()) {
    if ctx.is_null() {
        return;
    }
    // SAFETY: `leak` passed this ScanDriver as ctx; ISR-safe give.
    let d = unsafe { &*ctx.cast::<ScanDriver>() };
    d.handle().try_give_from_isr(None);
}

impl ScanOut for ScanDriver {
    fn present(&self, fb: NonNull<u8>) {
        self.panel.present(fb);
    }

    fn wait_presented(&self) {
        let _ = self.handle().take(None);
    }
}
