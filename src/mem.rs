// SPDX-License-Identifier: MIT OR Apache-2.0
//! The global heap's DRAM regions, at this board's sizes.
//!
//! The rest of the heap and PSRAM is the chip's, in `esp32_platform::mem`:
//! PSRAM with [`crate::board::PSRAM_CONFIG`], free bytes, DMA-safe buffers.
//!
//! S31 DRAM is ~491 KiB (`0x2F00_0000..0x2F07_AFC0`) plus ~8 KiB of reclaimable
//! ROM stack (`dram2_uninit`). The two RGB565 framebuffers (1.46 MiB) live
//! in the 16 MiB octal PSRAM.

/// Heap size profile — DRAM region sizes for a workload.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HeapProfile {
    /// Typical firmware: reclaimed-ROM + a slice of DRAM.
    Default,
    /// LVGL UI: DRAM for the object/style pool. Framebuffer is PSRAM, private.
    Lvgl,
    /// LVGL UI *and* the radio. Wi-Fi's buffers and the blob's allocations come
    /// out of internal DRAM and do not fit alongside LVGL in [`Self::Lvgl`]'s
    /// 96 KiB -- association fails with `esp-alloc OOM` part-way through
    /// bringing the stack up, which looks like a Wi-Fi fault rather than a
    /// sizing one.
    LvglWifi,
}

/// Register the global heap's DRAM regions for `profile`. Call once, after
/// `esp_hal::init` and before any allocation.
pub fn init_heap(profile: HeapProfile) {
    match profile {
        HeapProfile::Default => {
            esp_alloc::heap_allocator!(#[esp_hal::ram(reclaimed)] size: 8 * 1024);
            esp_alloc::heap_allocator!(size: 64 * 1024);
        }
        HeapProfile::Lvgl => esp_alloc::heap_allocator!(size: 96 * 1024),
        HeapProfile::LvglWifi => esp_alloc::heap_allocator!(size: 160 * 1024),
    }
}
