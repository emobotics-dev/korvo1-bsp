// SPDX-License-Identifier: MIT OR Apache-2.0
//! Global heap ownership + external PSRAM integration.
//!
//! Same contract as `m5stack-core::mem`: [`init_heap`] owns DRAM region sizes;
//! PSRAM is a separate, explicit [`psram_map`] / [`psram_split`].
//!
//! S31 DRAM is ~491 KiB (`0x2F00_0000..0x2F07_AFC0`) plus ~8 KiB of reclaimable
//! ROM stack (`dram2_uninit`). The two RGB565 framebuffers (1.46 MiB) live
//! in the 16 MiB octal PSRAM.

#[cfg(feature = "psram")]
use core::mem::MaybeUninit;

use allocator_api2::vec::Vec;
pub use esp_alloc::{AnyMemory, ExternalMemory, InternalMemory};
#[cfg(feature = "psram")]
use esp_hal::peripherals::PSRAM;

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

/// Register the global heap's DRAM regions for `profile`.
pub fn init_heap(profile: HeapProfile) {
    match profile {
        HeapProfile::Default => crate::init_heap_sized!(reclaimed: 8 * 1024, dram: 64 * 1024),
        HeapProfile::Lvgl => crate::init_heap_sized!(dram: 96 * 1024),
        HeapProfile::LvglWifi => crate::init_heap_sized!(dram: 160 * 1024),
    }
}

/// Register DRAM regions at explicit sizes. A macro because `heap_allocator!`
/// sizes a `static`.
#[macro_export]
macro_rules! init_heap_sized {
    (reclaimed: $reclaimed:expr, dram: $dram:expr) => {{
        $crate::esp_alloc::heap_allocator!(#[$crate::esp_hal::ram(reclaimed)] size: $reclaimed);
        $crate::esp_alloc::heap_allocator!(size: $dram);
    }};
    (reclaimed: $reclaimed:expr) => {{
        $crate::esp_alloc::heap_allocator!(#[$crate::esp_hal::ram(reclaimed)] size: $reclaimed);
    }};
    (dram: $dram:expr) => {{
        $crate::esp_alloc::heap_allocator!(size: $dram);
    }};
}

/// Map the board's external PSRAM and return the whole region as a private
/// slice. Nothing is registered with the global heap.
#[cfg(feature = "psram")]
#[must_use]
pub fn psram_map(psram: PSRAM<'static>) -> &'static mut [MaybeUninit<u8>] {
    let psram = esp_hal::psram::Psram::new(psram, esp_hal::psram::PsramConfig::default());
    let (base, total) = psram.raw_parts();
    info!("PSRAM mapped: {} KiB private", total / 1024);
    unsafe { core::slice::from_raw_parts_mut(base.cast::<MaybeUninit<u8>>(), total) }
}

/// A private PSRAM region plus the remainder registered globally.
#[cfg(feature = "psram")]
pub struct PsramSplit {
    /// Exclusive region for a foreign allocator (or the RGB framebuffer).
    pub private: &'static mut [MaybeUninit<u8>],
}

/// Carve `reserve` bytes private from PSRAM; register the rest globally.
///
/// # Errors
///
/// When `reserve` is larger than the mapped PSRAM; nothing is registered with
/// the heap then.
#[cfg(feature = "psram")]
pub fn psram_split(psram: PSRAM<'static>, reserve: usize) -> Result<PsramSplit, &'static str> {
    let mapped = psram_map(psram);
    if reserve > mapped.len() {
        return Err("psram_split reserve exceeds mapped PSRAM");
    }
    let (private, rest) = mapped.split_at_mut(reserve);
    if !rest.is_empty() {
        unsafe {
            esp_alloc::HEAP.add_region(esp_alloc::HeapRegion::new(
                rest.as_mut_ptr().cast(),
                rest.len(),
                esp_alloc::MemoryCapability::External.into(),
            ));
        }
    }
    Ok(PsramSplit { private })
}

/// The most internal-region bytes seen in use by [`sample`].
///
/// `esp-alloc`'s own `max_usage` sums every region, PSRAM included, so it
/// cannot say how full internal RAM got, which is the scarce one.
static INTERNAL_MAX: core::sync::atomic::AtomicUsize = core::sync::atomic::AtomicUsize::new(0);

/// Record the internal regions' current use, keeping the largest seen.
///
/// A high-water mark is only as good as the moments it is taken: call it where
/// the peak plausibly is, such as after the radio is up and at each session
/// end.
pub fn sample() {
    let stats = esp_alloc::HEAP.stats();
    let internal: usize = stats
        .region_stats
        .iter()
        .flatten()
        .filter(|r| !r.capabilities.contains(esp_alloc::MemoryCapability::External))
        .map(|r| r.used)
        .sum();
    INTERNAL_MAX.fetch_max(internal, core::sync::atomic::Ordering::Relaxed);
}

/// The internal regions' high-water mark over every [`sample`] so far.
#[must_use]
pub fn internal_high_water() -> usize {
    INTERNAL_MAX.load(core::sync::atomic::Ordering::Relaxed)
}

/// Free bytes in internal DRAM regions.
pub fn internal_free() -> usize {
    esp_alloc::HEAP.free_caps(esp_alloc::MemoryCapability::Internal.into())
}

/// Free bytes in the external (PSRAM) region of the global heap.
pub fn external_free() -> usize {
    esp_alloc::HEAP.free_caps(esp_alloc::MemoryCapability::External.into())
}

/// A zeroed byte buffer in internal DRAM, suitable as a DMA descriptor arena.
#[must_use]
pub fn dma_buffer(len: usize) -> Vec<u8, InternalMemory> {
    let mut v = Vec::with_capacity_in(len, InternalMemory);
    v.resize(len, 0);
    v
}

/// What [`psram_buffer`] returns, nameable without this crate's allocator.
#[cfg(feature = "psram")]
pub type PsramBuffer = Vec<u8, ExternalMemory>;

/// A zeroed byte buffer on the PSRAM heap that [`psram_split`] registered.
///
/// `alloc::vec!` never lands there while internal DRAM has room: `esp-alloc`
/// is first-fit and [`init_heap`] registers DRAM first, so PSRAM is reached
/// only by naming it. For socket rings, TLS records and message buffers, which
/// otherwise compete with the radio for DRAM.
#[cfg(feature = "psram")]
#[must_use]
pub fn psram_buffer(len: usize) -> PsramBuffer {
    let mut v = Vec::with_capacity_in(len, ExternalMemory);
    v.resize(len, 0);
    v
}

/// No-op: S31 can DMA from PSRAM.
#[inline]
pub fn assert_dma_capable(_buf: &[u8]) {}
