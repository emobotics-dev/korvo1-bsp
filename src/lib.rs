// SPDX-License-Identifier: MIT OR Apache-2.0
//! Board support crate for the **ESP32-S31-Korvo-1** EVK.
//!
//! Provides board bring-up ([`board`]), a UART console ([`io`]), and optional
//! global-heap / PSRAM ownership ([`mem`]). The public surface is deliberately
//! close to [`m5stack-core`](https://crates.io/crates/m5stack-core) so
//! oxicharge (and other consumers) can port by swapping the BSP crate.
//!
//! The crate owns the board/chip boilerplate a binary would otherwise
//! hand-roll, so a consumer's `main` collapses to a thin entry shell:
//!
//! - [`mem::init_heap`] — the global heap (`heap` feature, implied by `psram`).
//! - [`io::console::install`] — logging over UART0 (CP2102N).
//! - the `panic-handler` feature exports the `#[panic_handler]`.
//! - [`app_desc!`] the esp-idf app descriptor (`app-desc` feature).
#![no_std]
#![cfg_attr(feature = "console-serial", feature(impl_trait_in_assoc_type))]
#![warn(clippy::all, clippy::pedantic)]
#![cfg_attr(not(test), warn(clippy::unwrap_used, clippy::expect_used))]

use esp_rom_sys as _;
// Feature-only: `rtos-trace` turns on esp-rtos's scheduler hooks, which
// `monitor` implements; this crate names esp-rtos nowhere else.
#[cfg(feature = "rtos-trace")]
use esp_rtos as _;

#[macro_use]
mod fmt;

/// `usize` to `u32`, losslessly.
///
/// The two are one width on the only target this crate builds for, and that is
/// checked by the types rather than asserted: `usize::to_le_bytes` returns
/// `[u8; 4]` only where `usize` is 32 bits, so on any other target this does
/// not compile. An `as` cast would compile everywhere and truncate silently.
pub(crate) const fn usize_to_u32(v: usize) -> u32 {
    u32::from_le_bytes(v.to_le_bytes())
}

/// Replaces embassy-executor's `Spawner::must_spawn`, dropped in 0.10.
#[macro_export]
macro_rules! must_spawn {
    ($spawner:expr, $task:expr) => {
        $spawner.spawn($task.unwrap_or_else(|e| ::core::panic!(concat!("spawn ", stringify!($task), ": {:?}"), e)))
    };
}

pub mod board;
pub mod driver;
pub mod io;
#[cfg(feature = "heap")]
pub mod mem;
/// Board health: scheduling latency, heap regions, thread stacks.
#[cfg(feature = "monitor")]
pub mod monitor;
pub mod stack;
#[cfg(feature = "heap")]
pub use {esp_alloc, esp_hal};

/// BSP-provided `#[panic_handler]` (opt in with the `panic-handler` feature).
#[cfg(feature = "panic-handler")]
#[panic_handler]
fn panic(info: &core::panic::PanicInfo) -> ! {
    crate::io::console::on_panic(info)
}

#[cfg(feature = "app-desc")]
#[doc(hidden)]
pub use esp_bootloader_esp_idf as __bootloader;

/// Reads back the descriptor [`app_desc!`] emits.
#[cfg(feature = "app-desc")]
#[must_use]
pub fn app_desc() -> &'static __bootloader::EspAppDesc {
    unsafe extern "C" {
        #[link_name = "esp_app_desc"]
        static ESP_APP_DESC: __bootloader::EspAppDesc;
    }
    unsafe { &ESP_APP_DESC }
}

#[cfg(feature = "app-desc")]
#[doc(hidden)]
pub const PKG_VERSION_BYTES: usize = 16;

#[cfg(feature = "app-desc")]
#[doc(hidden)]
#[must_use]
pub const fn __str_to_fixed<const N: usize>(s: &str) -> [u8; N] {
    let bytes = s.as_bytes();
    let mut out = [0u8; N];
    let mut i = 0;
    while i < bytes.len() && i < N {
        out[i] = bytes[i];
        i += 1;
    }
    out
}

#[cfg(all(feature = "app-desc", feature = "identity"))]
fn pkg_version() -> &'static str {
    unsafe extern "C" {
        #[link_name = "korvo1_bsp_pkg_version"]
        static PKG_VERSION: [u8; PKG_VERSION_BYTES];
    }
    let bytes = unsafe { &PKG_VERSION };
    let len = bytes.iter().position(|&b| b == 0).unwrap_or(bytes.len());
    core::str::from_utf8(&bytes[..len]).unwrap_or("?")
}

/// The ELF's content hash from the esp-idf application descriptor.
#[cfg(feature = "app-desc")]
#[must_use]
pub fn app_elf_sha256() -> &'static [u8; 32] {
    app_desc().app_elf_sha256()
}

/// Log the identity line (`identity: <mark> version=… app_elf_sha256=…`): at
/// boot, and again when a console verb asks a running board which image it is.
#[cfg(feature = "app-desc")]
pub fn log_boot_identity() {
    use core::fmt::Write as _;

    let desc = app_desc();
    let sha = desc.app_elf_sha256();
    let mut hex = heapless::String::<12>::new();
    for byte in &sha[..6] {
        let _ = write!(hex, "{byte:02x}");
    }
    #[cfg(feature = "identity")]
    log::info!("{} {} version={} app_elf_sha256={hex}", io::console::markers::IDENTITY, desc.version(), pkg_version());
    #[cfg(not(feature = "identity"))]
    log::info!(
        "{} {} version={} app_elf_sha256={hex}",
        io::console::markers::IDENTITY,
        desc.project_name(),
        desc.version()
    );
}

/// Emit the esp-idf application descriptor. Invoke once **in the binary**.
#[cfg(all(feature = "app-desc", not(feature = "identity")))]
#[macro_export]
macro_rules! app_desc {
    () => {
        #[unsafe(export_name = "korvo1_bsp_pkg_version")]
        #[used]
        static __KORVO1_BSP_PKG_VERSION: [u8; $crate::PKG_VERSION_BYTES] =
            $crate::__str_to_fixed(env!("CARGO_PKG_VERSION"));
        $crate::__bootloader::esp_app_desc!(
            env!("CARGO_PKG_VERSION"),
            env!("CARGO_BIN_NAME"),
            $crate::__bootloader::BUILD_TIME,
            $crate::__bootloader::BUILD_DATE,
            $crate::__bootloader::ESP_IDF_COMPATIBLE_VERSION,
            $crate::__bootloader::MMU_PAGE_SIZE,
            0,
            u16::MAX,
            $crate::__bootloader::SECURE_VERSION
        );
    };
}

/// See the non-`identity` [`app_desc!`].
#[cfg(all(feature = "app-desc", feature = "identity"))]
#[macro_export]
macro_rules! app_desc {
    () => {
        const _: () = ::core::assert!(
            ::core::concat!(
                ::core::env!("CARGO_PKG_NAME"),
                "/",
                ::core::env!("CARGO_BIN_NAME"),
                "/",
                ::core::env!("KORVO1_BSP_BUILD_MARK")
            )
            .len()
                <= 31,
            "korvo1_bsp::app_desc!(): identity mark exceeds 31 bytes"
        );
        #[unsafe(export_name = "korvo1_bsp_pkg_version")]
        #[used]
        static __KORVO1_BSP_PKG_VERSION: [u8; $crate::PKG_VERSION_BYTES] =
            $crate::__str_to_fixed(env!("CARGO_PKG_VERSION"));
        $crate::__bootloader::esp_app_desc!(
            ::core::concat!(
                ::core::env!("CARGO_PKG_NAME"),
                "/",
                ::core::env!("CARGO_BIN_NAME"),
                "/",
                ::core::env!("KORVO1_BSP_BUILD_MARK")
            ),
            env!("CARGO_BIN_NAME"),
            $crate::__bootloader::BUILD_TIME,
            $crate::__bootloader::BUILD_DATE,
            $crate::__bootloader::ESP_IDF_COMPATIBLE_VERSION,
            $crate::__bootloader::MMU_PAGE_SIZE,
            0,
            u16::MAX,
            $crate::__bootloader::SECURE_VERSION
        );
    };
    ($prefix:literal) => {
        const _: () = ::core::assert!(
            ::core::concat!($prefix, "/", ::core::env!("KORVO1_BSP_BUILD_MARK")).len() <= 31,
            "korvo1_bsp::app_desc!(prefix): identity mark exceeds 31 bytes"
        );
        #[unsafe(export_name = "korvo1_bsp_pkg_version")]
        #[used]
        static __KORVO1_BSP_PKG_VERSION: [u8; $crate::PKG_VERSION_BYTES] =
            $crate::__str_to_fixed(env!("CARGO_PKG_VERSION"));
        $crate::__bootloader::esp_app_desc!(
            ::core::concat!($prefix, "/", ::core::env!("KORVO1_BSP_BUILD_MARK")),
            env!("CARGO_BIN_NAME"),
            $crate::__bootloader::BUILD_TIME,
            $crate::__bootloader::BUILD_DATE,
            $crate::__bootloader::ESP_IDF_COMPATIBLE_VERSION,
            $crate::__bootloader::MMU_PAGE_SIZE,
            0,
            u16::MAX,
            $crate::__bootloader::SECURE_VERSION
        );
    };
}
