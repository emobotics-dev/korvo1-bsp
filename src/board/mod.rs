// SPDX-License-Identifier: MIT OR Apache-2.0
//! Board-level bring-up: pin wiring ([`korvo`]), RGB panel ([`display`]).

#[cfg(feature = "display")]
pub mod display;
pub mod korvo;
#[cfg(feature = "display")]
pub mod ppa;
#[cfg(feature = "lvgl-ppa")]
pub mod ppa_lvgl;

use esp_hal::{
    peripherals::{AES, CPU_CTRL, ECC, FLASH, FROM_CPU_INTR2, FROM_CPU_INTR3, LPWR, Peripherals, RNG, RSA, SHA, WIFI},
    timer::AnyTimer,
};
pub use korvo::Board;

/// On-board display resolution — a *board fact*, independent of the `display`
/// driver feature. 4.3" ST7262E43 RGB panel on ESP32-S3-LCD-EV-Board-SUB3.
pub const SCREEN_W: u16 = 800;
pub const SCREEN_H: u16 = 480;

/// Initialise esp-hal at max CPU clock. Heap setup stays with the app.
///
/// Paints the main stack first, while no interrupt is routed, so
/// [`crate::stack::main_stack_margin`] can report its high-water.
#[must_use]
pub fn init() -> Peripherals {
    crate::stack::paint_main_stack();
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()))
}

/// How the instruction cache fetches from flash.
///
/// Worth reporting at boot because it is *not* a property of the application
/// image: the ROM loads the second-stage bootloader in the mode written in that
/// bootloader's header, and the bootloader may then raise the flash to quad for
/// the app. So the mode the app actually runs at is decided by which bootloader
/// was flashed, and cannot be read off the build.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FlashFetch {
    /// Four data lines for both the address and the data phase.
    Qio,
    /// Four data lines for data only; the address goes out on one.
    Qout,
    /// Two data lines for both phases.
    Dio,
    /// Two data lines for data only.
    Dout,
    /// One line throughout.
    Single,
}

impl FlashFetch {
    /// The name esptool and ESP-IDF use for this mode.
    #[must_use]
    pub const fn as_str(self) -> &'static str {
        match self {
            Self::Qio => "qio",
            Self::Qout => "qout",
            Self::Dio => "dio",
            Self::Dout => "dout",
            Self::Single => "slow",
        }
    }
}

/// Read back the mode the cache is fetching instructions and constants in.
///
/// Matters more than it looks: only ~88 KB of this firmware lives in IRAM, so
/// the great majority of `.text` and *all* of `.rodata` - fonts and image
/// assets included - is fetched over this bus on demand. Measured on this
/// board with `lv_demo_benchmark`, the same binary runs 16 fps / 48 ms a frame
/// in DIO against 19 fps / 38 ms in QIO.
#[must_use]
pub fn flash_fetch_mode() -> FlashFetch {
    // SPI0 is the controller the cache fetches through, and `ctrl` holds the
    // read-mode bits esptool names. Not `cache_fctrl`, which carries the
    // cache's own dual/quad phase bits and reads zero here.
    //
    // SAFETY: a read of one configuration register, owned by the cache and
    // never written here.
    let ctrl = unsafe { &*esp32s31::SPI0::PTR }.ctrl().read();
    if ctrl.fread_qio().bit_is_set() {
        FlashFetch::Qio
    } else if ctrl.fread_quad().bit_is_set() {
        FlashFetch::Qout
    } else if ctrl.fread_dio().bit_is_set() {
        FlashFetch::Dio
    } else if ctrl.fread_dual().bit_is_set() {
        FlashFetch::Dout
    } else {
        FlashFetch::Single
    }
}

/// Chip-level system resources: executor timers, software interrupts, the
/// second core, and the RTC domain.
pub struct SystemResources<'a> {
    pub swi2: FROM_CPU_INTR2<'a>,
    pub swi3: FROM_CPU_INTR3<'a>,
    pub timer0: AnyTimer<'a>,
    pub timer1: AnyTimer<'a>,
    pub cpu_ctrl: CPU_CTRL<'a>,
    pub lpwr: LPWR<'a>,
    /// The radio. Here rather than in [`Board`] because it has no pins: the
    /// pin map states what this board wires up, and Wi-Fi wires up nothing.
    /// `Board::split` consumes `Peripherals` whole, so a consumer cannot reach
    /// it any other way without stealing the singleton.
    pub wifi: WIFI<'a>,
    /// The ECC accelerator. Here for the same reason as [`Self::wifi`]: it has
    /// no pins, and `Board::split` consumes `Peripherals` whole, so a consumer
    /// cannot reach it without stealing the singleton — which would hand out a
    /// second handle to a peripheral something else may already be driving.
    pub ecc: ECC<'a>,
    /// The AES accelerator, handed out for the reason [`Self::ecc`] is: a
    /// consumer that owns it cannot share it by accident.
    pub aes: AES<'a>,
    /// The SHA accelerator, the same way.
    pub sha: SHA<'a>,
    /// The random number generator, the same way: a consumer starts the TRNG
    /// with it (`esp_hal::rng::TrngSource`), and a `Trng` refuses to exist
    /// until one has.
    pub rng: RNG<'a>,
    /// The RSA/MPI accelerator, the same way: a consumer's big-number
    /// arithmetic (oxicharge's P-521 and Goldilocks fields) runs on it.
    pub rsa: RSA<'a>,
    /// Internal SPI flash — what `esp_hal::flash::Flash::new` takes, so a
    /// consumer can persist settings in its own partition.
    ///
    /// Handed out rather than kept because the BSP has no opinion about what
    /// belongs in flash. Note the cost that comes with it: on a dual-core part
    /// an erase requires the other core to stop fetching from flash, so a write
    /// parks it for tens of milliseconds. That is the caller's problem to
    /// schedule, and it is why this is a peripheral rather than a convenience
    /// method. Same field, same contract, as `m5stack-core`'s.
    pub flash: FLASH<'a>,
}
