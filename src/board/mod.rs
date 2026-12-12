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
pub use korvo::{Board, CONSOLE_BAUD};

/// On-board display resolution — a *board fact*, independent of the `display`
/// driver feature. 4.3" ST7262E43 RGB panel on ESP32-S3-LCD-EV-Board-SUB3.
pub const SCREEN_W: u16 = 800;
pub const SCREEN_H: u16 = 480;

/// The MPLL, at 500 MHz rather than esp-hal's 400: [`PSRAM_CONFIG`] divides
/// from it, and nothing else on this board needs 400.
const MPLL: esp_hal::clock::ll::MpllClkConfig = esp_hal::clock::ll::MpllClkConfig::_500;

/// The PSRAM as this board runs it, for `esp32_platform::mem::psram_split`:
/// 250 MHz, above the part's 200 MHz rating, by decision. At 200 MHz LVGL's
/// load starves the panel's scan (885 underruns in 600 frames, 0 at 250).
pub const PSRAM_CONFIG: esp_hal::psram::PsramConfig = esp_hal::psram::PsramConfig {
    size: esp_hal::psram::PsramSize::AutoDetect,
    timing: esp_hal::psram::PsramTimingParams::MHZ_250,
};

/// Initialise esp-hal at max CPU clock with the MPLL [`PSRAM_CONFIG`] needs.
/// The rest of bring-up is the chip's and the application's: the flash raised
/// to QIO (`esp32_platform::flash::raise_to_qio`), the heap, and the main stack
/// painted before this (`esp32_platform::stack::paint_main_stack`).
#[must_use]
pub fn init() -> Peripherals {
    let mut clocks: esp_hal::clock::ClockConfig = esp_hal::clock::CpuClock::max().into();
    clocks.mpll_clk = Some(MPLL);
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(clocks))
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
