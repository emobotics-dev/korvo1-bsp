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
    peripherals::{CPU_CTRL, FROM_CPU_INTR0, FROM_CPU_INTR1, FROM_CPU_INTR2, FROM_CPU_INTR3, LPWR, Peripherals},
    timer::AnyTimer,
};
pub use korvo::Board;

/// On-board display resolution — a *board fact*, independent of the `display`
/// driver feature. 4.3" ST7262E43 RGB panel on ESP32-S3-LCD-EV-Board-SUB3.
pub const SCREEN_W: u16 = 800;
pub const SCREEN_H: u16 = 480;

/// Initialise esp-hal at max CPU clock. Heap setup stays with the app.
pub fn init() -> Peripherals {
    esp_hal::init(esp_hal::Config::default().with_cpu_clock(esp_hal::clock::CpuClock::max()))
}

/// Chip-level system resources: executor timers, software interrupts, the
/// second core, and the RTC domain.
pub struct SystemResources<'a> {
    pub swi0: FROM_CPU_INTR0<'a>,
    pub swi1: FROM_CPU_INTR1<'a>,
    pub swi2: FROM_CPU_INTR2<'a>,
    pub swi3: FROM_CPU_INTR3<'a>,
    pub timer0: AnyTimer<'a>,
    pub timer1: AnyTimer<'a>,
    pub cpu_ctrl: CPU_CTRL<'a>,
    pub lpwr: LPWR<'a>,
}
