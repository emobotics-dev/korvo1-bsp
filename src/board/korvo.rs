// SPDX-License-Identifier: MIT OR Apache-2.0
//! ESP32-S31-Korvo-1 pin map and `Board::split`.

use esp_hal::{
    Blocking,
    gpio::AnyPin,
    i2c::master::{BusTimeout, Config as I2cConfig, I2c, SoftwareTimeout},
    peripherals::{Peripherals, UART0},
    time::Rate,
    timer::{AnyTimer, timg::TimerGroup},
};

use crate::{board::SystemResources, io::buttons::ButtonResources};

/// The rate the console runs UART0 at: the CP2102N's default, and the ROM's.
pub const CONSOLE_BAUD: u32 = 115_200;

/// UART0 via the onboard CP2102N (GPIO58 TX, GPIO59 RX): the console's port.
pub struct Uart0Resources {
    pub uart: UART0<'static>,
    pub tx: AnyPin<'static>,
    pub rx: AnyPin<'static>,
}

/// RGB LCD pins + AXI DMA channel 0 (LCD is AXI `peri_sel` 0).
pub struct LcdResources {
    pub data0: AnyPin<'static>,
    pub data1: AnyPin<'static>,
    pub data2: AnyPin<'static>,
    pub data3: AnyPin<'static>,
    pub data4: AnyPin<'static>,
    pub data5: AnyPin<'static>,
    pub data6: AnyPin<'static>,
    pub data7: AnyPin<'static>,
    pub data8: AnyPin<'static>,
    pub data9: AnyPin<'static>,
    pub data10: AnyPin<'static>,
    pub data11: AnyPin<'static>,
    pub data12: AnyPin<'static>,
    pub data13: AnyPin<'static>,
    pub data14: AnyPin<'static>,
    pub data15: AnyPin<'static>,
    pub pclk: AnyPin<'static>,
    pub hsync: AnyPin<'static>,
    pub vsync: AnyPin<'static>,
    pub de: AnyPin<'static>,
    /// GPIO38 — `LCD_CS` on J14 pin 31, held high.
    ///
    /// Not the panel's display-enable: SUB3 keeps `LCD_DISP` on the panel FPC
    /// behind a pull-up, and it never reaches the 2x20 header. This line is the
    /// SPI chip select for the SUB2 panel, which needs a command sequence that
    /// SUB3's ST7262E43 does not — holding it high leaves that bus idle.
    pub disp: AnyPin<'static>,
    pub dma: esp_hal::peripherals::DMA_AXI_CH0<'static>,
}

/// Shared I2C0: ES8389 codec + GT1151 touch (GPIO0 SDA, GPIO1 SCL).
pub type I2c0 = I2c<'static, Blocking>;

/// Korvo-1 pin map.
pub struct Board {
    pub uart0: Uart0Resources,
    pub lcd: LcdResources,
    pub i2c0: I2c0,
    pub buttons: ButtonResources,
    pub psram: esp_hal::peripherals::PSRAM<'static>,
    pub system: SystemResources<'static>,
}

impl Board {
    /// Wire the Korvo-1 pin map. Call once with the output of
    /// [`crate::board::init`].
    ///
    /// # Panics
    ///
    /// If I2C0 rejects its configuration. That configuration is constant, so
    /// this is a defect in the BSP, met on the first boot, never a runtime
    /// condition.
    #[must_use]
    #[expect(
        clippy::expect_used,
        reason = "I2C0's config is a constant 400 kHz with a 20-cycle bus timeout, both inside the controller's range, so ConfigError cannot arise at runtime"
    )]
    pub fn split(peripherals: Peripherals) -> Self {
        let i2c0 = I2c::new(
            peripherals.I2C0,
            I2cConfig::default()
                .with_frequency(Rate::from_khz(400))
                .with_timeout(BusTimeout::BusCycles(20))
                .with_software_timeout(SoftwareTimeout::Transaction(esp_hal::time::Duration::from_millis(25))),
        )
        .expect("I2C0 init failed")
        .with_sda(AnyPin::from(peripherals.GPIO0))
        .with_scl(AnyPin::from(peripherals.GPIO1));

        let tg0 = TimerGroup::new(peripherals.TIMG0);
        let tg1 = TimerGroup::new(peripherals.TIMG1);
        let system = SystemResources {
            swi2: peripherals.FROM_CPU_INTR2,
            swi3: peripherals.FROM_CPU_INTR3,
            timer0: AnyTimer::from(tg0.timer0),
            timer1: AnyTimer::from(tg1.timer0),
            cpu_ctrl: peripherals.CPU_CTRL,
            lpwr: peripherals.LPWR,
            wifi: peripherals.WIFI,
            ecc: peripherals.ECC,
            aes: peripherals.AES,
            sha: peripherals.SHA,
            rng: peripherals.RNG,
            rsa: peripherals.RSA,
            flash: peripherals.FLASH,
        };

        Board {
            uart0: Uart0Resources {
                uart: peripherals.UART0,
                tx: AnyPin::from(peripherals.GPIO58),
                rx: AnyPin::from(peripherals.GPIO59),
            },
            lcd: LcdResources {
                data0: AnyPin::from(peripherals.GPIO8),
                data1: AnyPin::from(peripherals.GPIO9),
                data2: AnyPin::from(peripherals.GPIO10),
                data3: AnyPin::from(peripherals.GPIO11),
                data4: AnyPin::from(peripherals.GPIO12),
                data5: AnyPin::from(peripherals.GPIO13),
                data6: AnyPin::from(peripherals.GPIO14),
                data7: AnyPin::from(peripherals.GPIO15),
                data8: AnyPin::from(peripherals.GPIO16),
                data9: AnyPin::from(peripherals.GPIO17),
                data10: AnyPin::from(peripherals.GPIO18),
                data11: AnyPin::from(peripherals.GPIO19),
                data12: AnyPin::from(peripherals.GPIO33),
                data13: AnyPin::from(peripherals.GPIO34),
                data14: AnyPin::from(peripherals.GPIO35),
                data15: AnyPin::from(peripherals.GPIO36),
                pclk: AnyPin::from(peripherals.GPIO40),
                hsync: AnyPin::from(peripherals.GPIO44),
                vsync: AnyPin::from(peripherals.GPIO45),
                de: AnyPin::from(peripherals.GPIO43),
                disp: AnyPin::from(peripherals.GPIO38),
                dma: peripherals.DMA_AXI_CH0,
            },
            i2c0,
            buttons: ButtonResources { adc: peripherals.ADC1, pin: peripherals.GPIO42 },
            psram: peripherals.PSRAM,
            system,
        }
    }
}
