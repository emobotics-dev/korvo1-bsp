// SPDX-License-Identifier: MIT OR Apache-2.0
//! 800×480 RGB565 panel on LCD_CAM + AXI DMA.
//!
//! esp-hal 1.2.0-rc.0 does not yet expose LCD_CAM on ESP32-S31
//! (`rgb_display` is `not_supported`). This module talks to the PAC
//! (`LCD_CAM`, `AXI_DMA`, `HP_SYS_CLKRST`) until the HAL grows the driver.
//!
//! Consumer seam matches m5stack-core: [`RgbPanel::show_raw_data`] blits a
//! dirty rectangle into the PSRAM framebuffer the panel DMA-scans.

use core::convert::Infallible;

use esp_hal::gpio::{Level, Output, OutputConfig, OutputSignal, interconnect::PeripheralOutput};

use crate::board::{SCREEN_H, SCREEN_W, korvo::LcdResources};

/// RGB565 framebuffer size in bytes.
pub const FRAME_BYTES: usize = SCREEN_W as usize * SCREEN_H as usize * 2;

/// Espressif BSP timings for SUB3 / ST7262E43.
const PCLK_HZ: u32 = 18_000_000;
const HSYNC_PULSE: u32 = 40;
const HSYNC_BACK: u32 = 40;
const HSYNC_FRONT: u32 = 48;
const VSYNC_PULSE: u32 = 23;
const VSYNC_BACK: u32 = 32;
const VSYNC_FRONT: u32 = 13;

/// Bytes per DMA descriptor: two scanlines (fits the 12-bit size field).
const DESC_BYTES: usize = SCREEN_W as usize * 2 * 2;
const DESC_COUNT: usize = FRAME_BYTES / DESC_BYTES;

/// AXI DMA trigger ID for LCD0 (`SOC_GDMA_TRIG_PERIPH_LCD0`).
const AXI_PERI_LCD0: u8 = 0;

#[derive(Clone, Copy)]
#[repr(C, align(8))]
struct DmaDesc {
    dw0: u32,
    buffer: *mut u8,
    next: *mut DmaDesc,
}

// SAFETY: descriptors are only written during [`RgbPanel::new`], before DMA
// starts, then read by the AXI DMA engine for the rest of the program.
static mut DESCS: [DmaDesc; DESC_COUNT] =
    [DmaDesc { dw0: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() }; DESC_COUNT];

/// Errors from RGB panel bring-up or blit.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DisplayError {
    /// Framebuffer is the wrong size.
    Framebuffer,
    /// Rectangle is outside the panel.
    Bounds,
}

impl From<Infallible> for DisplayError {
    fn from(e: Infallible) -> Self {
        match e {}
    }
}

/// Running RGB panel: DMA scans `fb` continuously.
///
/// `show_raw_data` is the oxivgl [`DisplayOutput`] shape — blit into the
/// framebuffer; the panel hardware is already scanning it.
pub struct RgbPanel {
    fb: &'static mut [u8],
    _disp: Output<'static>,
    _dma: esp_hal::peripherals::DMA_AXI_CH0<'static>,
}

// SAFETY: sole owner of the framebuffer and the DMA channel; moved onto the
// flush thread once, never shared.
unsafe impl Send for RgbPanel {}

impl RgbPanel {
    /// Bring up LCD_CAM RGB + AXI DMA looping over `fb`.
    ///
    /// `fb` must be [`FRAME_BYTES`] of PSRAM (DMA-reachable on S31).
    pub fn new(lcd: LcdResources, fb: &'static mut [u8]) -> Result<Self, DisplayError> {
        if fb.len() != FRAME_BYTES {
            return Err(DisplayError::Framebuffer);
        }

        enable_lcd_clocks();
        let lcd = mux_lcd_pins(lcd);

        let disp = Output::new(lcd.disp, Level::High, OutputConfig::default());

        configure_lcd_cam();
        // SAFETY: DESCS is touched only here, before DMA starts.
        unsafe { start_axi_dma(fb.as_mut_ptr()) };

        start_lcd();

        Ok(Self { fb, _disp: disp, _dma: lcd.dma })
    }

    /// Blit an RGB565 rectangle into the framebuffer. Matches
    /// `lcd-async::Display::show_raw_data` / oxivgl `DisplayOutput`.
    pub async fn show_raw_data(&mut self, x: u16, y: u16, w: u16, h: u16, data: &[u8]) -> Result<(), DisplayError> {
        let (x, y, w, h) = (x as usize, y as usize, w as usize, h as usize);
        if x.saturating_add(w) > SCREEN_W as usize || y.saturating_add(h) > SCREEN_H as usize {
            return Err(DisplayError::Bounds);
        }
        let stride = SCREEN_W as usize * 2;
        let row_bytes = w * 2;
        for row in 0..h {
            let dst = (y + row) * stride + x * 2;
            let src = row * row_bytes;
            let end = src.saturating_add(row_bytes);
            if end > data.len() || dst + row_bytes > self.fb.len() {
                return Err(DisplayError::Bounds);
            }
            self.fb[dst..dst + row_bytes].copy_from_slice(&data[src..end]);
        }
        Ok(())
    }
}

fn connect_one(pin: impl PeripheralOutput<'static>, signal: OutputSignal) {
    let pin = pin.into();
    pin.apply_output_config(&OutputConfig::default());
    pin.set_output_enable(true);
    signal.connect_to(&pin);
}

fn enable_lcd_clocks() {
    let clkrst = unsafe { &*esp32s31::HP_SYS_CLKRST::PTR };
    // SAFETY: LCD_CAM is otherwise unclaimed (not in the esp-hal peripheral
    // set); we own its clocks for the rest of the program.
    unsafe {
        clkrst.lcdcam_lcdcam_ctrl0().modify(|_, w| {
            w.clk_en().set_bit();
            w.clk_src_sel().bits(1); // PLL120M core
            w.clk_div_num().bits(1); // div 2
            w.clk_div_denominator().bits(0);
            w.clk_div_numerator().bits(0)
        });
        clkrst.lcdcam_ctrl0().modify(|_, w| {
            w.apb_clk_en().set_bit();
            w.sys_clk_en().set_bit()
        });
        clkrst.lcdcam_ctrl0().modify(|_, w| w.apb_rst_en().set_bit());
        clkrst.lcdcam_ctrl0().modify(|_, w| w.apb_rst_en().clear_bit());
        clkrst.lcdcam_ctrl0().modify(|_, w| w.rst_en().set_bit());
        clkrst.lcdcam_ctrl0().modify(|_, w| w.rst_en().clear_bit());
        clkrst.lcdcam_lcd_ctrl0().modify(|_, w| {
            w.clk_en().set_bit();
            w.clk_src_sel().bits(1); // PLL160M
            w.clk_div_num().bits(0); // div 1 → 160 MHz LCD_CLK
            w.clk_div_denominator().bits(0);
            w.clk_div_numerator().bits(0)
        });
    }
}

fn configure_lcd_cam() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    unsafe {
        lcd.lcd_user().modify(|_, w| w.lcd_reset().set_bit());
        lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().set_bit());

        // PCLK = LCD_CLK / 9 ≈ 17.8 MHz (target 18 MHz). Sample on negedge.
        lcd.lcd_clock().modify(|_, w| {
            w.lcd_clk_equ_sysclk().clear_bit();
            w.lcd_clkcnt_n().bits(8);
            w.lcd_ck_idle_edge().clear_bit();
            w.lcd_ck_out_edge().set_bit()
        });

        lcd.lcd_user().modify(|_, w| {
            w.lcd_cmd().clear_bit();
            w.lcd_dummy().clear_bit();
            w.lcd_dout().set_bit();
            w.lcd_byte_mode().bits(1); // 16-bit DMA stride
            w.lcd_always_out_en().set_bit()
        });
        lcd.lcd_misc().modify(|_, w| {
            w.lcd_rgb_mode_en().set_bit();
            w.lcd_wire_mode().bits(1); // 16-bit wire
            w.lcd_next_frame_en().set_bit();
            w.lcd_bk_en().set_bit()
        });

        let hsw = HSYNC_PULSE;
        let hbp = HSYNC_BACK;
        let hfp = HSYNC_FRONT;
        let vsw = VSYNC_PULSE;
        let vbp = VSYNC_BACK;
        let vfp = VSYNC_FRONT;
        lcd.lcd_rgb_ctrl().modify(|_, w| {
            w.lcd_hsync_width().bits((hsw - 1) as u8);
            w.lcd_vsync_width().bits((vsw - 1) as u16);
            w.lcd_hs_blank_en().set_bit();
            w.lcd_hsync_idle_pol().set_bit();
            w.lcd_vsync_idle_pol().set_bit();
            w.lcd_de_idle_pol().clear_bit();
            w.lcd_hsync_position().bits(0)
        });
        lcd.lcd_rgb_blank().modify(|_, w| {
            w.lcd_hb_front().bits((hbp + hsw - 1) as u16);
            w.lcd_vb_front().bits((vbp + vsw - 1) as u16)
        });
        lcd.lcd_rgb_horizontal().modify(|_, w| {
            w.lcd_ha_width().bits(u16::from(SCREEN_W) - 1);
            w.lcd_ht_width().bits((hsw + hbp + u32::from(SCREEN_W) + hfp - 1) as u16)
        });
        lcd.lcd_rgb_vertical().modify(|_, w| {
            w.lcd_va_height().bits(u16::from(SCREEN_H) - 1);
            w.lcd_vt_height().bits((vsw + vbp + u32::from(SCREEN_H) + vfp - 1) as u16)
        });

        lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
    }
    let _ = PCLK_HZ;
}

unsafe fn start_axi_dma(fb: *mut u8) {
    let descs = unsafe { &mut *core::ptr::addr_of_mut!(DESCS) };
    let base = descs.as_mut_ptr();
    for i in 0..DESC_COUNT {
        let last = i + 1 == DESC_COUNT;
        let suc_eof = u32::from(last);
        let d = &mut descs[i];
        d.dw0 = (DESC_BYTES as u32) // size
            | ((DESC_BYTES as u32) << 12) // length
            | (suc_eof << 30)
            | (1 << 31); // owner = DMA
        d.buffer = unsafe { fb.add(i * DESC_BYTES) };
        d.next = if last { base } else { unsafe { base.add(i + 1) } };
    }

    let axi = unsafe { &*esp32s31::AXI_DMA::PTR };
    let ch = axi.out_ch(0);
    ch.out_conf0().modify(|_, w| w.out_rst().set_bit());
    ch.out_conf0().modify(|_, w| w.out_rst().clear_bit());
    // SAFETY: peri_sel 0 is LCD_CAM on S31 AXI DMA.
    ch.out_peri_sel().modify(|_, w| unsafe { w.peri_out_sel().bits(AXI_PERI_LCD0) });
    ch.out_conf1().modify(|_, w| w.out_check_owner().set_bit());
    ch.out_conf0().modify(|_, w| w.out_auto_wrback().set_bit());
    // SAFETY: `base` is the SRAM descriptor ring, 8-aligned, live for program life.
    ch.out_link2().modify(|_, w| unsafe { w.outlink_addr().bits(base as u32) });
    ch.out_link1().modify(|_, w| w.outlink_start().set_bit());
}

fn start_lcd() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_start().set_bit());
}

/// Connect LCD GPIOs via the GPIO matrix. Called from [`RgbPanel::new`].
pub(crate) fn mux_lcd_pins(lcd: LcdResources) -> LcdResources {
    connect_one(unsafe { lcd.data0.clone_unchecked() }, OutputSignal::LCD_DATA0);
    connect_one(unsafe { lcd.data1.clone_unchecked() }, OutputSignal::LCD_DATA1);
    connect_one(unsafe { lcd.data2.clone_unchecked() }, OutputSignal::LCD_DATA2);
    connect_one(unsafe { lcd.data3.clone_unchecked() }, OutputSignal::LCD_DATA3);
    connect_one(unsafe { lcd.data4.clone_unchecked() }, OutputSignal::LCD_DATA4);
    connect_one(unsafe { lcd.data5.clone_unchecked() }, OutputSignal::LCD_DATA5);
    connect_one(unsafe { lcd.data6.clone_unchecked() }, OutputSignal::LCD_DATA6);
    connect_one(unsafe { lcd.data7.clone_unchecked() }, OutputSignal::LCD_DATA7);
    connect_one(unsafe { lcd.data8.clone_unchecked() }, OutputSignal::LCD_DATA8);
    connect_one(unsafe { lcd.data9.clone_unchecked() }, OutputSignal::LCD_DATA9);
    connect_one(unsafe { lcd.data10.clone_unchecked() }, OutputSignal::LCD_DATA10);
    connect_one(unsafe { lcd.data11.clone_unchecked() }, OutputSignal::LCD_DATA11);
    connect_one(unsafe { lcd.data12.clone_unchecked() }, OutputSignal::LCD_DATA12);
    connect_one(unsafe { lcd.data13.clone_unchecked() }, OutputSignal::LCD_DATA13);
    connect_one(unsafe { lcd.data14.clone_unchecked() }, OutputSignal::LCD_DATA14);
    connect_one(unsafe { lcd.data15.clone_unchecked() }, OutputSignal::LCD_DATA15);
    connect_one(unsafe { lcd.pclk.clone_unchecked() }, OutputSignal::LCD_PCLK);
    connect_one(unsafe { lcd.hsync.clone_unchecked() }, OutputSignal::LCD_H_SYNC);
    connect_one(unsafe { lcd.vsync.clone_unchecked() }, OutputSignal::LCD_V_SYNC);
    connect_one(unsafe { lcd.de.clone_unchecked() }, OutputSignal::LCD_H_ENABLE);
    lcd
}
