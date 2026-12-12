// SPDX-License-Identifier: MIT OR Apache-2.0
//! 800×480 RGB565 panel on `LCD_CAM` + AXI DMA.
//!
//! esp-hal 1.2 (the fork's `local-1.2`) does not yet expose `LCD_CAM` on
//! ESP32-S31 (`rgb_display` is `not_supported`). This module talks to the PAC
//! (`LCD_CAM`, `AXI_DMA`, `HP_SYS_CLKRST`) until the HAL grows the driver.
//!
//! oxivgl scan-out: LVGL DIRECT into two PSRAM framebuffers;
//! [`RgbPanel::present`] swaps the DMA scan pointer on vblank at
//! [`REFRESH_HZ`].

use core::{
    convert::Infallible,
    mem::MaybeUninit,
    ptr::NonNull,
    sync::atomic::{AtomicPtr, Ordering},
};

use esp_hal::{
    Blocking,
    dma::Channel,
    gpio::{Level, Output, OutputConfig, OutputSignal, interconnect::PeripheralOutput},
    interrupt::{InterruptHandler, Priority, bind_handler},
    peripherals::Interrupt,
};

use crate::board::{SCREEN_H, SCREEN_W, korvo::LcdResources};

/// HAL DMA channel token. `Channel::new` holds `PeripheralGuard` so AXI GDMA
/// stays clocked (`disable_peripherals` gates it at boot).
type LcdDma = Channel<Blocking, esp_hal::peripherals::DMA_AXI_CH0<'static>>;

/// RGB565 framebuffer size in bytes.
pub const FRAME_BYTES: usize = SCREEN_W as usize * SCREEN_H as usize * 2;

/// Two full-screen PSRAM framebuffers. `Copy` so the panel and LVGL can share
/// the same pair without `&'static mut [u8]` or `static mut` pointers.
#[derive(Clone, Copy, Debug)]
pub struct FramePair {
    a: NonNull<u8>,
    b: NonNull<u8>,
}

// SAFETY: two PSRAM addresses; exclusivity is the panel + render thread.
unsafe impl Send for FramePair {}
unsafe impl Sync for FramePair {}

impl FramePair {
    /// Bytes [`carve`](Self::carve) needs from any start address: both
    /// buffers plus the worst-case alignment offset. The `reserve` to hand
    /// `esp32_platform::mem::psram_split`, so the rest of PSRAM stays on the heap.
    pub const RESERVE: usize = FRAME_BYTES * 2 + Self::ALIGN - 1;
    const ALIGN: usize = 64;

    /// Carve two [`FRAME_BYTES`] RGB565 buffers from mapped PSRAM, 64-byte
    /// aligned.
    ///
    /// # Errors
    ///
    /// [`DisplayError::Framebuffer`] when `psram` cannot hold both buffers
    /// after aligning its start, or the carved address is null.
    pub fn carve(psram: &'static mut [MaybeUninit<u8>]) -> Result<Self, DisplayError> {
        let off = psram.as_mut_ptr().align_offset(Self::ALIGN);
        if psram.len() < off + FRAME_BYTES * 2 {
            return Err(DisplayError::Framebuffer);
        }
        let mem = &mut psram[off..off + FRAME_BYTES * 2];
        for b in mem.iter_mut() {
            b.write(0);
        }
        let base = mem.as_mut_ptr().cast::<u8>();
        let a = NonNull::new(base).ok_or(DisplayError::Framebuffer)?;
        let b = NonNull::new(base.wrapping_add(FRAME_BYTES)).ok_or(DisplayError::Framebuffer)?;
        Ok(Self { a, b })
    }

    /// First buffer.
    #[must_use]
    pub fn a(self) -> NonNull<u8> {
        self.a
    }

    /// Second buffer.
    #[must_use]
    pub fn b(self) -> NonNull<u8> {
        self.b
    }
}

/// Timings for SUB3 / ST7262E43, inside the datasheet's window: DCLK
/// 23..27 MHz, Th 808..896, Tv 488..504, Tvw <= 8, Tvbp <= 12, Tvfp >= 4.
///
/// Both totals sit at their maximum, the longest legal frame, which leaves the
/// scan FIFO the most slack on the PSRAM bus the DMA shares with the CPU (32
/// MHz with the older, longer frame measured 29 underruns per 300 frames).
const LCD_CLK_HZ: u32 = 160_000_000;
/// `lcd_clkcnt_n` + 1: 26.67 MHz, the only divider of 160 MHz inside 23..27.
const PCLK_DIV: u32 = 6;
const PCLK_HZ: u32 = LCD_CLK_HZ / PCLK_DIV;
const HSYNC_PULSE: u32 = 8;
const HSYNC_BACK: u32 = 48;
const HSYNC_FRONT: u32 = 40;
const VSYNC_PULSE: u32 = 8;
const VSYNC_BACK: u32 = 12;
const VSYNC_FRONT: u32 = 4;

/// Clocks per line and lines per frame, blanking included.
const H_TOTAL: u32 = HSYNC_PULSE + HSYNC_BACK + SCREEN_W as u32 + HSYNC_FRONT;
const V_TOTAL: u32 = VSYNC_PULSE + VSYNC_BACK + SCREEN_H as u32 + VSYNC_FRONT;
/// Total clocks per frame, blanking included.
const FRAME_CLOCKS: u32 = H_TOTAL * V_TOTAL;
/// Scan-out rate the timings above produce.
pub const REFRESH_HZ: u32 = PCLK_HZ / FRAME_CLOCKS;
const _: () = assert!(REFRESH_HZ == 59, "timings must stay inside the panel's specified window");

/// A timing constant narrowed to an 8-bit register field.
///
/// Only ever called to initialise a `const`, so a value that does not fit stops
/// the build rather than being truncated into the register.
const fn field_u8(v: u32) -> u8 {
    let [b, 0, 0, 0] = v.to_le_bytes() else { panic!("value exceeds its 8-bit register field") };
    b
}

/// [`field_u8`] for a 16-bit field.
const fn field_u16(v: u32) -> u16 {
    let [lo, hi, 0, 0] = v.to_le_bytes() else { panic!("value exceeds its 16-bit register field") };
    u16::from_le_bytes([lo, hi])
}

/// The timings above as the `LCD_CAM` fields take them: each field holds one
/// less than the count it encodes.
const CLKCNT_N: u8 = field_u8(PCLK_DIV - 1);
const HSYNC_WIDTH: u8 = field_u8(HSYNC_PULSE - 1);
const VSYNC_WIDTH: u16 = field_u16(VSYNC_PULSE - 1);
const HB_FRONT: u16 = field_u16(HSYNC_BACK + HSYNC_PULSE - 1);
const VB_FRONT: u16 = field_u16(VSYNC_BACK + VSYNC_PULSE - 1);
const HT_WIDTH: u16 = field_u16(H_TOTAL - 1);
const VT_HEIGHT: u16 = field_u16(V_TOTAL - 1);

/// Bytes per DMA descriptor: two scanlines (fits the 12-bit size field).
const DESC_BYTES: usize = SCREEN_W as usize * 2 * 2;
const DESC_COUNT: usize = FRAME_BYTES / DESC_BYTES;
/// [`DESC_BYTES`] as the descriptor's `size` and `length` fields take it.
const DESC_SIZE_FIELD: u32 = crate::usize_to_u32(DESC_BYTES);
const _: () = assert!(DESC_SIZE_FIELD < 1 << 12, "a descriptor's size must fit its 12-bit field");

/// AXI DMA trigger ID for LCD0 (`SOC_GDMA_TRIG_PERIPH_LCD0`).
const AXI_PERI_LCD0: u8 = 0;

#[derive(Clone, Copy)]
#[repr(C, align(8))]
struct DmaDesc {
    dw0: u32,
    buffer: *mut u8,
    next: *mut DmaDesc,
}

// SAFETY: filled in [`RgbPanel::new`] before DMA starts, then read by AXI DMA.
static mut DESCS0: [DmaDesc; DESC_COUNT] =
    [DmaDesc { dw0: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() }; DESC_COUNT];
static mut DESCS1: [DmaDesc; DESC_COUNT] =
    [DmaDesc { dw0: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() }; DESC_COUNT];

static PENDING: AtomicPtr<u8> = AtomicPtr::new(core::ptr::null_mut());
static CURRENT: AtomicPtr<u8> = AtomicPtr::new(core::ptr::null_mut());
/// The ring the scan engine is currently looping on.
static CURRENT_RING: AtomicPtr<DmaDesc> = AtomicPtr::new(core::ptr::null_mut());
static RING0: AtomicPtr<DmaDesc> = AtomicPtr::new(core::ptr::null_mut());
static RING1: AtomicPtr<DmaDesc> = AtomicPtr::new(core::ptr::null_mut());
static FB0: AtomicPtr<u8> = AtomicPtr::new(core::ptr::null_mut());
static FB1: AtomicPtr<u8> = AtomicPtr::new(core::ptr::null_mut());
/// Scan-out FIFO underruns since boot. A non-zero count means the memory path
/// cannot feed the pixel clock, which walks the image sideways.
static UNDERRUNS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Set by the underrun interrupt, acted on at the next frame boundary.
static NEED_RESTART: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);
/// Scan restarts since boot: how often an underrun's phase shift was undone.
static RESTARTS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Frame boundaries since boot: the scan rate the panel actually receives.
static VBLANKS: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
static VBLANK_HOOK: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
static VBLANK_CTX: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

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

/// Running RGB panel: DMA scans one of two PSRAM framebuffers.
///
/// LVGL DIRECT draws into the back buffer; [`present`] queues a vblank swap.
pub struct RgbPanel {
    _disp: Output<'static>,
    _dma: LcdDma,
}

// SAFETY: DMA/IRQ state lives in the atomics below; the struct is a token.
unsafe impl Send for RgbPanel {}
unsafe impl Sync for RgbPanel {}

impl RgbPanel {
    /// Bring up `LCD_CAM` RGB + AXI DMA looping over the first frame of
    /// `frames`.
    ///
    /// # Errors
    ///
    /// None today: no step of the bring-up can fail, so this always returns
    /// `Ok`.
    pub fn new(lcd: LcdResources, frames: FramePair) -> Result<Self, DisplayError> {
        enable_lcd_clocks();
        let lcd = mux_lcd_pins(lcd);
        // HAL `disable_peripherals` clears `axi_pdma_ctrl0.sys_clk_en`.
        // `Channel::new` takes the guard, pulses reset, then
        // `init_axi_dma_racey` (windows + AXI FSM). PAC writes without the
        // guard leave DATE = 0.
        let dma = Channel::new(lcd.dma);
        // High deselects the SPI panel bus SUB3 does not use; see
        // `LcdResources`.
        let disp = Output::new(lcd.disp, Level::High, OutputConfig::default());
        configure_lcd_cam();

        let p0 = frames.a.as_ptr();
        let p1 = frames.b.as_ptr();
        // SAFETY: exclusive init; rings live for the program; DMA reads them
        // after.
        unsafe {
            let r0 = fill_ring(&mut *core::ptr::addr_of_mut!(DESCS0), p0);
            let r1 = fill_ring(&mut *core::ptr::addr_of_mut!(DESCS1), p1);
            RING0.store(r0, Ordering::Relaxed);
            RING1.store(r1, Ordering::Relaxed);
            FB0.store(p0, Ordering::Relaxed);
            FB1.store(p1, Ordering::Relaxed);
            CURRENT.store(p0, Ordering::Relaxed);
            CURRENT_RING.store(r0, Ordering::Relaxed);
            cache_writeback(p0, FRAME_BYTES);
            cache_writeback(p1, FRAME_BYTES);
            cache_writeback(r0.cast::<u8>(), core::mem::size_of::<[DmaDesc; DESC_COUNT]>());
            cache_writeback(r1.cast::<u8>(), core::mem::size_of::<[DmaDesc; DESC_COUNT]>());
            start_axi_dma(r0);
        }

        // Armed before the stream: the underrun tally and restart live in this
        // interrupt, and the opening frame is the likeliest underrun there is.
        enable_vsync_irq();
        start_lcd();

        Ok(Self { _disp: disp, _dma: dma })
    }

    /// Called from the render thread on the last LVGL flush of a frame.
    pub fn present(&self, fb: NonNull<u8>) {
        cache_writeback(fb.as_ptr(), FRAME_BYTES);
        // Hand the chain over here rather than from the vblank ISR. Re-pointing
        // it takes effect at the next frame boundary either way, so doing it
        // now means the very next vblank *is* the swap and can report the
        // present immediately — deferring the report instead costs a whole
        // frame and halves the rate.
        if fb.as_ptr() != CURRENT.load(Ordering::Acquire) {
            let ring = if fb.as_ptr() == FB1.load(Ordering::Relaxed) {
                RING1.load(Ordering::Relaxed)
            } else {
                RING0.load(Ordering::Relaxed)
            };
            if !ring.is_null() {
                switch_scan(ring);
            }
        }
        PENDING.store(fb.as_ptr(), Ordering::Release);
    }

    /// Whether a presented frame has yet to reach the panel.
    ///
    /// The vblank hook fires every frame boundary, so a token says nothing
    /// about a particular present. Wait while this is true - and not at all
    /// when nothing was presented, which would block until some later frame.
    pub fn present_pending(&self) -> bool {
        !PENDING.load(Ordering::Acquire).is_null()
    }

    /// Retune the pixel clock at runtime, for measuring what the memory path
    /// sustains. `div` is `lcd_clkcnt_n + 1`, so PCLK is `LCD_CLK_HZ / div`.
    ///
    /// Scan-out keeps running across the change; the frame simply gets longer
    /// or shorter. Intended for bring-up measurement, not production use.
    pub fn set_pclk_div(&self, div: u32) {
        let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
        // Saturating first changes nothing: anything above 64 clamps to 64
        // either way, and what is left fits the field with no cast.
        let div = u8::try_from(div).unwrap_or(u8::MAX).clamp(2, 64);
        // SAFETY: `lcd_clkcnt_n` is a plain divider field.
        unsafe {
            lcd.lcd_clock().modify(|_, w| w.lcd_clkcnt_n().bits(div - 1));
            lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
        }
    }

    /// Reset the underrun tally, so a measurement window starts clean.
    pub fn clear_underruns(&self) {
        UNDERRUNS.store(0, Ordering::Relaxed);
    }

    /// Scan-out FIFO underruns since boot. Any growth means the pixel clock
    /// outruns PSRAM, which shows up as the picture drifting sideways.
    pub fn underruns(&self) -> u32 {
        UNDERRUNS.load(Ordering::Relaxed)
    }

    /// Scan restarts since boot, one per underrun the next frame boundary
    /// undid. Without them the picture keeps whatever phase the underrun left.
    pub fn restarts(&self) -> u32 {
        RESTARTS.load(Ordering::Relaxed)
    }

    /// Frame boundaries since boot. Over a timed window this is the measured
    /// scan rate, which [`REFRESH_HZ`] only computes from the configuration.
    pub fn vblanks(&self) -> u32 {
        VBLANKS.load(Ordering::Relaxed)
    }

    /// ISR calls `hook(ctx)` after a queued present is scanned. `hook` must be
    /// ISR-safe (typically an RTOS semaphore give).
    pub fn set_vblank_hook(&self, hook: fn(*mut ()), ctx: *mut ()) {
        VBLANK_CTX.store(ctx, Ordering::Release);
        VBLANK_HOOK.store(hook as *mut (), Ordering::Release);
    }
}

fn fill_ring(descs: &mut [DmaDesc; DESC_COUNT], fb: *mut u8) -> *mut DmaDesc {
    let base = descs.as_mut_ptr();
    for (i, d) in descs.iter_mut().enumerate() {
        let last = i + 1 == DESC_COUNT;
        let suc_eof = u32::from(last);
        d.dw0 = DESC_SIZE_FIELD | (DESC_SIZE_FIELD << 12) | (suc_eof << 30) | (1 << 31);
        d.buffer = fb.wrapping_add(i * DESC_BYTES);
        d.next = if last { base } else { base.wrapping_add(i + 1) };
    }
    base
}

const CACHE_MAP_L1_DCACHE: u32 = 1 << 4;

/// ROM L1 D-cache writeback. AXI DMA reads PSRAM/SRAM, not the CPU cache.
pub(crate) fn cache_writeback(addr: *const u8, size: usize) {
    unsafe extern "C" {
        fn Cache_WriteBack_Addr(map: u32, addr: u32, size: u32);
    }
    // SAFETY: `addr`..`addr+size` is the live framebuffer, sprite, or
    // descriptor.
    unsafe { Cache_WriteBack_Addr(CACHE_MAP_L1_DCACHE, addr as u32, crate::usize_to_u32(size)) };
}

/// Drop CPU copies after PPA/2D-DMA wrote PSRAM (present writeback would
/// otherwise push stale lines over the hardware fill).
pub(crate) fn cache_invalidate(addr: *const u8, size: usize) {
    unsafe extern "C" {
        fn Cache_Invalidate_Addr(map: u32, addr: u32, size: u32);
    }
    // SAFETY: region is a PSRAM buffer the 2D-DMA just wrote.
    unsafe { Cache_Invalidate_Addr(CACHE_MAP_L1_DCACHE, addr as u32, crate::usize_to_u32(size)) };
}

unsafe fn start_axi_dma(ring: *mut DmaDesc) {
    let axi = unsafe { &*esp32s31::AXI_DMA::PTR };
    // HAL `init_axi_dma_racey`: clock the block, reset AXI FSMs, open the
    // SRAM/PSRAM windows. Without the windows DMA cannot fetch descriptors
    // (0x2F00_0000) or PSRAM pixels (0x4000_0000).
    axi.misc_conf().modify(|_, w| {
        w.axim_rst_rd_inter().set_bit();
        w.axim_rst_wr_inter().set_bit()
    });
    axi.misc_conf().modify(|_, w| {
        w.axim_rst_rd_inter().clear_bit();
        w.axim_rst_wr_inter().clear_bit();
        w.clk_en().set_bit()
    });
    axi.intr_mem_start_addr().write(|w| unsafe { w.access_intr_mem_start_addr().bits(0x2F00_0000) });
    axi.intr_mem_end_addr().write(|w| unsafe { w.access_intr_mem_end_addr().bits(0x2F07_FFFF) });
    axi.extr_mem_start_addr().write(|w| unsafe { w.access_extr_mem_start_addr().bits(0x4000_0000) });
    axi.extr_mem_end_addr().write(|w| unsafe { w.access_extr_mem_end_addr().bits(0x53FF_FFFF) });

    unsafe { start_scan(ring) };
}

/// Stop the LCD and reset its timing, its FIFO and the scan channel, and start
/// the channel at `ring`'s first descriptor: ESP-IDF's
/// `lcd_rgb_panel_start_transmission`, which is both the first start and the
/// restart after an underrun. The caller starts the LCD again ([`start_lcd`]):
/// its sync counters and the pixel stream then begin at the same pixel.
///
/// # Safety
///
/// `ring` must be a filled descriptor ring that lives for the program.
unsafe fn start_scan(ring: *mut DmaDesc) {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    let axi = unsafe { &*esp32s31::AXI_DMA::PTR };
    // ESP-IDF's `lcd_ll_stop` and `lcd_ll_reset`: a running LCD keeps its sync
    // counters where the underrun left them, out of step with the new stream.
    lcd.lcd_user().modify(|_, w| w.lcd_start().clear_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_reset().set_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_reset().clear_bit());
    lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().set_bit());
    lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().clear_bit());

    let ch = axi.out_ch(0);
    ch.out_conf0().modify(|_, w| w.out_rst().set_bit());
    ch.out_conf0().modify(|_, w| w.out_rst().clear_bit());
    ch.out_peri_sel().write(|w| unsafe { w.peri_out_sel().bits(AXI_PERI_LCD0) });
    // Looping RGB ring: DMA must keep owner=1. auto_wrback+check_owner
    // clears owner after the first frame, then each line underruns after
    // ~1 pixel (white stripe on the left). Burst 64 matches ESP-IDF
    // `dma_burst_size` on this board.
    ch.out_conf1().modify(|_, w| w.out_check_owner().clear_bit());
    ch.out_conf0().modify(|_, w| unsafe {
        w.out_auto_wrback().clear_bit();
        w.outdscr_burst_en().set_bit();
        w.out_burst_size_sel().bits(3) // 64-byte
    });
    ch.out_link2().write(|w| unsafe { w.outlink_addr().bits(ring as u32) });
    ch.out_link1().modify(|_, w| w.outlink_start().set_bit());
    // ESP-IDF waits for the first bytes to reach the FIFO before starting the
    // LCD.
    esp_hal::delay::Delay::new().delay_micros(1);
}

/// Route the running scan into `ring` at the next frame boundary.
///
/// Stopping and restarting the DMA loses whatever the FIFO had already
/// prefetched, so the pixel stream resumes a few pixels out of phase and the
/// picture walks sideways a little on every present. Re-pointing the chain
/// instead keeps the engine running: the ring being left flows into the new
/// one, which loops on itself until the next present.
fn switch_scan(ring: *mut DmaDesc) {
    let last = |base: *mut DmaDesc| base.wrapping_add(DESC_COUNT - 1);
    // SAFETY: both rings live for the program; the DMA only reads them, and a
    // patch it has already prefetched simply takes effect one frame later.
    unsafe {
        // The target must loop on itself before anything flows into it, and
        // before it is published: the underrun restart scans whatever ring
        // `CURRENT_RING` names, and may preempt this between the two.
        (*last(ring)).next = ring;
        cache_writeback(last(ring).cast(), core::mem::size_of::<DmaDesc>());
    }
    let current = CURRENT_RING.swap(ring, Ordering::AcqRel);
    // SAFETY: as above.
    unsafe {
        if !current.is_null() && current != ring {
            (*last(current)).next = ring;
            cache_writeback(last(current).cast(), core::mem::size_of::<DmaDesc>());
        }
    }
}

fn enable_vsync_irq() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    // Drop whatever the bring-up resets left latched, so the first underrun
    // this counts is a real one and not an echo of `configure_lcd_cam`.
    lcd.lc_dma_int_clr().write(|w| {
        w.lcd_vsync_int_clr().set_bit();
        w.lcd_underrun_int_clr().set_bit()
    });
    lcd.lc_dma_int_ena().modify(|_, w| {
        w.lcd_vsync_int_ena().set_bit();
        w.lcd_underrun_int_ena().set_bit()
    });
    bind_handler(Interrupt::LCD_CAM, InterruptHandler::new(lcd_vsync_irq, Priority::Priority1));
}

extern "C" fn lcd_vsync_irq() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    if lcd.lc_dma_int_raw().read().lcd_underrun_int_raw().bit_is_set() {
        UNDERRUNS.fetch_add(1, Ordering::Relaxed);
        // The bytes the FIFO ran dry of are gone, so the stream is now that
        // many pixels out of step with the sync counters and stays there.
        // Restart the scan at a frame boundary, as ESP-IDF's RGB panel does.
        NEED_RESTART.store(true, Ordering::Relaxed);
        lcd.lc_dma_int_clr().write(|w| w.lcd_underrun_int_clr().set_bit());
    }
    lcd.lc_dma_int_clr().write(|w| w.lcd_vsync_int_clr().set_bit());
    VBLANKS.fetch_add(1, Ordering::Relaxed);

    if NEED_RESTART.swap(false, Ordering::Relaxed) {
        let ring = CURRENT_RING.load(Ordering::Acquire);
        if !ring.is_null() {
            // SAFETY: the rings live for the program, and the scan is between
            // frames.
            unsafe { start_scan(ring) };
            start_lcd();
            RESTARTS.fetch_add(1, Ordering::Relaxed);
        }
    }

    // The hand-over was programmed in `present`, so by this frame boundary the
    // new ring is the one being scanned: retire it and report at full rate.
    let pending = PENDING.swap(core::ptr::null_mut(), Ordering::AcqRel);
    if !pending.is_null() {
        CURRENT.store(pending, Ordering::Release);
    }
    let hook = VBLANK_HOOK.load(Ordering::Acquire);
    if !hook.is_null() {
        let ctx = VBLANK_CTX.load(Ordering::Acquire);
        // SAFETY: set_vblank_hook stored `fn(*mut ())`.
        let f: fn(*mut ()) = unsafe { core::mem::transmute(hook) };
        f(ctx);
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
        clkrst.ref_160m_ctrl0().modify(|_, w| w.clk_en().set_bit());
        clkrst.ref_120m_ctrl0().modify(|_, w| w.clk_en().set_bit());
        clkrst.lcdcam_ctrl0().modify(|_, w| w.force_norst().set_bit());
        clkrst.axi_pdma_ctrl0().modify(|_, w| w.sys_clk_en().set_bit());
        clkrst.axi_pdma_ctrl0().modify(|_, w| w.rst_en().set_bit());
        clkrst.axi_pdma_ctrl0().modify(|_, w| w.rst_en().clear_bit());
        clkrst.axi_pdma_ctrl0().modify(|_, w| w.force_norst().set_bit());
    }
}

fn configure_lcd_cam() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    unsafe {
        // Pulsed, as ESP-IDF's `lcd_ll_reset` and `lcd_ll_fifo_reset` do: these
        // are plain R/W bits here, and left set they hold the block in reset.
        lcd.lcd_user().modify(|_, w| w.lcd_reset().set_bit());
        lcd.lcd_user().modify(|_, w| w.lcd_reset().clear_bit());
        lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().set_bit());
        lcd.lcd_misc().modify(|_, w| w.lcd_afifo_reset().clear_bit());

        // PAC: lcd_clk_sel 0/3 = no clock (reset is 0). CLK160 + /1 → LCD_CLK
        // 160 MHz; PCLK = LCD_CLK / PCLK_DIV. clk_en opens the reg gate.
        lcd.lcd_clock().modify(|_, w| {
            w.clk_en().set_bit();
            w.lcd_clk_sel().bits(2);
            w.lcd_clkm_div_num().bits(1);
            w.lcd_clkm_div_a().bits(0);
            w.lcd_clkm_div_b().bits(0);
            w.lcd_clk_equ_sysclk().clear_bit();
            w.lcd_clkcnt_n().bits(CLKCNT_N);
            w.lcd_ck_idle_edge().clear_bit();
            w.lcd_ck_out_edge().set_bit()
        });

        // Three writes ESP-IDF's RGB bring-up makes are absent on purpose, each
        // measured on the board (2026-10-29) rather than copied:
        // - `lcd_dout_cyclelen` keeps its reset value 1: in RGB mode it does not
        //   stretch pixels — the scan measures REFRESH_HZ with it;
        // - HP_SYS `LCDCAM_MEM_LP_CTRL` resets to 0x06 (`lp_en` set) with `force_ctrl`
        //   clear, i.e. under hardware control, where `lp_en` does not apply;
        // - `lcd_trans_buff_cfg` stays off: no underruns in spec, and at 32 MHz it
        //   changed nothing outside scene-to-scene noise.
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
            w.lcd_bk_en().set_bit();
            w.lcd_vfk_cyclelen().bits(0);
            w.lcd_vbk_cyclelen().bits(0)
        });

        lcd.lcd_rgb_ctrl().modify(|_, w| {
            w.lcd_hsync_width().bits(HSYNC_WIDTH);
            w.lcd_vsync_width().bits(VSYNC_WIDTH);
            w.lcd_hs_blank_en().set_bit();
            w.lcd_hsync_idle_pol().set_bit();
            w.lcd_vsync_idle_pol().set_bit();
            w.lcd_de_idle_pol().clear_bit();
            w.lcd_hsync_position().bits(0)
        });
        lcd.lcd_rgb_blank().modify(|_, w| {
            w.lcd_hb_front().bits(HB_FRONT);
            w.lcd_vb_front().bits(VB_FRONT)
        });
        lcd.lcd_rgb_horizontal().modify(|_, w| {
            w.lcd_ha_width().bits(SCREEN_W - 1);
            w.lcd_ht_width().bits(HT_WIDTH)
        });
        lcd.lcd_rgb_vertical().modify(|_, w| {
            w.lcd_va_height().bits(SCREEN_H - 1);
            w.lcd_vt_height().bits(VT_HEIGHT)
        });

        lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
    }
}

fn start_lcd() {
    let lcd = unsafe { &*esp32s31::LCD_CAM::PTR };
    lcd.lcd_user().modify(|_, w| w.lcd_update().set_bit());
    lcd.lcd_user().modify(|_, w| w.lcd_start().set_bit());
}

/// Mux LCD pads onto their native IOMUX function (F3 `LCD_DATA*` /
/// `LCD_PCLK` / …). HAL `connect_to` selects that AF when the pad table
/// matches; it does not force the GPIO matrix. Called from [`RgbPanel::new`].
pub(crate) fn mux_lcd_pins(lcd: LcdResources) -> LcdResources {
    connect_one(unsafe { lcd.data0.clone_unchecked() }, OutputSignal::LCD_DATA_0);
    connect_one(unsafe { lcd.data1.clone_unchecked() }, OutputSignal::LCD_DATA_1);
    connect_one(unsafe { lcd.data2.clone_unchecked() }, OutputSignal::LCD_DATA_2);
    connect_one(unsafe { lcd.data3.clone_unchecked() }, OutputSignal::LCD_DATA_3);
    connect_one(unsafe { lcd.data4.clone_unchecked() }, OutputSignal::LCD_DATA_4);
    connect_one(unsafe { lcd.data5.clone_unchecked() }, OutputSignal::LCD_DATA_5);
    connect_one(unsafe { lcd.data6.clone_unchecked() }, OutputSignal::LCD_DATA_6);
    connect_one(unsafe { lcd.data7.clone_unchecked() }, OutputSignal::LCD_DATA_7);
    connect_one(unsafe { lcd.data8.clone_unchecked() }, OutputSignal::LCD_DATA_8);
    connect_one(unsafe { lcd.data9.clone_unchecked() }, OutputSignal::LCD_DATA_9);
    connect_one(unsafe { lcd.data10.clone_unchecked() }, OutputSignal::LCD_DATA_10);
    connect_one(unsafe { lcd.data11.clone_unchecked() }, OutputSignal::LCD_DATA_11);
    connect_one(unsafe { lcd.data12.clone_unchecked() }, OutputSignal::LCD_DATA_12);
    connect_one(unsafe { lcd.data13.clone_unchecked() }, OutputSignal::LCD_DATA_13);
    connect_one(unsafe { lcd.data14.clone_unchecked() }, OutputSignal::LCD_DATA_14);
    connect_one(unsafe { lcd.data15.clone_unchecked() }, OutputSignal::LCD_DATA_15);
    connect_one(unsafe { lcd.pclk.clone_unchecked() }, OutputSignal::LCD_PCLK);
    connect_one(unsafe { lcd.hsync.clone_unchecked() }, OutputSignal::LCD_H_SYNC);
    connect_one(unsafe { lcd.vsync.clone_unchecked() }, OutputSignal::LCD_V_SYNC);
    connect_one(unsafe { lcd.de.clone_unchecked() }, OutputSignal::LCD_H_ENABLE);
    lcd
}
