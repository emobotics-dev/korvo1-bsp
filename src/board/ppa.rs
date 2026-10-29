// SPDX-License-Identifier: MIT OR Apache-2.0
//! PPA + 2D-DMA compose path. Parallel to LVGL software draw.
//!
//! Does not replace [`super::display::RgbPanel`]: paint here, present there.
//! PPA fill and SRM move pixels through 2D-DMA; LCD_CAM still scans via AXI
//! CH0.

use core::{
    ptr::NonNull,
    sync::atomic::{AtomicPtr, Ordering},
};

use esp_hal::{
    interrupt::{InterruptHandler, Priority, bind_handler},
    peripherals::Interrupt,
};

use crate::board::{
    SCREEN_H, SCREEN_W,
    display::{FRAME_BYTES, cache_invalidate, cache_writeback},
};

/// 2D-DMA peri_sel (same IP as ESP32-P4).
const PERI_PPA_SRM: u8 = 1;
const PERI_PPA_BLEND: u8 = 2;
/// RGB565 → descriptor `pbyte` = 2.0 bytes/pixel.
const PBYTE_RGB565: u32 = 3;
const CM_RGB565: u8 = 2;
/// 8-bit alpha only. LVGL's image path hands the destination in as an A8
/// foreground, so the engine must be told to read it that way.
/// Register encoding for an A8 foreground.
///
/// Not 4 - that is the enum value in IDF's header, remapped like every other
/// mode. Register 4 is the palette mode, so it composites a plausible but
/// wrong colour rather than failing.
const CM_A8: u8 = 6;
const CM_ARGB8888: u8 = 0;

/// Pixel format of a blend's foreground.
///
/// Carries both halves of what the hardware needs: the PPA colour mode and the
/// 2D-DMA descriptor's bytes-per-pixel code. They live in separate peripherals
/// and disagreeing on them walks the fetch off the picture.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Fmt {
    /// Alpha only, 1 byte/px, with the colour supplied by a register rather
    /// than the source - a glyph or mask. This is how text reaches the engine:
    /// the font bitmap gives coverage, `rgb` gives the pen colour.
    A8 { rgb: u16 },
    /// 16-bit colour, no alpha.
    Rgb565,
    /// 32-bit colour with per-pixel alpha.
    Argb8888,
}

impl Fmt {
    const fn cm(self) -> u8 {
        match self {
            Fmt::A8 { .. } => CM_A8,
            Fmt::Rgb565 => CM_RGB565,
            Fmt::Argb8888 => CM_ARGB8888,
        }
    }

    /// Descriptor `pbyte`: 1 = 1 B/px, 3 = 2 B/px, 5 = 4 B/px.
    const fn pbyte(self) -> u32 {
        match self {
            Fmt::A8 { .. } => 1,
            Fmt::Rgb565 => PBYTE_RGB565,
            Fmt::Argb8888 => 5,
        }
    }

    /// Whether the source carries its own alpha channel.
    const fn has_alpha(self) -> bool {
        matches!(self, Fmt::A8 { .. } | Fmt::Argb8888)
    }
}
const BURST_64: u8 = 3;
const MACRO_NONE: u8 = 3;
/// CH0 has CSC/reorder; fill does not need them.
const RX_CH: usize = 1;
/// Interrupt for [`RX_CH`] — keep the two in step.
const RX_IRQ: Interrupt = Interrupt::DMA2D_IN_CH1;
const TX_CH: usize = 1;
/// Blend takes two sources: background on one TX channel, foreground on
/// another. In PPA's naming `blend0` is the background, `blend1` the
/// foreground.
const TX_BG_CH: usize = 1;
const TX_FG_CH: usize = 2;
/// 2D-DMA peri_sel for the two blend source streams.
const PERI_PPA_BLEND_BG: u8 = 2;
const PERI_PPA_BLEND_FG: u8 = 3;
/// IDF `PPA_LL_SRM_DEFAULT_BLOCK_SIZE` — TX dscr-port block for RGB565.
const SRM_PORT_BLK: u16 = 18;
/// IDF SRM RX desc vb/hb: dummy (auto-writeback); 0 raises DESC_ERROR.
const SRM_RX_DUMMY: u16 = 2;

static DONE_HOOK: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
static DONE_CTX: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
static LAST_ERR: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Completed 2D-DMA RX transfers. The RX channel EOF — not the PPA IRQ — is
/// what actually signals a finished fill or blend.
static RX_DONE: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

#[derive(Clone, Copy)]
#[repr(C, align(64))]
struct Dma2dDesc {
    w0: u32,
    w1: u32,
    w2: u32,
    buffer: *mut u8,
    next: *mut Dma2dDesc,
}

// SAFETY: filled on the compose thread, then owned by 2D-DMA until EOF.
static mut TX_DESC: Dma2dDesc =
    Dma2dDesc { w0: 0, w1: 0, w2: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() };
static mut RX_DESC: Dma2dDesc =
    Dma2dDesc { w0: 0, w1: 0, w2: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() };

/// Hardware compose engine (PPA SRM/BLEND + 2D-DMA).
pub struct Ppa {
    _private: (),
}

/// Register capture for a stalled PPA op.
///
/// `srm_status` is the SRM engine's own view (descriptor sampled, scan
/// running); `srm_param_err` says which parameter it rejected. The `tx_*`
/// fields are the 2D-DMA channel feeding PPA, the `rx_*` fields the one
/// writing its output back to memory.
#[derive(Debug, Clone, Copy)]
pub struct Diag {
    pub int_raw: u32,
    pub blend_st: u32,
    pub srm_status: u32,
    pub srm_param_err: u32,
    /// Blend engine config read back: did `blend_en`/`update` latch?
    pub blend_mode: u32,
    pub blend_size: u32,
    pub tx_state: u32,
    pub tx_int_raw: u32,
    pub tx_fifo: u32,
    pub rx_state: u32,
    pub rx_int_raw: u32,
    pub rx_fifo: u32,
    pub rx_conf0: u32,
    /// `in_link_conf`: start/stop command bits actually latched.
    pub rx_link_conf: u32,
    /// Descriptor address the RX channel is currently working on.
    pub rx_dscr: u32,
    pub tx_link_conf: u32,
}

impl Diag {
    /// Log the whole capture at error level, prefixed with `tag`.
    pub fn log(&self, tag: &str) {
        log::error!(
            "{tag} ppa: int_raw={:#x} blend_st={:#x} mode={:#x} size={:#x} srm_status={:#x} srm_err={:#x}",
            self.int_raw,
            self.blend_st,
            self.blend_mode,
            self.blend_size,
            self.srm_status,
            self.srm_param_err
        );
        log::error!(
            "{tag} tx: state={:#x} int={:#x} fifo={:#x} link={:#x}",
            self.tx_state,
            self.tx_int_raw,
            self.tx_fifo,
            self.tx_link_conf
        );
        log::error!(
            "{tag} rx: state={:#x} int={:#x} fifo={:#x} conf0={:#x} link={:#x} dscr={:#x}",
            self.rx_state,
            self.rx_int_raw,
            self.rx_fifo,
            self.rx_conf0,
            self.rx_link_conf,
            self.rx_dscr
        );
    }
}

impl Ppa {
    /// Clock PPA + 2D-DMA, open AXI windows, bind EOF IRQ.
    pub fn new() -> Self {
        enable_clocks();
        init_dma2d();
        enable_irq();
        enable_rx_irq();
        let ppa = unsafe { &*esp32s31::PPA::PTR };
        let dma = unsafe { &*esp32s31::DMA2D::PTR };
        ppa.reg_conf().write(|w| w.clk_en().set_bit());
        ppa.srm_mem_pd().write(|w| w.srm_mem_clk_ena().set_bit().srm_mem_force_pu().set_bit());
        log::info!("PPA DATE={:#x} DMA2D DATE={:#x}", ppa.date().read().bits(), dma.date().read().bits());
        Self { _private: () }
    }

    /// Capture every register that says where a fill or SRM stalled.
    pub fn diag(&self) -> Diag {
        let ppa = unsafe { &*esp32s31::PPA::PTR };
        let dma = unsafe { &*esp32s31::DMA2D::PTR };
        Diag {
            int_raw: ppa.int_raw().read().bits(),
            blend_st: ppa.blend_st().read().bits(),
            srm_status: ppa.srm_status().read().bits(),
            srm_param_err: ppa.srm_param_err_st().read().bits(),
            blend_mode: ppa.blend_trans_mode().read().bits(),
            blend_size: ppa.blend_tx_size().read().bits(),
            tx_state: dma.out_state_ch(TX_CH).read().bits(),
            tx_int_raw: dma.out_int_raw_ch(TX_CH).read().bits(),
            tx_fifo: dma.outfifo_status_ch(TX_CH).read().bits(),
            rx_state: dma.in_state_ch(RX_CH).read().bits(),
            rx_int_raw: dma.in_int_raw_ch(RX_CH).read().bits(),
            rx_fifo: dma.infifo_status_ch(RX_CH).read().bits(),
            rx_conf0: dma.in_conf0_ch(RX_CH).read().bits(),
            rx_link_conf: dma.in_link_conf_ch(RX_CH).read().bits(),
            rx_dscr: dma.in_dscr_ch(RX_CH).read().bits(),
            tx_link_conf: dma.out_link_conf_ch(TX_CH).read().bits(),
        }
    }

    /// ISR-safe `hook(ctx)` on fill/SRM EOF (or param error).
    pub fn set_done_hook(&self, hook: fn(*mut ()), ctx: *mut ()) {
        DONE_CTX.store(ctx, Ordering::Release);
        DONE_HOOK.store(hook as *mut (), Ordering::Release);
    }

    /// Number of RX transfers completed since boot. Compare against a value
    /// sampled before submitting to detect completion without polling.
    pub fn completions(&self) -> u32 {
        RX_DONE.load(Ordering::Acquire)
    }

    /// Last PPA `int_raw` captured on error (0 = last op succeeded).
    pub fn last_err(&self) -> u32 {
        LAST_ERR.load(Ordering::Acquire)
    }

    /// True when RX suc_eof or err_eof is latched.
    pub fn rx_eof(&self) -> bool {
        let dma = unsafe { &*esp32s31::DMA2D::PTR };
        (dma.in_int_raw_ch(RX_CH).read().bits() & 0b0110) != 0
    }

    /// Ack RX done/eof/err (write-1-to-clear).
    pub fn ack_rx(&self) {
        let dma = unsafe { &*esp32s31::DMA2D::PTR };
        let rxint = dma.in_int_raw_ch(RX_CH).read().bits();
        if (rxint & 0b1100) != 0 {
            LAST_ERR.store(rxint, Ordering::Release);
        }
        dma.in_int_clr_ch(RX_CH).write(|w| {
            w.in_done_ch_int_clr().set_bit();
            w.in_suc_eof_ch_int_clr().set_bit();
            w.in_err_eof_ch_int_clr().set_bit();
            w.in_dscr_err_ch_int_clr().set_bit()
        });
    }

    /// Fill `block_w × block_h` at (`x`,`y`) in an `pic_w × pic_h` RGB565
    /// picture.
    pub fn fill(
        &self,
        pic: NonNull<u8>,
        pic_w: u16,
        pic_h: u16,
        x: u16,
        y: u16,
        block_w: u16,
        block_h: u16,
        rgb565: u16,
    ) {
        // SAFETY: compose thread owns RX_DESC; DMA reads it after writeback.
        unsafe {
            fill_desc(&mut *core::ptr::addr_of_mut!(RX_DESC), pic.as_ptr(), pic_w, pic_h, x, y, block_w, block_h);
            cache_writeback(core::ptr::addr_of!(RX_DESC).cast(), 64);
        }
        start_fill(core::ptr::addr_of!(RX_DESC) as u32, block_w, block_h, rgb565);
    }

    /// Scale-rotate-mirror `src` into a block of `dst`. `scale_*` are PPA
    /// `(int, frac/16)` coefficients. `rot` is 0/1/2/3 → 0/90/180/270° CCW.
    pub fn srm(
        &self,
        src: NonNull<u8>,
        src_w: u16,
        src_h: u16,
        dst: NonNull<u8>,
        dst_pic_w: u16,
        dst_pic_h: u16,
        dst_x: u16,
        dst_y: u16,
        dst_w: u16,
        dst_h: u16,
        rot: u8,
        scale_x_int: u8,
        scale_x_frac: u8,
        scale_y_int: u8,
        scale_y_frac: u8,
    ) {
        LAST_ERR.store(0, Ordering::Release);
        let ppa = unsafe { &*esp32s31::PPA::PTR };
        let dma = unsafe { &*esp32s31::DMA2D::PTR };

        ppa.srm_scal_rotate().modify(|_, w| w.scal_rotate_rst().set_bit());
        ppa.srm_scal_rotate().modify(|_, w| w.scal_rotate_rst().clear_bit());
        ppa.srm_color_mode().modify(|_, w| unsafe {
            w.srm_rx_cm().bits(CM_RGB565);
            w.srm_tx_cm().bits(CM_RGB565)
        });
        ppa.srm_scal_rotate().modify(|_, w| unsafe {
            w.srm_scal_x_int().bits(scale_x_int);
            w.srm_scal_x_frag().bits(scale_x_frac);
            w.srm_scal_y_int().bits(scale_y_int);
            w.srm_scal_y_frag().bits(scale_y_frac);
            w.srm_rotate_angle().bits(rot & 3);
            w.srm_mirror_x().clear_bit();
            w.srm_mirror_y().clear_bit()
        });

        let _ = (dst_w, dst_h);
        unsafe {
            fill_desc(&mut *core::ptr::addr_of_mut!(TX_DESC), src.as_ptr(), src_w, src_h, 0, 0, src_w, src_h);
            // IDF ppa_srm: RX vb/hb dummy 2; dest size is scale×rotate, not the
            // desc.
            fill_desc(
                &mut *core::ptr::addr_of_mut!(RX_DESC),
                dst.as_ptr(),
                dst_pic_w,
                dst_pic_h,
                dst_x,
                dst_y,
                SRM_RX_DUMMY,
                SRM_RX_DUMMY,
            );
            cache_writeback(core::ptr::addr_of!(TX_DESC).cast(), 64);
            cache_writeback(core::ptr::addr_of!(RX_DESC).cast(), 64);
            cache_writeback(src.as_ptr(), src_w as usize * src_h as usize * 2);
        }

        reset_tx(dma, TX_CH);
        reset_rx(dma, RX_CH);
        dma.out_conf0_ch(TX_CH).modify(|_, w| w.out_dscr_port_en_ch().set_bit());
        dma.in_conf0_ch(RX_CH).modify(|_, w| w.in_dscr_port_en_ch().set_bit());
        dma.out_dscr_port_blk_ch(TX_CH).write(|w| unsafe {
            w.out_dscr_port_blk_h_ch().bits(SRM_PORT_BLK);
            w.out_dscr_port_blk_v_ch().bits(SRM_PORT_BLK)
        });
        dma.out_peri_sel_ch(TX_CH).write(|w| unsafe { w.out_peri_sel_ch().bits(PERI_PPA_SRM) });
        dma.in_peri_sel_ch(RX_CH).write(|w| unsafe { w.in_peri_sel_ch().bits(PERI_PPA_SRM) });
        dma.out_link_addr_ch(TX_CH).write(|w| unsafe { w.outlink_addr_ch().bits(core::ptr::addr_of!(TX_DESC) as u32) });
        dma.in_link_addr_ch(RX_CH).write(|w| unsafe { w.inlink_addr_ch().bits(core::ptr::addr_of!(RX_DESC) as u32) });
        dma.out_link_conf_ch(TX_CH).modify(|_, w| w.outlink_start_ch().set_bit());
        dma.in_link_conf_ch(RX_CH).modify(|_, w| w.inlink_start_ch().set_bit());

        ppa.srm_scal_rotate().modify(|_, w| w.scal_rotate_start().set_bit());
    }

    /// Drop CPU cache over a picture PPA just wrote.
    pub fn sync_out(&self, pic: NonNull<u8>, bytes: usize) {
        cache_invalidate(pic.as_ptr(), bytes);
    }

    /// Flush a picture the CPU just wrote, before PPA reads it.
    pub fn sync_in(&self, pic: NonNull<u8>, bytes: usize) {
        cache_writeback(pic.as_ptr(), bytes);
    }
}

/// Point the blend engine at `desc` and start it.
///
/// The colour and output size live in PPA registers rather than the
/// descriptor, which is why only fills agreeing on both can share a chain.
/// IDF order: descriptor and DMA first, engine registers last.
fn start_fill(desc: u32, block_w: u16, block_h: u16, rgb565: u16) {
    LAST_ERR.store(0, Ordering::Release);
    let ppa = unsafe { &*esp32s31::PPA::PTR };
    let dma = unsafe { &*esp32s31::DMA2D::PTR };

    ppa.blend_trans_mode().modify(|_, w| w.blend_rst().set_bit());
    ppa.blend_trans_mode().modify(|_, w| w.blend_rst().clear_bit());

    reset_rx(dma, RX_CH);
    dma.in_peri_sel_ch(RX_CH).write(|w| unsafe { w.in_peri_sel_ch().bits(PERI_PPA_BLEND) });
    dma.in_link_addr_ch(RX_CH).write(|w| unsafe { w.inlink_addr_ch().bits(desc) });
    dma.in_link_conf_ch(RX_CH).modify(|_, w| w.inlink_start_ch().set_bit());

    ppa.blend_color_mode().modify(|_, w| unsafe { w.blend_tx_cm().bits(CM_RGB565) });
    ppa.blend_fix_pixel().write(|w| unsafe { w.blend_tx_fix_pixel().bits(rgb565_to_argb8888(rgb565)) });
    ppa.blend_tx_size().write(|w| unsafe {
        w.blend_hb().bits(block_w);
        w.blend_vb().bits(block_h)
    });
    // Latch the mode bits before raising update: folded into one write, the
    // engine samples a configuration still changing and never starts - no
    // error, no interrupt. IDF's `ppa_ll_blend_start` splits them likewise.
    ppa.blend_trans_mode().modify(|_, w| {
        w.blend_bypass().clear_bit();
        w.blend_fix_pixel_fill_en().set_bit();
        w.blend_en().set_bit()
    });
    ppa.blend_trans_mode().modify(|_, w| w.update().set_bit());
}

fn fill_desc(d: &mut Dma2dDesc, buf: *mut u8, pic_w: u16, pic_h: u16, x: u16, y: u16, block_w: u16, block_h: u16) {
    fill_desc_fmt(d, buf, pic_w, pic_h, x, y, block_w, block_h, Fmt::Rgb565);
}

#[allow(clippy::too_many_arguments)]
fn fill_desc_fmt(
    d: &mut Dma2dDesc,
    buf: *mut u8,
    pic_w: u16,
    pic_h: u16,
    x: u16,
    y: u16,
    block_w: u16,
    block_h: u16,
    fmt: Fmt,
) {
    // w0: vb, hb, err=0, dma2d=1, suc_eof=1, owner=DMA
    // IDF fill/blend: SINGLE block (mode=0), dma2d_en, suc_eof, owner=DMA.
    d.w0 = u32::from(block_h) | (u32::from(block_w) << 14) | (1 << 29) | (1 << 30) | (1 << 31);
    d.w1 = u32::from(pic_h) | (u32::from(pic_w) << 14) | (fmt.pbyte() << 28);
    d.w2 = u32::from(y) | (u32::from(x) << 14);
    d.buffer = buf;
    d.next = core::ptr::null_mut();
}

fn enable_clocks() {
    let clkrst = unsafe { &*esp32s31::HP_SYS_CLKRST::PTR };
    clkrst.dma2d_ctrl0().modify(|_, w| w.sys_clk_en().set_bit());
    clkrst.dma2d_ctrl0().modify(|_, w| w.rst_en().set_bit());
    clkrst.dma2d_ctrl0().modify(|_, w| w.rst_en().clear_bit());
    clkrst.dma2d_ctrl0().modify(|_, w| w.force_norst().set_bit());
    clkrst.ppa_ctrl0().modify(|_, w| w.sys_clk_en().set_bit());
    clkrst.ppa_ctrl0().modify(|_, w| w.rst_en().set_bit());
    clkrst.ppa_ctrl0().modify(|_, w| w.rst_en().clear_bit());
    clkrst.ppa_ctrl0().modify(|_, w| w.force_norst().set_bit());
    // Reset 0x06 = shut-down + lp_en. APB DATE still reads; the pixel SRAM is
    // off.
    let hp = unsafe { &*esp32s31::HP_SYS::PTR };
    hp.ppa_mem_lp_ctrl().modify(|_, w| unsafe {
        w.ppa_sprf_mem_force_ctrl().set_bit();
        w.ppa_sprf_mem_lp_en().clear_bit();
        w.ppa_sprf_mem_lp_mode().bits(3)
    });
    hp.dma2d_mem_lp_ctrl().modify(|_, w| unsafe {
        w._2ddma_mem_force_ctrl().set_bit();
        w._2ddma_mem_lp_en().clear_bit();
        w._2ddma_mem_lp_mode().bits(3)
    });
}

fn init_dma2d() {
    let dma = unsafe { &*esp32s31::DMA2D::PTR };
    dma.rst_conf().modify(|_, w| w.axim_rd_rst().set_bit().axim_wr_rst().set_bit());
    dma.rst_conf().modify(|_, w| {
        w.axim_rd_rst().clear_bit();
        w.axim_wr_rst().clear_bit();
        w.clk_en().set_bit()
    });
    dma.intr_mem_start_addr().write(|w| unsafe { w.access_intr_mem_start_addr().bits(0x2F00_0000) });
    dma.intr_mem_end_addr().write(|w| unsafe { w.access_intr_mem_end_addr().bits(0x2F07_FFFF) });
    dma.extr_mem_start_addr().write(|w| unsafe { w.access_extr_mem_start_addr().bits(0x4000_0000) });
    dma.extr_mem_end_addr().write(|w| unsafe { w.access_extr_mem_end_addr().bits(0x53FF_FFFF) });
    dma.in_arb_config().reset();
    dma.out_arb_config().reset();
    // CH0 CSC reset is not “output directly”; disable conversion.
    dma.in_color_convert_ch0().modify(|_, w| unsafe {
        w.in_color_input_sel_ch().bits(7);
        w.in_color_output_sel_ch().bits(1);
        w.in_color_3b_proc_en_ch().clear_bit()
    });
}

fn reset_rx(dma: &esp32s31::dma2d::RegisterBlock, ch: usize) {
    dma.in_conf0_ch(ch).modify(|_, w| w.in_cmd_disable_ch().set_bit());
    dma.in_conf0_ch(ch).modify(|_, w| w.in_rst_ch().set_bit());
    dma.in_conf0_ch(ch).modify(|_, w| w.in_rst_ch().clear_bit());
    dma.in_conf0_ch(ch).write(|w| {
        w.in_cmd_disable_ch().clear_bit();
        w.in_check_owner_ch().clear_bit();
        w.indscr_burst_en_ch().set_bit();
        w.in_page_bound_en_ch().set_bit();
        w.in_dscr_port_en_ch().clear_bit();
        // SAFETY: burst 64 and no-macro-block are valid encodings.
        unsafe {
            w.in_mem_burst_length_ch().bits(BURST_64);
            w.in_macro_block_size_ch().bits(MACRO_NONE)
        }
    });
}

fn reset_tx(dma: &esp32s31::dma2d::RegisterBlock, ch: usize) {
    dma.out_link_conf_ch(ch).modify(|_, w| w.outlink_stop_ch().set_bit());
    dma.out_conf0_ch(ch).modify(|_, w| w.out_cmd_disable_ch().set_bit());
    dma.out_conf0_ch(ch).modify(|_, w| w.out_rst_ch().set_bit());
    dma.out_conf0_ch(ch).modify(|_, w| w.out_rst_ch().clear_bit());
    dma.out_conf0_ch(ch).modify(|_, w| {
        w.out_cmd_disable_ch().clear_bit();
        w.out_check_owner_ch().clear_bit();
        w.out_auto_wrback_ch().clear_bit();
        w.outdscr_burst_en_ch().set_bit();
        w.out_dscr_port_en_ch().clear_bit();
        // SAFETY: burst 64 and no-macro-block are valid encodings.
        unsafe {
            w.out_mem_burst_length_ch().bits(BURST_64);
            w.out_macro_block_size_ch().bits(MACRO_NONE)
        }
    });
}

fn enable_irq() {
    let ppa = unsafe { &*esp32s31::PPA::PTR };
    ppa.int_ena().write(|w| {
        w.srm_eof_int_ena().set_bit();
        w.blend_eof_int_ena().set_bit();
        w.srm_param_cfg_err_int_ena().set_bit();
        w.blend_param_cfg_err_int_ena().set_bit()
    });
    bind_handler(Interrupt::PPA, InterruptHandler::new(ppa_irq, Priority::Priority1));
    esp_hal::interrupt::enable(Interrupt::PPA, Priority::Priority1);
}

/// 2D-DMA RX end-of-frame is the real completion signal for fill and blend:
/// the PPA interrupt stays silent on this chip.
fn enable_rx_irq() {
    let dma = unsafe { &*esp32s31::DMA2D::PTR };
    dma.in_int_ena_ch(RX_CH).write(|w| {
        w.in_suc_eof_ch_int_ena().set_bit();
        w.in_err_eof_ch_int_ena().set_bit();
        w.in_dscr_err_ch_int_ena().set_bit()
    });
    bind_handler(RX_IRQ, InterruptHandler::new(dma2d_rx_irq, Priority::Priority1));
    esp_hal::interrupt::enable(RX_IRQ, Priority::Priority1);
}

extern "C" fn dma2d_rx_irq() {
    let dma = unsafe { &*esp32s31::DMA2D::PTR };
    let raw = dma.in_int_raw_ch(RX_CH).read().bits();
    // err_eof | dscr_err
    if (raw & 0b1100) != 0 {
        LAST_ERR.store(raw, Ordering::Release);
    }
    dma.in_int_clr_ch(RX_CH).write(|w| {
        w.in_done_ch_int_clr().set_bit();
        w.in_suc_eof_ch_int_clr().set_bit();
        w.in_err_eof_ch_int_clr().set_bit();
        w.in_dscr_err_ch_int_clr().set_bit()
    });
    RX_DONE.fetch_add(1, Ordering::AcqRel);
    // Retire this op and start the next before waking any waiter: keeping the
    // engine busy matters more than wake-up latency.
    queue_advance();
    // One wake per drained batch, not per descriptor: the waiter compares its
    // fence anyway, and a counting semaphore would drop the surplus gives.
    if COMPLETED.load(Ordering::Acquire) >= SUBMITTED.load(Ordering::Acquire) {
        signal_done();
    }
}

fn signal_done() {
    let hook = DONE_HOOK.load(Ordering::Acquire);
    if hook.is_null() {
        return;
    }
    let ctx = DONE_CTX.load(Ordering::Acquire);
    // SAFETY: set_done_hook stored `fn(*mut ())`.
    let f: fn(*mut ()) = unsafe { core::mem::transmute(hook) };
    f(ctx);
}

extern "C" fn ppa_irq() {
    let ppa = unsafe { &*esp32s31::PPA::PTR };
    let raw = ppa.int_raw().read().bits();
    if (raw & 0b1100) != 0 {
        LAST_ERR.store(raw, Ordering::Release);
    }
    ppa.int_clr().write(|w| {
        w.srm_eof_int_clr().set_bit();
        w.blend_eof_int_clr().set_bit();
        w.srm_param_cfg_err_int_clr().set_bit();
        w.blend_param_cfg_err_int_clr().set_bit()
    });
    // Fill completion is DMA RX suc_eof. SRM dscr-port often only raises PPA
    // srm_eof.
    if (raw & 0b1111) != 0 {
        signal_done();
    }
}

/// Full-screen RGB565 fill helper.
pub fn fill_screen(ppa: &Ppa, fb: NonNull<u8>, rgb565: u16) {
    ppa.fill(fb, SCREEN_W, SCREEN_H, 0, 0, SCREEN_W, SCREEN_H, rgb565);
}

/// Bytes in one scan framebuffer.
pub const fn frame_bytes() -> usize {
    FRAME_BYTES
}

// ---------------------------------------------------------------------------
// Compose queue
// ---------------------------------------------------------------------------

/// Submit-ring depth. Each slot owns one 2D-DMA descriptor.
pub const QUEUE_DEPTH: usize = 8;

/// An RGB565 picture living in memory 2D-DMA can reach (PSRAM or DRAM).
#[derive(Clone, Copy, Debug)]
pub struct Picture {
    /// 64-byte aligned base address.
    pub base: NonNull<u8>,
    pub w: u16,
    pub h: u16,
}

/// Axis-aligned block inside a [`Picture`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Block {
    pub x: u16,
    pub y: u16,
    pub w: u16,
    pub h: u16,
}

/// A queued compose operation.
///
/// Both variants run on the blend engine, the proven path on this chip. There
/// is no scale/rotate op: SRM stalls, and LVGL's draw unit does not use it
/// either — see `docs/ppa-known-issues.md`.
#[derive(Clone, Copy, Debug)]
pub enum Op {
    /// Paint `block` of `dst` a solid RGB565 colour.
    Fill { dst: Picture, block: Block, color: u16 },
    /// Blend `fg` over `bg` into `dst`.
    ///
    /// The three surfaces are explicit because that is what the engine takes —
    /// `blend0` is the background, `blend1` the foreground, and the 2D-DMA RX
    /// channel writes the result. LVGL's image path relies on that generality:
    /// it passes the source image as the *background* and the destination as an
    /// A8 foreground at alpha 0, which is a copy. All three blocks must agree
    /// in size. RGB565 carries no alpha, so the foreground contributes
    /// `fg_alpha`.
    Blend {
        bg: Picture,
        bg_block: Block,
        fg: Picture,
        fg_block: Block,
        dst: Picture,
        dst_block: Block,
        fg_alpha: u8,
        /// Foreground is 8-bit alpha rather than RGB565.
        fg_fmt: Fmt,
    },
}

impl Op {
    /// Whether `self` and `next` need the same PPA engine registers, and so
    /// may share one hardware descriptor chain.
    ///
    /// The blend engine takes its colour and output size from registers, not
    /// from the descriptor, so only fills that agree on both can chain.
    fn chains_with(&self, next: &Op) -> bool {
        match (self, next) {
            (Op::Fill { block: a, color: ca, .. }, Op::Fill { block: b, color: cb, .. }) => {
                ca == cb && a.w == b.w && a.h == b.h
            }
            // A blend re-points three channels; chaining it would have to keep
            // all three chains in step, which buys nothing for LVGL's one
            // blit per draw task.
            _ => false,
        }
    }
}

/// Completion token returned by [`Queue::submit`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Fence(u32);

/// The queue is full; retry after some op completes.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Full;

static SUBMITTED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);
/// Ops the ring has retired. Distinct from [`RX_DONE`], which counts every RX
/// transfer including those from the single-shot [`Ppa::fill`] path, and which
/// a late interrupt can push past [`SUBMITTED`] after an [`Queue::abort`].
static COMPLETED: core::sync::atomic::AtomicU32 = core::sync::atomic::AtomicU32::new(0);

// SAFETY: written on the submitting thread before the op is published to the
// ISR via SUBMITTED, then read by the ISR only for indices below SUBMITTED.
static mut RING: [Option<Op>; QUEUE_DEPTH] = [None; QUEUE_DEPTH];
/// The descriptors one op needs. A fill uses `rx` alone; a blend uses all
/// three. Each is separately 64-byte aligned so the cache can be flushed per
/// descriptor.
#[derive(Clone, Copy)]
struct DescSet {
    rx: Dma2dDesc,
    bg: Dma2dDesc,
    fg: Dma2dDesc,
}

const EMPTY_DESC: Dma2dDesc =
    Dma2dDesc { w0: 0, w1: 0, w2: 0, buffer: core::ptr::null_mut(), next: core::ptr::null_mut() };
static mut RING_DESC: [DescSet; QUEUE_DEPTH] =
    [DescSet { rx: EMPTY_DESC, bg: EMPTY_DESC, fg: EMPTY_DESC }; QUEUE_DEPTH];

/// Ring of compose operations drained by the 2D-DMA RX interrupt.
///
/// Submitting never blocks. Completion is a monotonic counter the ISR advances,
/// so a caller waits by comparing its [`Fence`] against [`Queue::completed`] —
/// typically parked on a semaphore given from [`Ppa::set_done_hook`].
pub struct Queue {
    ppa: Ppa,
}

impl Queue {
    /// Take ownership of the engine and drive it from a ring.
    pub fn new(ppa: Ppa) -> Self {
        Self { ppa }
    }

    /// The engine underneath, for diagnostics.
    pub fn engine(&self) -> &Ppa {
        &self.ppa
    }

    /// Ops finished since boot.
    pub fn completed(&self) -> u32 {
        COMPLETED.load(Ordering::Acquire)
    }

    /// True once the op behind `fence` has run.
    pub fn is_complete(&self, fence: Fence) -> bool {
        self.completed() > fence.0
    }

    /// Abandon everything in flight and return the ring to idle.
    ///
    /// The engine can stall — see the cold-start entry in
    /// `docs/ppa-srm-stall.md` — and one lost completion would otherwise wedge
    /// the ring forever, because the interrupt that advances it never arrives.
    /// Callers invoke this when a fence misses its deadline; the frame is lost,
    /// the queue is not.
    pub fn abort(&self) {
        let dma = unsafe { &*esp32s31::DMA2D::PTR };
        reset_rx(dma, RX_CH);
        COMPLETED.store(SUBMITTED.load(Ordering::Acquire), Ordering::Release);
    }

    /// Queue one op. Starts the engine if it was idle.
    pub fn submit(&self, op: Op) -> Result<Fence, Full> {
        self.submit_batch(&[op])
    }

    /// Queue a run of ops, chaining the descriptors of adjacent ops that share
    /// PPA registers so the hardware walks them without waking the CPU.
    ///
    /// Returns the fence of the *last* op: awaiting it awaits the whole batch.
    pub fn submit_batch(&self, ops: &[Op]) -> Result<Fence, Full> {
        if ops.is_empty() {
            return Err(Full);
        }
        let done = self.completed();
        let first = SUBMITTED.load(Ordering::Acquire);
        // Saturating: `done` can never exceed `first`, but wrapping here would
        // report the ring permanently full instead of merely busy.
        if first.saturating_sub(done) as usize + ops.len() > QUEUE_DEPTH {
            return Err(Full);
        }

        for (i, op) in ops.iter().enumerate() {
            let slot = ((first as usize) + i) % QUEUE_DEPTH;
            // SAFETY: slot is beyond SUBMITTED, so the ISR cannot be reading
            // it.
            unsafe {
                let ring = &mut *core::ptr::addr_of_mut!(RING);
                ring[slot] = Some(*op);
                let set = &mut (*core::ptr::addr_of_mut!(RING_DESC))[slot];
                write_op_desc(set, op);
                set.rx.next = core::ptr::null_mut();
                if i > 0 && ops[i - 1].chains_with(op) {
                    let prev = ((first as usize) + i - 1) % QUEUE_DEPTH;
                    let this = core::ptr::addr_of_mut!((*core::ptr::addr_of_mut!(RING_DESC))[slot].rx);
                    (*core::ptr::addr_of_mut!(RING_DESC))[prev].rx.next = this;
                    // The predecessor's link changed after its own flush.
                    cache_writeback(core::ptr::addr_of!(RING_DESC[prev].rx).cast(), 64);
                }
                cache_writeback(core::ptr::addr_of!(RING_DESC[slot]).cast(), core::mem::size_of::<DescSet>());
            }
        }

        let idle = first == done;
        SUBMITTED.store(first + ops.len() as u32, Ordering::Release);
        if idle {
            start_slot(first as usize % QUEUE_DEPTH);
        }
        Ok(Fence(first + ops.len() as u32 - 1))
    }
}

/// Expand RGB565 to the ARGB8888 the blend engine's fixed-pixel register wants.
///
/// `blend_fix_pixel` is always ARGB8888 (IDF passes
/// `color_pixel_argb8888_data_t` whatever the output colour mode); the engine
/// converts to `blend_tx_cm` itself. Writing a raw RGB565 here paints the
/// wrong colour — 0xF81F magenta arrives as green.
const fn rgb565_to_argb8888(c: u16) -> u32 {
    let r = ((c >> 11) & 0x1f) as u32;
    let g = ((c >> 5) & 0x3f) as u32;
    let b = (c & 0x1f) as u32;
    // Replicate the high bits downwards so full-scale maps to 0xff, not 0xf8.
    let r = (r << 3) | (r >> 2);
    let g = (g << 2) | (g >> 4);
    let b = (b << 3) | (b >> 2);
    0xff00_0000 | (r << 16) | (g << 8) | b
}

const _: () = assert!(rgb565_to_argb8888(0xF81F) == 0xFFFF_00FF, "magenta");
const _: () = assert!(rgb565_to_argb8888(0xFFFF) == 0xFFFF_FFFF, "white");
const _: () = assert!(rgb565_to_argb8888(0x0000) == 0xFF00_0000, "black");
const _: () = assert!(rgb565_to_argb8888(0x07E0) == 0xFF00_FF00, "green");

/// Start a two-source blend: `fg` over `bg`, result to `rx`.
///
/// Unlike a fill the destination descriptor carries the real block size, and
/// the foreground gets a constant alpha (`blend1` fix-alpha mode) because
/// RGB565 has no alpha channel of its own.
fn start_blend(bg: u32, fg: u32, rx: u32, block_w: u16, block_h: u16, fg_alpha: u8, fg_fmt: Fmt) {
    LAST_ERR.store(0, Ordering::Release);
    let ppa = unsafe { &*esp32s31::PPA::PTR };
    let dma = unsafe { &*esp32s31::DMA2D::PTR };

    ppa.blend_trans_mode().modify(|_, w| w.blend_rst().set_bit());
    ppa.blend_trans_mode().modify(|_, w| w.blend_rst().clear_bit());

    reset_tx(dma, TX_BG_CH);
    reset_tx(dma, TX_FG_CH);
    reset_rx(dma, RX_CH);
    dma.out_peri_sel_ch(TX_BG_CH).write(|w| unsafe { w.out_peri_sel_ch().bits(PERI_PPA_BLEND_BG) });
    dma.out_peri_sel_ch(TX_FG_CH).write(|w| unsafe { w.out_peri_sel_ch().bits(PERI_PPA_BLEND_FG) });
    dma.in_peri_sel_ch(RX_CH).write(|w| unsafe { w.in_peri_sel_ch().bits(PERI_PPA_BLEND) });
    dma.out_link_addr_ch(TX_BG_CH).write(|w| unsafe { w.outlink_addr_ch().bits(bg) });
    dma.out_link_addr_ch(TX_FG_CH).write(|w| unsafe { w.outlink_addr_ch().bits(fg) });
    dma.in_link_addr_ch(RX_CH).write(|w| unsafe { w.inlink_addr_ch().bits(rx) });
    dma.out_link_conf_ch(TX_BG_CH).modify(|_, w| w.outlink_start_ch().set_bit());
    dma.out_link_conf_ch(TX_FG_CH).modify(|_, w| w.outlink_start_ch().set_bit());
    dma.in_link_conf_ch(RX_CH).modify(|_, w| w.inlink_start_ch().set_bit());

    ppa.blend_color_mode().modify(|_, w| unsafe {
        w.blend0_rx_cm().bits(CM_RGB565);
        w.blend1_rx_cm().bits(fg_fmt.cm());
        w.blend_tx_cm().bits(CM_RGB565)
    });
    // An A8 source carries coverage only; the colour comes from here.
    if let Fmt::A8 { rgb } = fg_fmt {
        let argb = rgb565_to_argb8888(rgb);
        ppa.blend_rgb().write(|w| unsafe {
            w.blend1_rx_r().bits(((argb >> 16) & 0xff) as u8);
            w.blend1_rx_g().bits(((argb >> 8) & 0xff) as u8);
            w.blend1_rx_b().bits((argb & 0xff) as u8)
        });
    }
    ppa.blend_fix_alpha().modify(|_, w| unsafe {
        w.blend0_rx_alpha_mod().bits(0);
        w.blend0_rx_alpha_inv().clear_bit();
        // mod 0 takes the source's own alpha; mod 1 substitutes a constant,
        // which is all an RGB565 source can offer.
        w.blend1_rx_alpha_mod().bits(if fg_fmt.has_alpha() { 0 } else { 1 });
        w.blend1_rx_fix_alpha().bits(fg_alpha);
        w.blend1_rx_alpha_inv().clear_bit()
    });
    ppa.blend_tx_size().write(|w| unsafe {
        w.blend_hb().bits(block_w);
        w.blend_vb().bits(block_h)
    });
    ppa.blend_trans_mode().modify(|_, w| {
        w.blend_bypass().clear_bit();
        w.blend_fix_pixel_fill_en().clear_bit();
        w.blend_en().set_bit()
    });
    ppa.blend_trans_mode().modify(|_, w| w.update().set_bit());
}

/// Fill in the 2D-DMA descriptors an op needs.
fn write_op_desc(set: &mut DescSet, op: &Op) {
    match op {
        Op::Fill { dst, block, .. } => {
            fill_desc(&mut set.rx, dst.base.as_ptr(), dst.w, dst.h, block.x, block.y, block.w, block.h);
        }
        Op::Blend { bg, bg_block, fg, fg_block, dst, dst_block, fg_fmt, .. } => {
            fill_desc(&mut set.bg, bg.base.as_ptr(), bg.w, bg.h, bg_block.x, bg_block.y, bg_block.w, bg_block.h);
            fill_desc_fmt(
                &mut set.fg,
                fg.base.as_ptr(),
                fg.w,
                fg.h,
                fg_block.x,
                fg_block.y,
                fg_block.w,
                fg_block.h,
                *fg_fmt,
            );
            let d = dst_block;
            fill_desc(&mut set.rx, dst.base.as_ptr(), dst.w, dst.h, d.x, d.y, d.w, d.h);
        }
    }
}

/// Program the engine for the op in `slot` and start its transfer.
fn start_slot(slot: usize) {
    // SAFETY: the ISR and the submitter agree that slots below SUBMITTED and at
    // or above COMPLETED are owned by the engine.
    let op = unsafe { (*core::ptr::addr_of!(RING))[slot] };
    let Some(op) = op else { return };
    // SAFETY: taking addresses of a slot the engine owns; no read.
    let set = unsafe { core::ptr::addr_of!(RING_DESC[slot]) };
    let rx = unsafe { core::ptr::addr_of!((*set).rx) } as u32;
    match op {
        Op::Fill { block, color, .. } => start_fill(rx, block.w, block.h, color),
        Op::Blend { dst_block, fg_alpha, fg_fmt, .. } => {
            let bg = unsafe { core::ptr::addr_of!((*set).bg) } as u32;
            let fg = unsafe { core::ptr::addr_of!((*set).fg) } as u32;
            start_blend(bg, fg, rx, dst_block.w, dst_block.h, fg_alpha, fg_fmt);
        }
    }
}

/// Advance the ring from the completion interrupt.
fn queue_advance() {
    let submitted = SUBMITTED.load(Ordering::Acquire);
    let done = COMPLETED.load(Ordering::Acquire);
    // An op aborted by the waiter can still report EOF afterwards. Retiring it
    // again would push the ring past what was ever submitted, and every later
    // submission would look like an overflow.
    if done >= submitted {
        return;
    }
    let done = done + 1;
    COMPLETED.store(done, Ordering::Release);
    if done < submitted {
        start_slot(done as usize % QUEUE_DEPTH);
    }
}
