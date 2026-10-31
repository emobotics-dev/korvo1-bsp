// SPDX-License-Identifier: MIT OR Apache-2.0
//! PPA + 2D-DMA compose, parallel to the LVGL `rgb_scanout` path.
//!
//! Same panel (`RgbPanel` + AXI CH0 scan). Paint is PPA fill + SRM through
//! 2D-DMA, not LVGL. A 128² tile is scaled 2× and rotated 90° per frame.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]

extern crate alloc;

use alloc::boxed::Box;
use core::ffi::c_void;

use embassy_executor::Spawner;
use esp_hal::time::Instant;
use esp_radio_rtos_driver::semaphore::{SemaphoreHandle, SemaphoreKind, SemaphorePtr};
use korvo1_bsp::{
    board::{
        self, SCREEN_H, SCREEN_W,
        display::{FRAME_BYTES, FramePair, RgbPanel},
        ppa::{Block, Fence, Fmt, Op, Picture, Ppa, Queue},
    },
    io::console::{self, Config, SerialResources},
    mem,
};
korvo1_bsp::app_desc!();

const PRIO_APP: usize = 3;
const PRIO_RENDER: u32 = 1;
const RENDER_STACK: usize = 8 * 1024;
/// Mid blue, RGB565 (0, 66, 156). The old 0x18C6 "navy" is near-black and only
/// looked bright while the fixed-pixel value was being misread as ARGB8888.
const NAVY: u16 = 0x0213;
const MAGENTA: u16 = 0xF81F;
/// Generous next to a ~1 ms fill; only a stalled engine ever reaches it.
const WAIT_US: u32 = 20_000;
/// Reference bar the CPU writes with the same RGB565 value the PPA fills.
/// If the two bars differ on the panel, the engine's byte order is wrong.
const REF_BAR: Block = Block { x: 20, y: 40, w: BAR_W, h: 80 };
/// Chained bars per frame. Plus the background fill this must fit QUEUE_DEPTH.
const BARS: usize = 6;
/// Source picture for the blend test, painted once by the CPU.
/// The blend source's field colour.
const CYAN: u16 = 0x07FF;
/// 64-byte aligned so the 2D-DMA can fetch it directly.
#[repr(C, align(64))]
struct A8Mask([u8; SRC_W as usize * SRC_H as usize]);

const SRC_W: u16 = 128;
const SRC_H: u16 = 128;
const BAR_W: u16 = 60;
const BAR_H: u16 = 200;
const BAR_GAP: u16 = 40;

struct Compose {
    panel: RgbPanel,
    queue: Queue,
    /// Blend source, carved after the framebuffers.
    src: core::ptr::NonNull<u8>,
    /// ARGB8888 twin of `src`, carrying a per-pixel alpha ramp.
    src_argb: core::ptr::NonNull<u8>,
    /// A8 coverage mask, standing in for a font glyph.
    src_a8: core::ptr::NonNull<u8>,
    frames: FramePair,
    vblank: SemaphorePtr,
    ppa_done: SemaphorePtr,
}

// SAFETY: IRQ atomics + leaked semaphores; compose thread is the only waiter.
unsafe impl Sync for Compose {}
unsafe impl Send for Compose {}

impl Compose {
    fn leak(
        panel: RgbPanel,
        queue: Queue,
        frames: FramePair,
        src: core::ptr::NonNull<u8>,
        src_argb: core::ptr::NonNull<u8>,
        src_a8: core::ptr::NonNull<u8>,
    ) -> &'static Self {
        let vblank = SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 });
        let ppa_done = SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 });
        let this = Box::leak(Box::new(Self {
            panel,
            queue,
            frames,
            src,
            src_argb,
            src_a8,
            vblank: vblank.leak(),
            ppa_done: ppa_done.leak(),
        }));
        this.panel.set_vblank_hook(vblank_give, core::ptr::from_ref(this).cast_mut().cast());
        this.queue.engine().set_done_hook(ppa_give, core::ptr::from_ref(this).cast_mut().cast());
        this
    }

    fn vblank_handle(&self) -> &SemaphoreHandle {
        // SAFETY: `vblank` came from `SemaphoreHandle::leak`.
        unsafe { SemaphoreHandle::ref_from_ptr(&self.vblank) }
    }

    fn ppa_handle(&self) -> &SemaphoreHandle {
        // SAFETY: `ppa_done` came from `SemaphoreHandle::leak`.
        unsafe { SemaphoreHandle::ref_from_ptr(&self.ppa_done) }
    }

    fn wait_vblank(&self) {
        let _ = self.vblank_handle().take(None);
    }

    /// Block until every op up to `fence` has run.
    fn wait_fence(&self, fence: Fence) -> bool {
        while !self.queue.is_complete(fence) {
            if !self.ppa_handle().take(Some(WAIT_US)) {
                self.queue.engine().diag().log("queue stalled");
                self.queue.abort();
                return false;
            }
        }
        true
    }
}

fn vblank_give(ctx: *mut ()) {
    if ctx.is_null() {
        return;
    }
    // SAFETY: `leak` passed this `Compose` as ctx.
    let d = unsafe { &*ctx.cast::<Compose>() };
    d.vblank_handle().try_give_from_isr(None);
}

fn ppa_give(ctx: *mut ()) {
    if ctx.is_null() {
        return;
    }
    // SAFETY: `leak` passed this `Compose` as ctx.
    let d = unsafe { &*ctx.cast::<Compose>() };
    d.ppa_handle().try_give_from_isr(None);
}

/// Paint `block` with the CPU, as a colour-order reference for the PPA fill.
fn cpu_bar(fb: core::ptr::NonNull<u8>, block: Block, rgb565: u16) {
    for row in 0..block.h as usize {
        let start = (block.y as usize + row) * SCREEN_W as usize + block.x as usize;
        // SAFETY: `block` lies inside the 800x480 RGB565 framebuffer.
        let line = unsafe { core::slice::from_raw_parts_mut(fb.as_ptr().cast::<u16>().add(start), block.w as usize) };
        line.fill(rgb565);
    }
}

/// Paint the blend source: a magenta cross on cyan, so a correct blend is
/// obvious and a wrong offset or stride is too.
/// Paint the ARGB8888 source: the same cross over a horizontal alpha ramp,
/// fully transparent on the left and fully opaque on the right.
///
/// The ramp is the whole point. A blend that ignores per-pixel alpha yields a
/// uniform square; one that honours it fades the background through.
/// Paint an A8 coverage mask: the same horizontal ramp, alpha only.
///
/// This is the shape a font glyph has - coverage per pixel, colour supplied
/// separately - so it stands in for text on the engine.
fn paint_src_a8(src: core::ptr::NonNull<u8>) {
    // SAFETY: exclusive SRC_W x SRC_H A8 buffer carved from PSRAM.
    let px = unsafe { core::slice::from_raw_parts_mut(src.as_ptr(), SRC_W as usize * SRC_H as usize) };
    for y in 0..SRC_H as usize {
        for x in 0..SRC_W as usize {
            px[y * SRC_W as usize + x] = (x * 255 / (SRC_W as usize - 1)) as u8;
        }
    }
}

fn paint_src_argb(src: core::ptr::NonNull<u8>) {
    // SAFETY: exclusive SRC_W x SRC_H ARGB8888 buffer carved from PSRAM.
    let px = unsafe { core::slice::from_raw_parts_mut(src.as_ptr().cast::<u32>(), SRC_W as usize * SRC_H as usize) };
    for y in 0..SRC_H as usize {
        for x in 0..SRC_W as usize {
            let cross = x.abs_diff(SRC_W as usize / 2) < 8 || y.abs_diff(SRC_H as usize / 2) < 8;
            let rgb: u32 = if cross { 0x00FF_00FF } else { 0x0000_FFFF };
            let a = (x * 255 / (SRC_W as usize - 1)) as u32;
            px[y * SRC_W as usize + x] = (a << 24) | rgb;
        }
    }
}

fn paint_src(src: core::ptr::NonNull<u8>) {
    // SAFETY: exclusive SRC_W x SRC_H RGB565 buffer carved from PSRAM.
    let px = unsafe { core::slice::from_raw_parts_mut(src.as_ptr().cast::<u16>(), SRC_W as usize * SRC_H as usize) };
    for y in 0..SRC_H as usize {
        for x in 0..SRC_W as usize {
            let cross = x.abs_diff(SRC_W as usize / 2) < 8 || y.abs_diff(SRC_H as usize / 2) < 8;
            px[y * SRC_W as usize + x] = if cross { MAGENTA } else { CYAN };
        }
    }
}

extern "C" fn render(arg: *mut c_void) {
    // SAFETY: `main` passed a leaked `Compose`.
    let c = unsafe { &*arg.cast::<Compose>() };
    log::info!("PPA compose ready");
    // Panel already scans `frames.a`; paint `b` first.
    let mut front = true;
    let mut frame: u32 = 0;
    let mut ok: u32 = 0;
    let mut blend_ok: u32 = 0;
    let mut blend_bad: u32 = 0;
    let mut mark = Instant::now();
    loop {
        let fb = if front { c.frames.a() } else { c.frames.b() };
        front = !front;
        frame += 1;
        let dst = Picture { base: fb, w: SCREEN_W, h: SCREEN_H };

        // Background, then a row of identically sized bars. The bars agree on
        // colour and size, so the queue chains their descriptors and the
        // hardware walks them without waking the CPU between bars.
        let mut ops = [Op::Fill { dst, block: Block { x: 0, y: 0, w: SCREEN_W, h: SCREEN_H }, color: NAVY }; BARS + 1];
        let sweep = (frame % 120) as u16 * 4;
        for (i, op) in ops.iter_mut().enumerate().skip(1) {
            let x = (sweep + (i as u16 - 1) * (BAR_W + BAR_GAP)) % (SCREEN_W - BAR_W);
            *op = Op::Fill { dst, block: Block { x, y: (SCREEN_H - BAR_H) / 2, w: BAR_W, h: BAR_H }, color: MAGENTA };
        }

        match c.queue.submit_batch(&ops) {
            Ok(fence) => {
                if c.wait_fence(fence) {
                    ok += 1;
                }
            }
            Err(_) => log::error!("queue full at frame {frame}"),
        }

        // Blend the source over the background: the one PPA capability LVGL's
        // image path would use, never yet run on this silicon.
        // Alternate the source format: even frames RGB565 with a constant
        // alpha, odd frames ARGB8888 carrying its own per-pixel ramp.
        // Rotate through the three foreground formats the engine supports:
        // RGB565 with a constant alpha, ARGB8888 with its own alpha, and an A8
        // coverage mask with the colour from a register - a glyph.
        let phase = frame % 3;
        let a8 = phase == 2;
        let argb = phase == 1;
        let base = match phase {
            1 => c.src_argb,
            2 => c.src_a8,
            _ => c.src,
        };
        let src = Picture { base, w: SRC_W, h: SRC_H };
        let at = Block { x: 40, y: (SCREEN_H - SRC_H) / 2, w: SRC_W, h: SRC_H };
        let blend = Op::Blend {
            bg: dst,
            bg_block: at,
            fg: src,
            fg_block: Block { x: 0, y: 0, w: SRC_W, h: SRC_H },
            dst,
            dst_block: at,
            fg_alpha: 0xFF,
            fg_fmt: if a8 {
                Fmt::A8 { rgb: MAGENTA }
            } else if argb {
                Fmt::Argb8888
            } else {
                Fmt::Rgb565
            },
        };
        match c.queue.submit(blend) {
            Ok(f) => {
                if !c.wait_fence(f) {
                    blend_bad += 1;
                } else {
                    blend_ok += 1;
                }
            }
            Err(_) => blend_bad += 1,
        }

        // Read the ramp back once, on an ARGB frame: the transparent edge must
        // still be background and the opaque edge the source.
        if (51..=53).contains(&frame) {
            c.queue.engine().sync_out(fb, FRAME_BYTES);
            // SAFETY: `fb` is the SCREEN_W x SCREEN_H RGB565 frame just
            // composed.
            let px = unsafe {
                core::slice::from_raw_parts(fb.as_ptr().cast::<u16>(), SCREEN_W as usize * SCREEN_H as usize)
            };
            // Phase 0 is a constant-alpha blend, so both edges are the source;
            // the ramps must fade from background to source.
            let want = match phase {
                2 => MAGENTA,
                _ => CYAN,
            };
            let row = (at.y + SRC_H / 2 - 20) as usize * SCREEN_W as usize;
            let left = px[row + at.x as usize + 1];
            let right = px[row + (at.x + SRC_W - 2) as usize];
            if phase == 2 {
                // Sample across the block: the mapping from position to
                // coverage says whether the ramp is compressed, repeated or
                // merely scaled.
                let mut prof = [0u16; 9];
                for (i, p) in prof.iter_mut().enumerate() {
                    *p = px[row + at.x as usize + i * (SRC_W as usize - 1) / 8];
                }
                log::info!("a8 profile x=0,16,32..128: {prof:#06x?}");
            }
            log::info!(
                "{} ramp: left={left:#06x} right={right:#06x} (bg {NAVY:#06x}, want right {:#06x}) -> {}",
                match phase {
                    1 => "argb8888",
                    2 => "a8+pen",
                    _ => "rgb565",
                },
                want,
                if right == want && (phase == 0 || left == NAVY) { "ok" } else { "MISMATCH" }
            );
        }

        c.queue.engine().sync_out(fb, FRAME_BYTES);
        cpu_bar(fb, REF_BAR, MAGENTA);
        c.panel.present(fb);
        c.wait_vblank();
        if frame.is_multiple_of(100) {
            let ms = mark.elapsed().as_millis();
            mark = Instant::now();
            log::info!(
                "frame {frame}: fills_ok={ok}/{frame} blend ok={blend_ok} bad={blend_bad} {} fps underruns={}",
                100_000u64.checked_div(ms).unwrap_or(0),
                c.panel.underruns()
            );
        }
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    let board = board::Board::split(p);
    mem::init_heap(mem::HeapProfile::Lvgl);
    esp_rtos::start(board.system.timer0, board.system.swi0);

    let crumb = console::take_panic_breadcrumb();
    let _console = console::install(
        spawner,
        Config {
            serial: Some(SerialResources { uart: board.uart0.uart, tx_pin: board.uart0.tx, rx_pin: board.uart0.rx }),
            filter: "info",
        },
    );
    if let Some(c) = crumb {
        log::warn!("{} @ {} (reason {:#010x})", console::markers::PREV_PANIC, c.location, c.reason);
    }

    let psram = mem::psram_map(board.psram);
    let frames = FramePair::carve(psram).expect("two 800x480 RGB565 framebuffers");

    let panel = RgbPanel::new(board.lcd, frames).expect("RGB panel init");
    let queue = Queue::new(Ppa::new());
    // The blend source lives right after the two framebuffers.
    let src = core::ptr::NonNull::new(frames.b().as_ptr().wrapping_add(FRAME_BYTES)).expect("src after frames");
    paint_src(src);
    // The ARGB8888 source follows the RGB565 one, both after the frames.
    let src_argb = core::ptr::NonNull::new(src.as_ptr().wrapping_add(SRC_W as usize * SRC_H as usize * 2))
        .expect("argb src after src");
    paint_src_argb(src_argb);
    // Own the mask outright rather than carving it out past the framebuffers:
    // a scratch pointer into unclaimed PSRAM read back differently run to run.
    static mut A8_MASK: A8Mask = A8Mask([0; SRC_W as usize * SRC_H as usize]);
    let src_a8 = core::ptr::NonNull::new(core::ptr::addr_of_mut!(A8_MASK).cast::<u8>()).expect("static a8 mask");
    paint_src_a8(src_a8);
    // Both sources are CPU-painted once; flush them before the engine reads.
    queue.engine().sync_in(src, SRC_W as usize * SRC_H as usize * 2);
    queue.engine().sync_in(src_argb, SRC_W as usize * SRC_H as usize * 4);
    queue.engine().sync_in(src_a8, SRC_W as usize * SRC_H as usize);
    let compose = Compose::leak(panel, queue, frames, src, src_argb, src_a8);

    esp_rtos::CurrentThreadHandle::get().set_priority(PRIO_APP);
    // SAFETY: `render` never returns; thread is never joined.
    unsafe {
        esp_radio_rtos_driver::task_create(
            "compose",
            render,
            core::ptr::from_ref(compose).cast_mut().cast(),
            PRIO_RENDER,
            Some(0),
            RENDER_STACK,
        );
    }

    core::future::pending::<()>().await
}
