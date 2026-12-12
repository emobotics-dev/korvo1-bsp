// SPDX-License-Identifier: MIT OR Apache-2.0
//! RGB scan-out: LVGL DIRECT into two PSRAM frames, swap at vblank.
//!
//! Render thread (prio 1): `timer_handler`, then one vblank. The panel scans at
//! `REFRESH_HZ` (59 Hz); that is the fps clock. Flush only queues the swap.
//!
//! `SCANOUT_PCLK_DIV=5` at build time runs the pixel clock at 32 MHz, past the
//! panel's window, where the scan FIFO underruns: the trigger for checking
//! that a restart after an underrun brings the picture back in place.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(type_alias_impl_trait)]

extern crate alloc;

use alloc::boxed::Box;
use core::{ffi::c_void, ptr::NonNull};

use embassy_executor::Spawner;
use esp_hal::time::Instant;
use esp_radio_rtos_driver::semaphore::{SemaphoreHandle, SemaphoreKind, SemaphorePtr};
use korvo1_bsp::{
    board::{
        self, SCREEN_H, SCREEN_W,
        display::{FRAME_BYTES, FramePair, RgbPanel},
        ppa::{Ppa, Queue},
        ppa_lvgl::{self, Park},
    },
    io::console::{self, Config, SerialResources},
    mem,
};
use oxivgl::{
    anim::{ANIM_REPEAT_INFINITE, Anim, anim_set_arc_value},
    display::Buffers,
    scanout::{ScanOut, set_scan_out, wait_presented},
    view::{RenderConfig, Ui, View},
    widgets::{Align, Arc, Label, Obj, WidgetError},
};
use static_cell::make_static;

esp_bootloader_esp_idf::esp_app_desc!();

/// LVGL refr period (`1000/fps`) must be < one scan (~17 ms at 59 Hz).
const LVGL_CEILING_FPS: u32 = 60;
/// App executor (`set_priority` takes usize). Above render so console stays
/// live.
const PRIO_APP: usize = 3;
/// Native render thread (`task_create` takes u32).
const PRIO_RENDER: u32 = 1;
/// Stack for LVGL + software draw.
const RENDER_STACK: usize = 20 * 1024;

#[unsafe(no_mangle)]
pub extern "C" fn korvo1_lv_assert_handler() {
    panic!("LVGL assertion failed — see the LV_LOG_ERROR line above");
}

/// `ScanOut` over [`RgbPanel`]: present queues a vblank swap; wait takes the
/// ISR semaphore. One vblank per loop is the fps clock (59 Hz).
struct RgbScanOut {
    panel: RgbPanel,
    sem: SemaphorePtr,
}

// SAFETY: panel IRQ state and the semaphore are shared with the ISR.
unsafe impl Sync for RgbScanOut {}
unsafe impl Send for RgbScanOut {}

impl RgbScanOut {
    fn leak(panel: RgbPanel) -> &'static Self {
        let sem = SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 });
        let this = Box::leak(Box::new(Self { panel, sem: sem.leak() }));
        this.panel.set_vblank_hook(vblank_give, core::ptr::from_ref(this).cast_mut().cast());
        this
    }

    /// Whether a presented frame is still on its way to the panel.
    fn panel_pending(&self) -> bool {
        self.panel.present_pending()
    }

    fn handle(&self) -> &SemaphoreHandle {
        // SAFETY: `sem` came from `SemaphoreHandle::leak`.
        unsafe { SemaphoreHandle::ref_from_ptr(&self.sem) }
    }
}

fn vblank_give(ctx: *mut ()) {
    if ctx.is_null() {
        return;
    }
    // SAFETY: `leak` passed this `RgbScanOut` as ctx.
    let d = unsafe { &*ctx.cast::<RgbScanOut>() };
    // The swap has landed by this frame boundary, so the frame LVGL handed
    // over is now on the panel: report it flushed. Doing this here rather than
    // at queue time is what makes LVGL's own wait_for_flushing meaningful when
    // it synchronises the two DIRECT buffers.
    // The display handler retires the pending swap before calling this hook,
    // so the frame LVGL handed over is on the panel by now. No-ops when there
    // was nothing queued.
    oxivgl::scanout::notify_presented();
    d.handle().try_give_from_isr(None);
}

impl ScanOut for RgbScanOut {
    fn present(&self, fb: NonNull<u8>) {
        // The engine may still be writing this frame: ops are left in flight
        // and settle at LVGL's cache sync, which a present does not perform.
        korvo1_bsp::board::ppa_lvgl::settle();
        self.panel.present(fb);
        // A rising count means the pixel clock is outrunning PSRAM: the scan
        // FIFO runs dry mid-frame (black band) and resumes out of phase.
        use core::sync::atomic::{AtomicU32, Ordering};
        static FRAMES: AtomicU32 = AtomicU32::new(0);
        // Start of the current 600-frame window: vblank count, then time.
        static WINDOW_VBLANKS: AtomicU32 = AtomicU32::new(0);
        static WINDOW_US: AtomicU32 = AtomicU32::new(0);
        let n = FRAMES.fetch_add(1, Ordering::Relaxed) + 1;
        if n.is_multiple_of(600) {
            let vblanks = self.panel.vblanks();
            let now = Instant::now().duration_since_epoch().as_micros() as u32;
            let dv = vblanks.wrapping_sub(WINDOW_VBLANKS.swap(vblanks, Ordering::Relaxed));
            let dt = now.wrapping_sub(WINDOW_US.swap(now, Ordering::Relaxed)).max(1);
            // Measured, not computed: stretched pixels would lower it.
            let centi_hz = u64::from(dv) * 100_000_000 / u64::from(dt);
            log::info!(
                "frame {n}: scan underruns={} scan={}.{:02} Hz",
                self.panel.underruns(),
                centi_hz / 100,
                centi_hz % 100
            );
        }
    }

    fn wait_presented(&self) {
        // Wait for the vblank that retires *this* present, not merely the next
        // one: the hook fires every frame boundary, so a stale token would let
        // LVGL start drawing into a buffer still on screen.
        while self.panel.present_pending() {
            let _ = self.handle().take(None);
        }
    }
}

#[derive(Default)]
struct Sweep {
    _arc: Option<Arc<'static>>,
    _label: Option<Label<'static>>,
}

impl View for Sweep {
    fn create(&mut self, container: &Obj<'static>) -> Result<(), WidgetError> {
        let arc = Arc::new(container)?;
        arc.size(200, 200).align(Align::Center, 0, 0);
        arc.set_range_raw(0, 100);
        let mut anim = Anim::new();
        anim.set_var(&arc)
            .set_exec_cb(Some(anim_set_arc_value))
            .set_values(0, 100)
            .set_duration(1000)
            .set_reverse_duration(1000)
            .set_repeat_count(ANIM_REPEAT_INFINITE)
            .start();
        let label = Label::new(container)?;
        label.text("korvo-1 scan-out").align(Align::BottomMid, 0, -8);
        self._arc = Some(arc);
        self._label = Some(label);
        Ok(())
    }
}

/// Run LVGL's benchmark instead of the spinner.
const BENCHMARK: bool = true;

/// The scan-out, so the render loop can tell a queued frame from an idle one.
static SCAN: core::sync::atomic::AtomicPtr<RgbScanOut> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());

/// Longest the render thread sleeps when nothing is changing. Caps how late
/// the screen can react to something that does change.
const MAX_IDLE_MS: u32 = 30;

/// Set by the end callback; the render loop starts the next pass.
static RERUN: core::sync::atomic::AtomicBool = core::sync::atomic::AtomicBool::new(false);

// LVGL's benchmark demo, compiled by `examples/conf/lv_demo_benchmark_tu.c`.
unsafe extern "C" {
    fn lv_demo_benchmark();
    fn lv_demo_benchmark_set_end_cb(cb: Option<extern "C" fn(*mut c_void)>);
    fn lv_layer_top() -> *mut c_void;
    fn lv_obj_clean(obj: *mut c_void);
}

/// LVGL's benchmark result. Field order must match
/// `lv_demo_benchmark_summary_t`; only the trailing averages are read.
#[repr(C)]
struct BenchmarkSummary {
    scenes: *mut c_void,
    total_avg_fps: i32,
    total_avg_cpu: i32,
    total_avg_render_time: i32,
    total_avg_flush_time: i32,
    valid_scene_cnt: i32,
}

/// Report the benchmark's own summary over the console, so a run can be
/// compared without reading it off the glass.
extern "C" fn benchmark_done(summary: *mut c_void) {
    RERUN.store(true, core::sync::atomic::Ordering::Release);
    if summary.is_null() {
        return;
    }
    // SAFETY: LVGL passes a `lv_demo_benchmark_summary_t`.
    let s = unsafe { &*summary.cast::<BenchmarkSummary>() };
    // The struct carries sums; the demo divides by the scene count to display.
    let n = s.valid_scene_cnt.max(1);
    log::info!(
        "BENCHMARK fps={} cpu={}% render={}ms flush={}ms over {} scenes",
        s.total_avg_fps / n,
        s.total_avg_cpu / n,
        s.total_avg_render_time / n,
        s.total_avg_flush_time / n,
        n
    );
}

extern "C" fn render(arg: *mut c_void) {
    // SAFETY: `main` passed a leaked `FramePair`.
    let frames = unsafe { *arg.cast::<FramePair>() };
    let ui =
        make_static!(Ui::init(SCREEN_W.into(), SCREEN_H.into(), Buffers::full(frames.a(), frames.b(), FRAME_BYTES),));
    if BENCHMARK {
        // LVGL's own benchmark: large repaints, images and text, which is what
        // the accelerator has to be judged on. The spinner below repaints
        // almost nothing and flatters any renderer.
        // Do not bind an oxivgl view: it would create and load its own screen,
        // and the benchmark's screen has to be the active one or LVGL renders
        // a blank screen while the benchmark's timers still report numbers.
        // The refresh period comes from LV_DEF_REFR_PERIOD in lv_conf.h.
        // SAFETY: LVGL is initialised and this thread owns it.
        unsafe {
            lv_demo_benchmark_set_end_cb(Some(benchmark_done));
            lv_demo_benchmark();
        }
        log::info!("benchmark running");
    } else {
        let view = make_static!(Sweep::default());
        ui.bind(view, &RenderConfig::default().with_target_fps(LVGL_CEILING_FPS)).expect("view create");
    }
    // Memory-path probe: how fast can the CPU write the framebuffer? LVGL's
    // rendering is dominated by exactly this, and ESP-IDF renders the same
    // scenes twice as fast, so the bus is the first thing to rule out.
    {
        const REPS: u32 = 8;
        let fb = frames.a();
        // SAFETY: exclusive full-screen RGB565 buffer.
        let px = unsafe { core::slice::from_raw_parts_mut(fb.as_ptr().cast::<u32>(), FRAME_BYTES / 4) };

        let t0 = Instant::now();
        for _ in 0..REPS {
            px.fill(0x0210_0210);
        }
        let w_us = t0.elapsed().as_micros().max(1);

        let t1 = Instant::now();
        let mut acc = 0u32;
        for _ in 0..REPS {
            for v in px.iter() {
                acc = acc.wrapping_add(*v);
            }
        }
        let r_us = t1.elapsed().as_micros().max(1);

        // Read-modify-write: what LVGL actually does when it blends.
        let t2 = Instant::now();
        for _ in 0..REPS {
            for v in px.iter_mut() {
                *v = v.wrapping_add(1);
            }
        }
        let rmw_us = t2.elapsed().as_micros().max(1);

        let total = FRAME_BYTES as u64 * REPS as u64;
        log::info!(
            "PSRAM write {} MB/s | read {} MB/s | rmw {} MB/s (acc {})",
            total / w_us,
            total / r_us,
            total / rmw_us,
            acc & 1
        );
    }
    log::info!("Display ready");
    // SAFETY: `main` stored the leaked scan-out before starting this thread.
    let scan = unsafe { &*SCAN.load(core::sync::atomic::Ordering::Acquire) };
    loop {
        // LVGL returns how long until it next has work. While the benchmark
        // runs there is always a frame in flight and the vblank paces this
        // loop, which is why the discarded delay never showed - but on a still
        // screen `wait_presented` returns at once and this would spin a core.
        let idle_ms = ui.timer_handler();
        if scan.panel_pending() {
            wait_presented();
        } else {
            esp_hal::delay::Delay::new().delay_millis(idle_ms.clamp(1, MAX_IDLE_MS));
        }
        // Another pass: repeated runs show variance and let a change be judged
        // without reflashing. Restarting inside the end callback is not safe.
        if RERUN.swap(false, core::sync::atomic::Ordering::AcqRel) {
            // Each pass puts its own title on the top layer, subscribed to the
            // perf monitor; left there, every pass redraws all earlier ones.
            // SAFETY: LVGL is initialised and this thread owns it.
            unsafe {
                lv_obj_clean(lv_layer_top());
                lv_demo_benchmark();
            }
        }
    }
}

/// Completion interrupt: wake whoever is parked on the engine.
fn ppa_give(ctx: *mut ()) {
    if ctx.is_null() {
        return;
    }
    // SAFETY: `main` passed a leaked `SemaphorePtr`.
    let sem = unsafe { SemaphoreHandle::ref_from_ptr(&*ctx.cast::<SemaphorePtr>()) };
    sem.try_give_from_isr(None);
}

/// Park the render thread until the engine reports done.
fn ppa_park(ctx: *mut (), timeout_us: u32) -> bool {
    if ctx.is_null() {
        return false;
    }
    // SAFETY: `main` passed a leaked `SemaphorePtr`.
    let sem = unsafe { SemaphoreHandle::ref_from_ptr(&*ctx.cast::<SemaphorePtr>()) };
    sem.take(Some(timeout_us))
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    let p = board::init();
    let board = board::Board::split(p);
    mem::init_heap(mem::HeapProfile::Lvgl);
    esp_rtos::start(board.system.timer0);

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
    // Which bootloader was flashed decides this, not this build - see
    // `board::flash_fetch_mode`. Reported next to any timing measurement,
    // because nearly all code and every font is fetched over this bus.
    log::info!("flash fetch mode: {}", board::flash_fetch_mode().as_str());

    // The rest of PSRAM goes on the heap: LVGL's draw layers (24 KiB each)
    // do not fit the internal arena alongside everything else.
    let psram = mem::psram_split(board.psram, FramePair::RESERVE).expect("PSRAM holds both framebuffers");
    let frames = FramePair::carve(psram.private).expect("two 800x480 RGB565 framebuffers");

    let panel = RgbPanel::new(board.lcd, frames).expect("RGB panel init");
    if let Some(div) = option_env!("SCANOUT_PCLK_DIV").and_then(|d| d.parse().ok()) {
        panel.set_pclk_div(div);
    }
    let scan = RgbScanOut::leak(panel);
    SCAN.store(core::ptr::from_ref(scan).cast_mut(), core::sync::atomic::Ordering::Release);
    set_scan_out(scan);
    // Hand the engine to LVGL's PPA draw unit before `Ui::init` runs `lv_init`,
    // which is where that unit registers itself and asks for its clients. The
    // draw unit blocks per operation, so give it a real park: the completion
    // interrupt gives this semaphore, and the render thread sleeps on it
    // instead of spinning away the time the engine is working.
    let queue = &*Box::leak(Box::new(Queue::new(Ppa::new())));
    let sem = Box::leak(Box::new(SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 }).leak()));
    queue.engine().set_done_hook(ppa_give, core::ptr::from_mut(sem).cast());
    ppa_lvgl::install(queue, Some(Park { park: ppa_park, ctx: core::ptr::from_mut(sem).cast() }));

    let frames = make_static!(frames);
    esp_rtos::CurrentThreadHandle::get().set_priority(PRIO_APP);
    // SAFETY: `render` never returns; thread is never joined.
    unsafe {
        esp_radio_rtos_driver::task_create(
            "render",
            render,
            core::ptr::from_mut(frames).cast(),
            PRIO_RENDER,
            Some(0),
            RENDER_STACK,
        );
    }

    core::future::pending::<()>().await
}
