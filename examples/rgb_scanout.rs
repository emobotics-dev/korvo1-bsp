// SPDX-License-Identifier: MIT OR Apache-2.0
//! RGB scan-out: LVGL DIRECT into two PSRAM frames, swap at vblank.
//!
//! Render thread (prio 1): `timer_handler`, then one vblank. PCLK 18 MHz
//! scans at ~35 Hz; that is the fps clock. Flush only queues the swap.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(type_alias_impl_trait)]

extern crate alloc;

use alloc::boxed::Box;
use core::{ffi::c_void, ptr::NonNull};

use embassy_executor::Spawner;
use esp_radio_rtos_driver::semaphore::{SemaphoreHandle, SemaphoreKind, SemaphorePtr};
use korvo1_bsp::{
    board::{
        self, SCREEN_H, SCREEN_W,
        display::{FRAME_BYTES, FramePair, RgbPanel},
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

korvo1_bsp::app_desc!();

/// LVGL refr period (`1000/fps`) must be < one scan (~28 ms at 18 MHz).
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
/// ISR semaphore. One vblank per loop is the fps clock (~35 Hz).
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
    d.handle().try_give_from_isr(None);
}

impl ScanOut for RgbScanOut {
    fn present(&self, fb: NonNull<u8>) {
        self.panel.present(fb);
    }

    fn wait_presented(&self) {
        let _ = self.handle().take(None);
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

extern "C" fn render(arg: *mut c_void) {
    // SAFETY: `main` passed a leaked `FramePair`.
    let frames = unsafe { *arg.cast::<FramePair>() };
    let ui =
        make_static!(Ui::init(SCREEN_W.into(), SCREEN_H.into(), Buffers::full(frames.a(), frames.b(), FRAME_BYTES),));
    let view = make_static!(Sweep::default());
    ui.bind(view, &RenderConfig::default().with_target_fps(LVGL_CEILING_FPS)).expect("view create");
    log::info!("Display ready");
    loop {
        let _ = ui.timer_handler();
        wait_presented();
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
    set_scan_out(RgbScanOut::leak(panel));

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
