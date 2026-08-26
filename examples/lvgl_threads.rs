// SPDX-License-Identifier: MIT OR Apache-2.0
//! RGB scan-out: LVGL DIRECT into two PSRAM framebuffers, swap on vblank.
//!
//! Render is a native thread (prio 1), not an app-executor task. That thread
//! hosts the async UI/event loop (`ui_task`) and drives blocking
//! `lv_timer_handler` from executor `on_idle`. No flush thread — the
//! panel already scans the buffer.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(type_alias_impl_trait)]

#[path = "common/mod.rs"]
mod common;

use core::{cell::Cell, ffi::c_void};

use embassy_executor::Spawner;
use embassy_sync::blocking_mutex::{Mutex, raw::CriticalSectionRawMutex};
use korvo1_bsp::{
    board::display::{FRAME_BYTES, FramePair, RgbPanel},
    mem,
};
use oxivgl::{
    anim::{ANIM_REPEAT_INFINITE, Anim, anim_set_arc_value},
    display::Buffers,
    scanout::set_scan_out,
    view::{RenderConfig, Ui, View},
    widgets::{Align, Arc, Label, Obj, WidgetError},
};
use static_cell::make_static;

use crate::common::{
    sched,
    ui::{SCREEN_H, SCREEN_W},
};

korvo1_bsp::app_desc!();

const TARGET_FPS: u32 = 30;

#[unsafe(no_mangle)]
pub extern "C" fn demos_lv_assert_handler() {
    panic!("LVGL assertion failed — see the LV_LOG_ERROR line above");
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

static FRAMES: Mutex<CriticalSectionRawMutex, Cell<Option<FramePair>>> = Mutex::new(Cell::new(None));

extern "C" fn render_thread(_: *mut c_void) {
    let frames = FRAMES.lock(|c| c.get()).expect("main stored frames");
    let ui =
        make_static!(Ui::init(SCREEN_W.into(), SCREEN_H.into(), Buffers::full(frames.a(), frames.b(), FRAME_BYTES)));
    let view = make_static!(Sweep::default());
    ui.bind(view, &RenderConfig::default().with_target_fps(TARGET_FPS)).expect("view create");
    log::info!("Display ready");
    // vblank wait is inside timer_handler. A nested embassy executor that
    // `flags.wait`s after on_idle would freeze anims after the first frame.
    loop {
        let _ = ui.timer_handler();
    }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    common::boot!(spawner, board, Lvgl);

    let psram = mem::psram_map(board.psram);
    let frames = FramePair::carve(psram).expect("two 800x480 RGB565 framebuffers");
    let panel = RgbPanel::new(board.lcd, frames).expect("RGB panel init");
    set_scan_out(common::ui::ScanDriver::leak(panel));
    FRAMES.lock(|c| c.set(Some(frames)));

    sched::raise_app_executor();

    // SAFETY: entry never returns (executor + blocking LVGL tick).
    unsafe {
        sched::spawn("ui-render", render_thread, sched::PRIO_RENDER, sched::RENDER_STACK, sched::RENDER_CORE);
    }

    core::future::pending::<()>().await
}
