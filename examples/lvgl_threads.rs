// SPDX-License-Identifier: MIT OR Apache-2.0
//! **The LVGL threading pattern** — render below the application, flush above
//! it. Same shape as m5stack-core `examples/lvgl_threads.rs`.
//!
//! 1. `set_flush_sync(SemaphoreFlushSync::leak_thread())`
//! 2. `sched::raise_app_executor`
//! 3. Spawn render + flush on threads, not the shared executor.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(type_alias_impl_trait)]

#[path = "common/mod.rs"]
mod common;

use core::{ffi::c_void, mem::MaybeUninit};

use embassy_executor::Spawner;
use embassy_sync::{blocking_mutex::raw::CriticalSectionRawMutex, channel::Channel};
use embassy_time::{Duration, Timer};
use korvo1_bsp::{
    board::display::{FRAME_BYTES, RgbPanel},
    mem,
};
use oxivgl::{
    display::LvglBuffers,
    flush_pipeline::{SemaphoreFlushSync, flush_frame_buffer, set_flush_sync},
    view::{NavAction, RenderConfig, Ui, View},
    widgets::{Align, Arc, Label, Obj, WidgetError},
};
use static_cell::make_static;

use crate::common::{
    sched,
    ui::{LVGL_BUF_BYTES, SCREEN_H, SCREEN_W},
};

korvo1_bsp::app_desc!();

const TARGET_FPS: u32 = 30;

static DISPLAY: Channel<CriticalSectionRawMutex, common::ui::DisplayDriver, 1> = Channel::new();

#[unsafe(no_mangle)]
pub extern "C" fn demos_lv_assert_handler() {
    panic!("LVGL assertion failed — see the LV_LOG_ERROR line above");
}

#[derive(Default)]
struct Sweep {
    arc: Option<Arc<'static>>,
    label: Option<Label<'static>>,
    value: i32,
    dir: i32,
}

impl View for Sweep {
    fn create(&mut self, container: &Obj<'static>) -> Result<(), WidgetError> {
        let arc = Arc::new(container)?;
        arc.size(200, 200).align(Align::Center, 0, 0);
        arc.set_range_raw(0, 100);
        let label = Label::new(container)?;
        label.text("korvo-1 threaded").align(Align::BottomMid, 0, -8);
        self.arc = Some(arc);
        self.label = Some(label);
        self.dir = 1;
        Ok(())
    }

    fn update(&mut self) -> Result<NavAction, WidgetError> {
        self.value += self.dir * 3;
        if self.value >= 100 {
            self.value = 100;
            self.dir = -1;
        } else if self.value <= 0 {
            self.value = 0;
            self.dir = 1;
        }
        if let Some(arc) = &self.arc {
            arc.set_value_raw(self.value);
        }
        Ok(NavAction::None)
    }
}

#[embassy_executor::task]
async fn app_task() -> ! {
    let mut ticks = 0u32;
    loop {
        Timer::after(Duration::from_millis(10)).await;
        ticks += 1;
        if ticks % 500 == 0 {
            log::info!("app task alive: {ticks} ticks");
        }
    }
}

#[embassy_executor::task]
async fn render_task() -> ! {
    static mut BUFS: LvglBuffers<{ LVGL_BUF_BYTES }> = LvglBuffers::new();
    // SAFETY: touched only here, before this thread takes sole ownership of
    // LVGL for the rest of the program.
    let bufs = unsafe { &mut *core::ptr::addr_of_mut!(BUFS) };

    Ui::init(SCREEN_W.into(), SCREEN_H.into(), bufs)
        .run(Sweep::default(), RenderConfig::default().with_target_fps(TARGET_FPS))
        .await
}

#[embassy_executor::task]
async fn flush_task() -> ! {
    flush_frame_buffer(DISPLAY.receive().await).await
}

extern "C" fn render_thread(_: *mut c_void) {
    let exec = make_static!(esp_rtos::embassy::Executor::new());
    exec.run(|s| s.spawn(render_task().expect("spawn render")));
}

extern "C" fn flush_thread(_: *mut c_void) {
    let exec = make_static!(esp_rtos::embassy::Executor::new());
    exec.run(|s| s.spawn(flush_task().expect("spawn flush")));
}

fn take_framebuffer(psram: &'static mut [MaybeUninit<u8>]) -> &'static mut [u8] {
    assert!(psram.len() >= FRAME_BYTES, "PSRAM too small for 800x480 RGB565 framebuffer");
    let fb = &mut psram[..FRAME_BYTES];
    // Zero the panel so the first DMA scan is black, not uninit PSRAM.
    for b in fb.iter_mut() {
        b.write(0);
    }
    // SAFETY: every byte was just written.
    unsafe { core::slice::from_raw_parts_mut(fb.as_mut_ptr().cast::<u8>(), FRAME_BYTES) }
}

#[esp_rtos::main]
async fn main(spawner: Spawner) {
    common::boot!(spawner, board, Lvgl);

    let psram = mem::psram_map(board.psram);
    let fb = take_framebuffer(psram);
    let panel = RgbPanel::new(board.lcd, fb).expect("RGB panel init");
    DISPLAY.try_send(common::ui::DisplayDriver::new(panel)).ok();

    set_flush_sync(SemaphoreFlushSync::leak_thread());
    sched::raise_app_executor();

    // SAFETY: both entries run an executor and never return.
    unsafe {
        sched::spawn("ui-flush", flush_thread, sched::PRIO_FLUSH, sched::FLUSH_STACK, 0);
        sched::spawn("ui-render", render_thread, sched::PRIO_RENDER, sched::RENDER_STACK, sched::RENDER_CORE);
    }

    spawner.spawn(app_task().expect("spawn app task"));
    core::future::pending::<()>().await
}
