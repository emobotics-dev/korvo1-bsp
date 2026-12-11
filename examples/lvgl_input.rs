// SPDX-License-Identifier: MIT OR Apache-2.0
//! Touch + front-panel input into LVGL.
//!
//! Two devices share one screen:
//! - the GT1151 panel drives an LVGL **pointer**, so widgets can be tapped;
//! - the four ADC-ladder buttons drive an LVGL **encoder**, so the same screen
//!   can be driven without touching it.
//!
//! Neither the BSP nor oxivgl performs that mapping: the BSP reports where a
//! press happened, oxivgl takes coordinates and turn deltas, and the few lines
//! that join them live here.
#![no_std]
#![no_main]
#![feature(impl_trait_in_assoc_type)]
#![feature(type_alias_impl_trait)]

extern crate alloc;

use alloc::boxed::Box;
use core::{
    ffi::c_void,
    fmt::Write as _,
    ptr::NonNull,
    sync::atomic::{AtomicU32, Ordering},
};

use embassy_executor::Spawner;
use esp_hal::{delay::Delay, time::Instant};
use esp_radio_rtos_driver::semaphore::{SemaphoreHandle, SemaphoreKind, SemaphorePtr};
use korvo1_bsp::{
    board::{
        self, SCREEN_H, SCREEN_W,
        display::{FRAME_BYTES, FramePair, RgbPanel},
        ppa::{Ppa, Queue},
        ppa_lvgl::{self, Park},
    },
    driver::gt1151,
    io::{
        buttons::{ButtonAction, ButtonEvent, ButtonId, ButtonTiming, Buttons},
        console::{self, Config, SerialResources},
        shared_i2c::SharedI2cBus,
    },
    mem, must_spawn,
};
use oxivgl::{
    display::Buffers,
    group::Group,
    indev::{EncoderIndev, EncoderState, PointerIndev, PointerState},
    scanout::{ScanOut, set_scan_out, wait_presented},
    style::color_make,
    view::{RenderConfig, Ui, View},
    widgets::{Align, Button, Label, Led, Obj, Slider, WidgetError},
};
use static_cell::make_static;

esp_bootloader_esp_idf::esp_app_desc!();

const PRIO_APP: usize = 3;
const PRIO_RENDER: u32 = 1;
const RENDER_STACK: usize = 20 * 1024;
/// How often the render thread reports its duty cycle. Cheap - two clock
/// reads a frame - and it is the number that answers "is the board busy".
const DUTY_REPORT_MS: u64 = 5000;

/// Longest the render thread sleeps when nothing is changing. Caps the
/// latency between an input arriving and the screen reacting.
const MAX_IDLE_MS: u32 = 30;

/// How often the on-screen readouts are refreshed. Ten a second is past what
/// anyone reads off a label, and well under the panel's frame rate.
const UPDATE_PERIOD: esp_hal::time::Duration = esp_hal::time::Duration::from_millis(100);

/// LVGL refr period (`1000/fps`) must stay under one scan (~17 ms at 59 Hz).
const LVGL_CEILING_FPS: u32 = 60;

#[unsafe(no_mangle)]
pub extern "C" fn korvo1_lv_assert_handler() {
    panic!("LVGL assertion failed — see the LV_LOG_ERROR line above");
}

// ---------------------------------------------------------------- input state

/// Latest touch for the LVGL pointer, published by [`touch_task`].
///
/// `'static` because LVGL stores a pointer to it, and lock-free because the
/// producer is an embassy task while the consumer is the render thread.
static TOUCH: PointerState = PointerState::new();

/// Latest front-panel input for the LVGL encoder, published by [`button_task`].
static ENCODER: EncoderState = EncoderState::new();

/// Last touch coordinate for the on-screen readout: `(x << 16) | y`, or
/// [`NO_TOUCH`] while released. Display only — the indev reads [`TOUCH`].
static TOUCH_XY: AtomicU32 = AtomicU32::new(NO_TOUCH);
const NO_TOUCH: u32 = u32::MAX;

/// Last button event for the on-screen readout, as `(id << 8) | kind`.
static LAST_BUTTON: AtomicU32 = AtomicU32::new(NO_BUTTON);
const NO_BUTTON: u32 = u32::MAX;

/// Indicator brightness: dim enough to read as "present but off", and full for
/// a held button.
const LED_DIM: u8 = 40;
const LED_LIT: u8 = 255;

/// The scan-out, so the render loop can tell a queued frame from an idle one.
static SCAN: core::sync::atomic::AtomicPtr<RgbScanOut> = core::sync::atomic::AtomicPtr::new(core::ptr::null_mut());

/// Live ladder conversion and the level it decodes to, for the on-screen
/// indicators: `raw` is what the converter returned, `held` is `id + 1` or 0.
/// On screen rather than only on the console, so the ladder can be judged at
/// the board with nothing attached.
static ADC_RAW: AtomicU32 = AtomicU32::new(0);
static ADC_HELD: AtomicU32 = AtomicU32::new(0);

/// Poll the GT1151 and publish the latest touch.
///
/// The panel's INT line does not reach the ESP32 on this board, so there is
/// nothing to await and the panel must be sampled. 17 ms matches the
/// controller's own ~60 Hz coordinate rate; polling faster only reads frames
/// that are not ready yet.
#[embassy_executor::task]
async fn touch_task(i2c: &'static SharedI2cBus) {
    match gt1151::product_id(i2c).await {
        // A GT1151 answers "1151". Anything else means the panel is absent or
        // wedged, which is otherwise indistinguishable from "nobody is touching
        // it" — worth saying once at boot rather than debugging later.
        Ok(id) => log::info!("GT1151 product id {:?}", core::str::from_utf8(&id).unwrap_or("??")),
        Err(e) => log::warn!("GT1151 not responding: {e:?}"),
    }
    // Bring-up: the envelope of every coordinate seen. A capacitive panel needs
    // no per-unit calibration, but it can be mounted rotated or mirrored, and
    // nothing on the board states its orientation. Sweeping the whole glass
    // once makes that visible: `0..799` by `0..479` means the panel agrees with
    // the framebuffer, a swapped span means the axes are transposed, and a
    // corner that reads high where it should read 0 means an axis is inverted.
    // Only a widening is logged, so the sweep is quiet once the extremes stop
    // moving instead of drowning the console.
    let (mut min_x, mut max_x, mut min_y, mut max_y) = (u16::MAX, 0u16, u16::MAX, 0u16);
    loop {
        match gt1151::read_touch(i2c).await {
            Ok(Some((x, y))) => {
                TOUCH.touch(x, y);
                TOUCH_XY.store((u32::from(x) << 16) | u32::from(y), Ordering::Relaxed);
                if x < min_x || x > max_x || y < min_y || y > max_y {
                    min_x = min_x.min(x);
                    max_x = max_x.max(x);
                    min_y = min_y.min(y);
                    max_y = max_y.max(y);
                    log::info!("TOUCH extent x {min_x}..{max_x} y {min_y}..{max_y} (panel {SCREEN_W}x{SCREEN_H})");
                }
            }
            Ok(None) => {
                TOUCH.release();
                TOUCH_XY.store(NO_TOUCH, Ordering::Relaxed);
            }
            Err(e) => log::warn!("touch read failed: {e:?}"),
        }
        embassy_time::Timer::after(embassy_time::Duration::from_millis(17)).await;
    }
}

/// Map one front-panel press onto the encoder.
///
/// The same shape the M5Stack boards use, matched to this board's labels rather
/// than to their positions: `VOL-`/`VOL+` are the natural decrement/increment
/// pair, so they turn, and `MODE` clicks. A long `MODE` toggles edit mode — the
/// only way *out* of it in a multi-widget group. `SET` carries no encoder
/// meaning and is left to the application.
fn feed_encoder(event: ButtonEvent) {
    match (event.id, event.action) {
        (ButtonId::VolDown, ButtonAction::Short(n)) => ENCODER.turn(-(n as i32)),
        (ButtonId::VolUp, ButtonAction::Short(n)) => ENCODER.turn(n as i32),
        (ButtonId::Mode, ButtonAction::Short(_)) => ENCODER.click(),
        (ButtonId::Mode, ButtonAction::Long) => ENCODER.long_press(),
        _ => {}
    }
}

/// Decode the ADC ladder and feed the encoder.
#[embassy_executor::task]
async fn button_task(mut buttons: Buttons) {
    // Nothing is held at boot, so this is the idle rail: the number that
    // settles whether the converter saturates. `full` is the top of its range —
    // if idle has reached it, 3.3 V is off-scale and SET sits just below the
    // ceiling rather than comfortably under it, which is what would make naive
    // midpoint thresholds decode idle as a stuck SET.
    loop {
        let (event, wait) = buttons.poll().await;
        ADC_RAW.store(u32::from(buttons.sample_raw()), Ordering::Relaxed);
        ADC_HELD.store(buttons.level().map_or(0, |id| id as u32 + 1), Ordering::Relaxed);
        {
            // Log on change, not on a timer: a press is a few hundred
            // milliseconds and a periodic sample can miss it entirely, which
            // makes "nothing happened" indistinguishable from "not sampled".
            use core::sync::atomic::AtomicU32 as A;
            static LAST: A = A::new(u32::MAX);
            let raw = u32::from(buttons.sample_raw());
            let prev = LAST.load(Ordering::Relaxed);
            if prev == u32::MAX || raw.abs_diff(prev) > 40 {
                LAST.store(raw, Ordering::Relaxed);
                log::debug!("BUTTON raw {prev} -> {raw} held={:?}", buttons.level());
            }
        }
        let Some(event) = event else {
            embassy_time::Timer::after(embassy_time::Duration::from_millis(wait)).await;
            continue;
        };
        // The raw code behind the press, so a mislabelled button is obvious:
        // the levels are measured, not derived, and a board that reads
        // differently shows up here rather than as a silently wrong id.
        log::info!("BUTTON {:?} {:?} raw={}", event.id, event.action, buttons.level_raw());
        let kind = match event.action {
            ButtonAction::Short(n) => u32::try_from(n).unwrap_or(u32::MAX),
            ButtonAction::Long => 0,
        };
        LAST_BUTTON.store(((event.id as u32) << 8) | (kind & 0xFF), Ordering::Relaxed);
        feed_encoder(event);
    }
}

// ----------------------------------------------------------------------- view

/// A slider and two buttons in one focus group: tap them, or drive them with
/// `VOL-` / `VOL+` / `MODE`.
#[derive(Default)]
struct InputDemo {
    group: Option<Group>,
    touch_label: Option<Label<'static>>,
    button_label: Option<Label<'static>>,
    adc_label: Option<Label<'static>>,
    leds: Option<[Led<'static>; 4]>,
    /// Last values written to the widgets. LVGL invalidates on every write, so
    /// rewriting an unchanged label repaints its area for nothing - across
    /// three labels and four indicators that is a continuous redraw of the
    /// bottom of the screen, and it costs real frame time.
    shown: Shown,
    _slider: Option<Slider<'static>>,
    _buttons: Option<(Button<'static>, Button<'static>)>,
    _pointer: Option<PointerIndev>,
    _encoder: Option<EncoderIndev>,
}

/// What the indicators currently show, so an unchanged value is not rewritten.
#[derive(Default)]
struct Shown {
    touch: Option<u32>,
    button: Option<u32>,
    adc: Option<u32>,
    held: Option<u32>,
}

impl View for InputDemo {
    fn create(&mut self, container: &Obj<'static>) -> Result<(), WidgetError> {
        let title = Label::new(container)?;
        title.text("korvo-1 input: tap, or VOL-/VOL+/MODE").align(Align::TopMid, 0, 16);

        let slider = Slider::new(container)?;
        slider.size(400, 20).align(Align::Center, 0, -60);

        let left = Button::new(container)?;
        left.size(160, 60).align(Align::Center, -110, 20);
        let left_text = Label::new(&left)?;
        left_text.text("one").align(Align::Center, 0, 0);

        let right = Button::new(container)?;
        right.size(160, 60).align(Align::Center, 110, 20);
        let right_text = Label::new(&right)?;
        right_text.text("two").align(Align::Center, 0, 0);

        // One indicator per front-panel button, in the order they sit on the
        // board, plus the raw ladder reading. Visible at the board, so the
        // buttons can be judged without a console attached.
        let mut leds: [Option<Led<'static>>; 4] = [None, None, None, None];
        for (i, name) in ["SET", "MODE", "VOL-", "VOL+"].iter().enumerate() {
            let x = -240 + (i as i32) * 160;
            let led = Led::new(container)?;
            led.size(24, 24).align(Align::BottomMid, x, -84);
            // An unlit LVGL LED is a dark disc on a dark screen, which reads as
            // "nothing there" rather than "off". Give it a colour and a dim
            // floor so the indicator is legible either way.
            led.set_color(color_make(0x00, 0xff, 0x40));
            led.set_brightness(LED_DIM);
            let caption = Label::new(container)?;
            caption.text(name).align(Align::BottomMid, x, -60);
            leds[i] = Some(led);
        }

        let adc_label = Label::new(container)?;
        adc_label.text("adc: -").align(Align::BottomMid, 0, -110);

        let touch_label = Label::new(container)?;
        touch_label.text("touch: -").align(Align::BottomMid, 0, -44);
        let button_label = Label::new(container)?;
        button_label.text("button: -").align(Align::BottomMid, 0, -16);

        // The encoder navigates this group; the pointer needs no group, since a
        // tap addresses a widget by coordinate.
        let group = Group::new()?;
        group.add_obj(&slider).add_obj(&left).add_obj(&right);
        group.set_default();

        self._pointer = Some(PointerIndev::new(&TOUCH)?);
        let encoder = EncoderIndev::new(&ENCODER)?;
        encoder.set_group(&group);
        self._encoder = Some(encoder);

        self.group = Some(group);
        self.adc_label = Some(adc_label);
        self.leds = Some(leds.map(|l| l.expect("led built")));
        self.touch_label = Some(touch_label);
        self.button_label = Some(button_label);
        self._slider = Some(slider);
        self._buttons = Some((left, right));
        Ok(())
    }

    fn update(&mut self) -> Result<oxivgl::view::NavAction, WidgetError> {
        let mut text = heapless::String::<48>::new();
        let touch_xy = TOUCH_XY.load(Ordering::Relaxed);
        if let Some(label) = &self.touch_label
            && self.shown.touch != Some(touch_xy)
        {
            self.shown.touch = Some(touch_xy);
            match touch_xy {
                NO_TOUCH => {
                    let _ = write!(text, "touch: -");
                }
                xy => {
                    let _ = write!(text, "touch: {}, {}", xy >> 16, xy & 0xFFFF);
                }
            }
            label.text(text.as_str());
        }
        let adc_raw = ADC_RAW.load(Ordering::Relaxed);
        if let Some(label) = &self.adc_label
            && self.shown.adc != Some(adc_raw)
        {
            self.shown.adc = Some(adc_raw);
            let mut text = heapless::String::<32>::new();
            let _ = write!(text, "adc: {adc_raw}");
            label.text(text.as_str());
        }
        let held = ADC_HELD.load(Ordering::Relaxed);
        if let Some(leds) = &self.leds
            && self.shown.held != Some(held)
        {
            self.shown.held = Some(held);
            for (i, led) in leds.iter().enumerate() {
                led.set_brightness(if held == i as u32 + 1 { LED_LIT } else { LED_DIM });
            }
        }
        let last_button = LAST_BUTTON.load(Ordering::Relaxed);
        if let Some(label) = &self.button_label
            && self.shown.button != Some(last_button)
        {
            self.shown.button = Some(last_button);
            let mut text = heapless::String::<48>::new();
            match last_button {
                NO_BUTTON => {
                    let _ = write!(text, "button: -");
                }
                packed => {
                    let id = match packed >> 8 {
                        0 => "SET",
                        1 => "MODE",
                        2 => "VOL-",
                        _ => "VOL+",
                    };
                    match packed & 0xFF {
                        0 => {
                            let _ = write!(text, "button: {id} long");
                        }
                        n => {
                            let _ = write!(text, "button: {id} x{n}");
                        }
                    }
                }
            }
            label.text(text.as_str());
        }
        Ok(oxivgl::view::NavAction::None)
    }

    fn input_group(&self) -> Option<oxivgl::group::GroupRef> {
        self.group.as_ref().map(Group::as_ref)
    }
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
        let n = FRAMES.fetch_add(1, Ordering::Relaxed) + 1;
        if n.is_multiple_of(600) {
            log::info!("frame {n}: scan underruns={}", self.panel.underruns());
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

// ----------------------------------------------------------------- entry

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

extern "C" fn render(arg: *mut c_void) {
    // SAFETY: `main` passed a leaked `FramePair`.
    let frames = unsafe { *arg.cast::<FramePair>() };
    let ui =
        make_static!(Ui::init(SCREEN_W.into(), SCREEN_H.into(), Buffers::full(frames.a(), frames.b(), FRAME_BYTES),));
    let view = make_static!(InputDemo::default());
    // Both indevs are created inside `create`, on this thread: LVGL is
    // single-threaded and an indev may only be registered where it is read.
    ui.bind(view, &RenderConfig::default().with_target_fps(LVGL_CEILING_FPS)).expect("view create");
    log::info!("input demo ready");
    // `bind` only builds the widgets; it is `Ui::run` that would drive
    // `View::update`, and on a timer rather than every frame. This loop
    // replaces `run`, so it has to do both: call the view at all - without it
    // every readout is built once and then frozen - and not call it faster
    // than a reader can see, since each write invalidates its widget and
    // repaints it.
    let mut next_update = Instant::now();
    // SAFETY: `main` stored the leaked scan-out before starting this thread.
    let scan = unsafe { &*SCAN.load(Ordering::Acquire) };
    let (mut work_us, mut idle_us) = (0u64, 0u64);
    let mut window = Instant::now();
    loop {
        if Instant::now() >= next_update {
            next_update += UPDATE_PERIOD;
            if let Err(e) = view.update() {
                log::warn!("view update failed: {e:?}");
            }
        }
        // LVGL says how long until it next has work; that is the only thing
        // that paces this loop when the screen is still.
        let t0 = Instant::now();
        let idle_ms = ui.timer_handler();
        work_us += t0.elapsed().as_micros();
        let t1 = Instant::now();
        if scan.panel_pending() {
            // A frame is on its way to the panel: the vblank that retires it is
            // the wait, and it also paces us to the scan rate.
            wait_presented();
        } else {
            // Nothing was drawn, so `wait_presented` would return at once and
            // this loop would spin at full speed on a screen that is not
            // changing. Sleep until LVGL asks for attention instead.
            Delay::new().delay_millis(idle_ms.clamp(1, MAX_IDLE_MS));
        }
        idle_us += t1.elapsed().as_micros();
        // Duty cycle of this thread: how much of the wall clock it spends in
        // LVGL rather than waiting. The render thread is the only heavy one,
        // so this is the figure that matters for "is the board busy".
        if window.elapsed().as_millis() >= DUTY_REPORT_MS {
            let total = (work_us + idle_us).max(1);
            log::info!("RENDER duty {}% (work {work_us} us, wait {idle_us} us)", work_us * 100 / total);
            work_us = 0;
            idle_us = 0;
            window = Instant::now();
        }
    }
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
    let scan = RgbScanOut::leak(panel);
    SCAN.store(core::ptr::from_ref(scan).cast_mut(), Ordering::Release);
    set_scan_out(scan);

    let queue = &*Box::leak(Box::new(Queue::new(Ppa::new())));
    let sem = Box::leak(Box::new(SemaphoreHandle::new(SemaphoreKind::Counting { max: 1, initial: 0 }).leak()));
    queue.engine().set_done_hook(ppa_give, core::ptr::from_mut(sem).cast());
    ppa_lvgl::install(queue, Some(Park { park: ppa_park, ctx: core::ptr::from_mut(sem).cast() }));

    // Input producers run here, on the app executor, so a blocking I2C or ADC
    // conversion never sits in LVGL's read callback and stall the render loop.
    let i2c: &'static SharedI2cBus = make_static!(SharedI2cBus::new(board.i2c0.into_async()));
    must_spawn!(spawner, touch_task(i2c));
    // Immediate single-press: the multi-tap window would otherwise delay every
    // press by 300 ms, which an encoder must not do.
    must_spawn!(
        spawner,
        button_task(
            board
                .buttons
                .into_buttons_with_timing(ButtonTiming::immediate_single_press())
                .expect("ADC1 for the button ladder")
        )
    );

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
