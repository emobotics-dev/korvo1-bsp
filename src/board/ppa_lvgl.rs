// SPDX-License-Identifier: MIT OR Apache-2.0
//! ESP-IDF PPA client API, implemented over [`super::ppa::Queue`].
//!
//! LVGL ships a PPA draw unit (`src/draw/espressif/ppa`) written against
//! ESP-IDF's `driver/ppa.h`. This crate is esp-hal, so rather than porting that
//! unit we supply the handful of symbols it calls and let it drive our queue
//! unchanged. The matching C declarations live in `examples/conf/driver/ppa.h`;
//! the two only have to agree with each other, not with ESP-IDF.
//!
//! Only `ppa_do_fill` is implemented. LVGL's image path asks for a blend with
//! an A8 foreground whose behaviour is not yet verified on this chip, so
//! `LV_USE_PPA_IMG` stays 0 and images keep taking the software path.

use core::{
    ffi::c_void,
    ptr::NonNull,
    sync::atomic::{AtomicPtr, Ordering},
};

use super::{
    display::{cache_invalidate, cache_writeback},
    ppa::{Block, Fence, Fmt, Op, Picture, QUEUE_DEPTH, Queue},
};

/// `esp_err_t` values the draw unit checks.
const ESP_OK: i32 = 0;
const ESP_ERR_INVALID_ARG: i32 = 0x102;
const ESP_ERR_INVALID_STATE: i32 = 0x103;
const ESP_ERR_NOT_SUPPORTED: i32 = 0x106;

/// `ESP_CACHE_MSYNC_FLAG_DIR_C2M` — writeback before DMA reads.
const MSYNC_C2M: i32 = 1 << 0;

/// L1 data cache line. Cache maintenance rounds out to this.
const CACHE_LINE: usize = 64;

/// PPA's RGB565 colour-mode encoding, as declared in the shim header.
const FILL_CM_RGB565: u32 = 2;

/// Smallest fill worth handing to the engine, in pixels — and it must span
/// whole rows (see [`worth_accelerating`]).
///
/// Cache maintenance covers every row a fill touches, not its area: the
/// destination rows are written back before the engine writes them and
/// invalidated afterwards. A 66x150 rectangle therefore costs 240 KB of cache
/// work to place 20 KB of pixels, and measured 22% CPU against 19% for letting
/// the CPU do it. Only a fill spanning whole rows has no amplification.
const MIN_ACCELERATED_PX: u32 = 4 * 1024;

/// Whether the engine can beat the CPU for this fill.
///
/// Full-width, because partial-width fills pay cache maintenance over rows far
/// wider than the pixels they place; and large, because the engine costs a
/// descriptor, a register program and an interrupt per operation.
fn worth_accelerating(cfg: &FillConfig) -> bool {
    cfg.fill_block_w * cfg.fill_block_h >= MIN_ACCELERATED_PX
}

/// The queue every exported entry point drives. Installed once at start-up.
static QUEUE: AtomicPtr<Queue> = AtomicPtr::new(core::ptr::null_mut());
/// Optional blocking park, supplied by the application.
static PARK_FN: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());
static PARK_CTX: AtomicPtr<()> = AtomicPtr::new(core::ptr::null_mut());

/// How the caller sleeps while the engine works.
///
/// The BSP owns no RTOS, so the application supplies one: `park` blocks until
/// the engine's done hook fires or the timeout elapses, returning false on
/// timeout. Without it the wait spins, costing the render thread exactly the
/// time the engine is busy — which is why offloading first measured slower
/// than drawing on the CPU.
#[derive(Clone, Copy)]
pub struct Park {
    pub park: fn(*mut (), u32) -> bool,
    pub ctx: *mut (),
}

/// Hand the engine to LVGL's draw unit.
///
/// Call before `lv_init`, which is where `lv_draw_ppa_init` registers the unit
/// and asks for its clients. `queue` must outlive LVGL — leak it.
/// Wait for anything the engine still has in flight.
///
/// Ops normally settle at LVGL's cache sync. Presenting is the other way out,
/// and must never hand the panel a frame the engine is still writing.
pub fn settle() {
    if let Some(q) = queue() {
        drain(q);
    }
}

pub fn install(queue: &'static Queue, park: Option<Park>) {
    if let Some(p) = park {
        PARK_CTX.store(p.ctx, Ordering::Release);
        PARK_FN.store(p.park as *mut (), Ordering::Release);
    }
    QUEUE.store(core::ptr::from_ref(queue).cast_mut(), Ordering::Release);
}

fn park_fn() -> Option<Park> {
    let f = PARK_FN.load(Ordering::Acquire);
    if f.is_null() {
        return None;
    }
    // SAFETY: `install` stored a `fn(*mut (), u32) -> bool`.
    let park: fn(*mut (), u32) -> bool = unsafe { core::mem::transmute(f) };
    Some(Park { park, ctx: PARK_CTX.load(Ordering::Acquire) })
}

fn queue() -> Option<&'static Queue> {
    // SAFETY: `install` stores a `&'static Queue`.
    unsafe { QUEUE.load(Ordering::Acquire).as_ref() }
}

/// Spin until `fence` retires.
///
/// LVGL asks for `PPA_TRANS_MODE_BLOCKING` and calls from the render thread,
/// which has nothing else to do meanwhile. A full-screen fill takes well under
/// a millisecond; the bound only exists so a stalled engine cannot hang the UI.
/// The last op submitted but not yet waited for.
///
/// A wait per op costs a DMA start and an interrupt, which one glyph does not
/// repay. LVGL invalidates once per task, so the fence settles there instead
/// and a label's glyphs share a single wait.
///
/// LVGL draw thread only: tasks are dispatched one at a time, and every path
/// that reads the buffer or falls back to the CPU settles it first.
static mut PENDING: Option<Fence> = None;

/// Settle anything in flight. Returns false if it did not complete.
fn drain(q: &Queue) -> bool {
    // SAFETY: LVGL draw thread only; see `PENDING`.
    let pending = unsafe { (*core::ptr::addr_of_mut!(PENDING)).take() };
    match pending {
        Some(fence) => wait(q, fence),
        None => true,
    }
}

/// Submit without waiting, settling first if the ring is full.
fn submit_deferred(q: &Queue, op: Op) -> bool {
    let fence = if let Ok(f) = q.submit(op) {
        f
    } else {
        // The ring being full is ordinary; failing to empty it is not, and
        // a silent fall back to the CPU is how that stayed hidden before.
        if !drain(q) {
            log::warn!("ppa: ring would not drain, falling back");
            return false;
        }
        let Ok(f) = q.submit(op) else {
            log::warn!("ppa: ring still full after drain, falling back");
            return false;
        };
        f
    };
    // SAFETY: LVGL draw thread only; see `PENDING`.
    unsafe { PENDING = Some(fence) };
    true
}

fn wait(q: &Queue, fence: Fence) -> bool {
    /// Generous next to a fill; only a stalled engine reaches it.
    const TIMEOUT_US: u32 = 20_000;
    /// Bound on wake-ups before giving up.
    ///
    /// Sized for the whole ring, not one operation. Ops are left in flight, so
    /// a fence may sit behind up to `QUEUE_DEPTH` of them and each can produce
    /// its own wake; a bound of a few tokens ran out first and reported a
    /// stall that was really a queue still working.
    const WAKES: u32 = crate::usize_to_u32(QUEUE_DEPTH) + 4;

    if q.is_complete(fence) {
        return true;
    }
    if let Some(p) = park_fn() {
        for _ in 0..WAKES {
            if !(p.park)(p.ctx, TIMEOUT_US) {
                break;
            }
            if q.is_complete(fence) {
                return true;
            }
        }
    } else {
        // No park installed: spin, two orders of magnitude beyond a
        // full-screen fill.
        for _ in 0..5_000_000u32 {
            if q.is_complete(fence) {
                return true;
            }
            core::hint::spin_loop();
        }
    }
    if q.is_complete(fence) {
        return true;
    }
    q.abort();
    false
}

/// Paint the rectangle with the CPU.
///
/// This replaces LVGL's own software fill — its draw unit has already claimed
/// the task — so it has to be at least as quick, or enabling the accelerator
/// makes the display slower. Pixels go out two at a time as `u32`, and a fill
/// spanning whole rows is one contiguous run rather than a loop per row.
///
/// SAFETY: `base` is the destination picture and the block described by `cfg`
/// lies inside it.
unsafe fn cpu_fill(base: NonNull<u8>, cfg: &FillConfig) {
    let rgb = argb8888_to_rgb565(cfg.fill_argb_color);
    let pair = u32::from(rgb) | (u32::from(rgb) << 16);
    let pic_w = cfg.out.pic_w as usize;
    let (x, y) = (cfg.out.block_offset_x as usize, cfg.out.block_offset_y as usize);
    let (w, h) = (cfg.fill_block_w as usize, cfg.fill_block_h as usize);

    // Full-width: the rows are contiguous, so treat them as one run.
    let (rows, run) = if w == pic_w { (1, w * h) } else { (h, w) };

    for row in 0..rows {
        let start = (y + row) * pic_w + x;
        // SAFETY: the run stays inside the picture.
        #[expect(
            clippy::cast_ptr_alignment,
            reason = "an RGB565 picture starts on LV_DRAW_BUF_ALIGN (4) and every pixel is 2 bytes, so each pixel address is 2-byte aligned"
        )]
        let px = unsafe { base.as_ptr().cast::<u16>().add(start) };
        let mut head = 0;
        // Align to a 4-byte boundary so the u32 stores are aligned.
        if !(px as usize).is_multiple_of(4) && run > 0 {
            // SAFETY: `head` is inside the run.
            unsafe { px.write(rgb) };
            head = 1;
        }
        // SAFETY: `px + head` is 4-byte aligned and `head + 1 < run`.
        #[expect(clippy::cast_ptr_alignment, reason = "`px + head` is 4-byte aligned by the branch just above")]
        let words = unsafe { px.add(head).cast::<u32>() };
        let pairs = (run - head) / 2;
        for k in 0..pairs {
            // SAFETY: `k` is within the run.
            unsafe { words.add(k).write(pair) };
        }
        // Odd tail.
        if head + pairs * 2 < run {
            // SAFETY: the last pixel of the run.
            unsafe { px.add(head + pairs * 2).write(rgb) };
        }
    }
}

/// How a fill was served, for the periodic tally.
#[derive(Clone, Copy, PartialEq, Eq)]
enum Served {
    /// Ran on the engine.
    Engine,
    /// Too small to be worth the engine — the expected path for most fills.
    CpuBySize,
    /// The engine could not do it. Always worth a line: it means the hardware
    /// misbehaved, even though the picture is still correct.
    CpuByFailure,
}

/// Tally how fills were served. Only a failure is worth logging on the spot;
/// logging every small fill would put a serial write in the render loop.
fn tally(how: Served) {
    use core::sync::atomic::AtomicU32;
    static ENGINE: AtomicU32 = AtomicU32::new(0);
    static BY_SIZE: AtomicU32 = AtomicU32::new(0);
    static FAILED: AtomicU32 = AtomicU32::new(0);
    let counter = match how {
        Served::Engine => &ENGINE,
        Served::CpuBySize => &BY_SIZE,
        Served::CpuByFailure => &FAILED,
    };
    let n = counter.fetch_add(1, Ordering::Relaxed) + 1;
    if how == Served::CpuByFailure || n % 2000 == 0 {
        log::info!(
            "fills: engine={} cpu-small={} cpu-failed={}",
            ENGINE.load(Ordering::Relaxed),
            BY_SIZE.load(Ordering::Relaxed),
            FAILED.load(Ordering::Relaxed)
        );
    }
}

/// Collapse ARGB8888 to the RGB565 the panel scans.
const fn argb8888_to_rgb565(argb: u32) -> u16 {
    let r = ((argb >> 16) & 0xff) as u16;
    let g = ((argb >> 8) & 0xff) as u16;
    let b = (argb & 0xff) as u16;
    ((r & 0xf8) << 8) | ((g & 0xfc) << 3) | (b >> 3)
}

const _: () = assert!(argb8888_to_rgb565(0xFFFF_FFFF) == 0xFFFF, "white");
const _: () = assert!(argb8888_to_rgb565(0xFF00_0000) == 0x0000, "black");
const _: () = assert!(argb8888_to_rgb565(0xFFFF_00FF) == 0xF81F, "magenta");

// --- the C ABI the draw unit links against -------------------------------

#[repr(C)]
struct OutPicBlk {
    buffer: *mut u8,
    buffer_size: u32,
    pic_w: u32,
    pic_h: u32,
    block_offset_x: u32,
    block_offset_y: u32,
    color_mode: u32,
}

#[repr(C)]
struct FillConfig {
    out: OutPicBlk,
    fill_block_w: u32,
    fill_block_h: u32,
    fill_argb_color: u32,
    mode: u32,
    user_data: *mut c_void,
}

/// Mirrors `ppa_in_pic_blk_config_t`.
#[repr(C)]
struct InPicBlk {
    buffer: *const u8,
    pic_w: u32,
    pic_h: u32,
    block_w: u32,
    block_h: u32,
    block_offset_x: u32,
    block_offset_y: u32,
    color_mode: u32,
}

/// Mirrors `ppa_blend_oper_config_t`.
#[repr(C)]
struct BlendConfig {
    in_bg: InPicBlk,
    bg_rgb_swap: u32,
    bg_byte_swap: u32,
    bg_alpha_update_mode: u32,
    bg_alpha_fix_val: u32,
    bg_ck_en: u32,
    in_fg: InPicBlk,
    fg_fix_rgb_val: u32,
    fg_rgb_swap: u32,
    fg_byte_swap: u32,
    fg_alpha_update_mode: u32,
    fg_alpha_fix_val: u32,
    fg_ck_en: u32,
    out: OutPicBlk,
    mode: u32,
    user_data: *mut c_void,
}

/// PPA's A8 colour-mode encoding, as declared in the shim header.
const BLEND_CM_A8: u32 = 4;
/// PPA's ARGB8888 colour-mode encoding.
const BLEND_CM_ARGB8888: u32 = 0;

/// LVGL passes an A8 glyph's pen colour as `color_pixel_rgb888_data_t`, which
/// packs blue in the low byte. The engine wants the same three channels, and
/// the rest of this driver speaks RGB565.
const fn rgb888_to_565(v: u32) -> u16 {
    let r = ((v >> 16) & 0xff) as u16;
    let g = ((v >> 8) & 0xff) as u16;
    let b = (v & 0xff) as u16;
    ((r >> 3) << 11) | ((g >> 2) << 5) | (b >> 3)
}

#[repr(C)]
struct ClientConfig {
    oper_type: u32,
    max_pending_trans_num: u32,
    data_burst_length: u32,
}

/// A C-side picture in the engine's 16-bit geometry, or `None` if it does not
/// fit.
///
/// The ABI carries `uint32_t` throughout. A value past `u16` is rejected
/// rather than truncated into a descriptor that would aim the DMA at some
/// other part of memory.
fn picture(base: NonNull<u8>, w: u32, h: u32) -> Option<Picture> {
    Some(Picture { base, w: u16::try_from(w).ok()?, h: u16::try_from(h).ok()? })
}

/// [`picture`] for a block inside one.
fn block(x: u32, y: u32, w: u32, h: u32) -> Option<Block> {
    Some(Block {
        x: u16::try_from(x).ok()?,
        y: u16::try_from(y).ok()?,
        w: u16::try_from(w).ok()?,
        h: u16::try_from(h).ok()?,
    })
}

/// Handed back as `ppa_client_handle_t`. The queue serves every operation, so
/// the handle only records which one the client asked for.
static CLIENT_TAGS: [u32; 3] = [0, 1, 2];

/// # Safety
///
/// Called by LVGL's draw unit with a valid config and out-pointer.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ppa_register_client(config: *const c_void, ret_client: *mut *const u32) -> i32 {
    if config.is_null() || ret_client.is_null() {
        return ESP_ERR_INVALID_ARG;
    }
    // SAFETY: the caller passes a `ppa_client_config_t`.
    let oper = unsafe { &*config.cast::<ClientConfig>() }.oper_type as usize;
    if oper >= CLIENT_TAGS.len() {
        return ESP_ERR_INVALID_ARG;
    }
    // SAFETY: out-pointer supplied by the caller.
    unsafe { *ret_client = &raw const CLIENT_TAGS[oper] };
    ESP_OK
}

/// # Safety
///
/// `client` came from [`ppa_register_client`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ppa_unregister_client(client: *const u32) -> i32 {
    if client.is_null() { ESP_ERR_INVALID_ARG } else { ESP_OK }
}

/// Fill a block, on the engine or the CPU.
///
/// Returns `ESP_ERR_INVALID_ARG` for a null pointer, and for an engine-sized
/// fill whose geometry does not fit the engine's 16-bit fields.
///
/// # Safety
///
/// Called by LVGL's draw unit with a valid [`FillConfig`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ppa_do_fill(client: *const u32, config: *const c_void) -> i32 {
    if client.is_null() || config.is_null() {
        return ESP_ERR_INVALID_ARG;
    }
    let Some(q) = queue() else { return ESP_ERR_INVALID_STATE };
    // SAFETY: the caller passes a `ppa_fill_oper_config_t`.
    let cfg = unsafe { &*config.cast::<FillConfig>() };
    if cfg.out.color_mode != FILL_CM_RGB565 {
        return ESP_ERR_NOT_SUPPORTED;
    }
    let Some(base) = NonNull::new(cfg.out.buffer) else { return ESP_ERR_INVALID_ARG };

    if !worth_accelerating(cfg) {
        // SAFETY: the block lies inside the destination picture.
        unsafe { cpu_fill(base, cfg) };
        tally(Served::CpuBySize);
        return ESP_OK;
    }

    let (Some(dst), Some(block)) = (
        picture(base, cfg.out.pic_w, cfg.out.pic_h),
        block(cfg.out.block_offset_x, cfg.out.block_offset_y, cfg.fill_block_w, cfg.fill_block_h),
    ) else {
        return ESP_ERR_INVALID_ARG;
    };
    let op = Op::Fill { dst, block, color: argb8888_to_rgb565(cfg.fill_argb_color) };
    // Maintain only the block's own bytes, not whole framebuffer rows. The
    // block is contiguous within each row, so this is one span per row —
    // expanded to cache-line boundaries, because a partial line shares itself
    // with pixels outside the block and invalidating it would drop those.
    let stride = cfg.out.pic_w as usize * 2;
    let x0 = (cfg.out.block_offset_x as usize * 2) & !(CACHE_LINE - 1);
    let x1 = ((cfg.out.block_offset_x + cfg.fill_block_w) as usize * 2 + CACHE_LINE - 1) & !(CACHE_LINE - 1);
    let run = x1 - x0;
    let first_row = cfg.out.block_offset_y as usize;
    let rows = cfg.fill_block_h as usize;
    let line = |r: usize| base.as_ptr().wrapping_add((first_row + r) * stride + x0);

    // Flush first: the engine writes memory directly, so any CPU-dirty line in
    // that span would later evict over its output.
    for r in 0..rows {
        cache_writeback(line(r), run);
    }
    let done = submit_deferred(q, op);
    if !done {
        // The CPU is about to write the same pixels; nothing may still be in
        // flight over them.
        drain(q);
        // Never lose a draw task. LVGL marks the task finished either way, and
        // in DIRECT mode a dropped full-screen background fill is never
        // repainted — one lost op leaves the panel wrong for good.
        // SAFETY: the block lies inside the destination picture.
        unsafe { cpu_fill(base, cfg) };
    }
    tally(if done { Served::Engine } else { Served::CpuByFailure });
    // Now drop the CPU's copies so it reads what the engine wrote.
    for r in 0..rows {
        cache_invalidate(line(r), run);
    }
    ESP_OK
}

/// Blend two surfaces, as LVGL's image path asks for it.
///
/// LVGL passes the source image as the *background* and the destination as an
/// A8 foreground at alpha 0, which makes the operation a copy. The engine takes
/// all three surfaces explicitly, so the config maps across directly.
///
/// Returns `ESP_ERR_INVALID_ARG` for a null pointer, or for geometry or a
/// foreground alpha that does not fit the engine's fields.
///
/// # Safety
///
/// Called by LVGL's draw unit with a valid [`BlendConfig`].
#[unsafe(no_mangle)]
pub unsafe extern "C" fn ppa_do_blend(client: *const u32, config: *const c_void) -> i32 {
    if client.is_null() || config.is_null() {
        return ESP_ERR_INVALID_ARG;
    }
    let Some(q) = queue() else { return ESP_ERR_INVALID_STATE };
    // SAFETY: the caller passes a `ppa_blend_oper_config_t`.
    let cfg = unsafe { &*config.cast::<BlendConfig>() };

    // Background and destination are the RGB565 the panel scans out. The
    // foreground may also be an A8 mask or a full ARGB8888 source blended with
    // its own per-pixel alpha.
    if cfg.in_bg.color_mode != FILL_CM_RGB565
        || cfg.out.color_mode != FILL_CM_RGB565
        || !matches!(cfg.in_fg.color_mode, FILL_CM_RGB565 | BLEND_CM_A8 | BLEND_CM_ARGB8888)
    {
        return ESP_ERR_NOT_SUPPORTED;
    }
    let (Some(bg), Some(fg), Some(dst)) = (
        NonNull::new(cfg.in_bg.buffer.cast_mut()),
        NonNull::new(cfg.in_fg.buffer.cast_mut()),
        NonNull::new(cfg.out.buffer),
    ) else {
        return ESP_ERR_INVALID_ARG;
    };

    let (bg_in, fg_in) = (&cfg.in_bg, &cfg.in_fg);
    let (Some(bg_pic), Some(bg_block), Some(fg_pic), Some(fg_block), Some(dst_pic), Some(dst_block), Ok(fg_alpha)) = (
        picture(bg, bg_in.pic_w, bg_in.pic_h),
        block(bg_in.block_offset_x, bg_in.block_offset_y, bg_in.block_w, bg_in.block_h),
        picture(fg, fg_in.pic_w, fg_in.pic_h),
        block(fg_in.block_offset_x, fg_in.block_offset_y, fg_in.block_w, fg_in.block_h),
        picture(dst, cfg.out.pic_w, cfg.out.pic_h),
        // The output block takes the background's size; see `Op::Blend`.
        block(cfg.out.block_offset_x, cfg.out.block_offset_y, bg_in.block_w, bg_in.block_h),
        u8::try_from(cfg.fg_alpha_fix_val),
    ) else {
        return ESP_ERR_INVALID_ARG;
    };
    let op = Op::Blend {
        bg: bg_pic,
        bg_block,
        fg: fg_pic,
        fg_block,
        dst: dst_pic,
        dst_block,
        fg_alpha,
        fg_fmt: match cfg.in_fg.color_mode {
            BLEND_CM_A8 => Fmt::A8 { rgb: rgb888_to_565(cfg.fg_fix_rgb_val) },
            BLEND_CM_ARGB8888 => Fmt::Argb8888,
            _ => Fmt::Rgb565,
        },
    };

    let stride = cfg.out.pic_w as usize * 2;
    let x0 = (cfg.out.block_offset_x as usize * 2) & !(CACHE_LINE - 1);
    let x1 = ((cfg.out.block_offset_x as usize + cfg.in_bg.block_w as usize) * 2 + CACHE_LINE - 1) & !(CACHE_LINE - 1);
    let run = x1 - x0;
    let row = |r: usize| dst.as_ptr().wrapping_add((cfg.out.block_offset_y as usize + r) * stride + x0);
    for r in 0..cfg.in_bg.block_h as usize {
        cache_writeback(row(r), run);
    }
    let done = submit_deferred(q, op);
    if !done {
        for r in 0..cfg.in_bg.block_h as usize {
            cache_invalidate(row(r), run);
        }
    }
    tally_blend(done);
    if done { ESP_OK } else { ESP_ERR_INVALID_STATE }
}

/// Count blends, so "the image path is enabled" can be told apart from "the
/// image path is actually used".
fn tally_blend(ok: bool) {
    use core::sync::atomic::AtomicU32;
    static OK: AtomicU32 = AtomicU32::new(0);
    static BAD: AtomicU32 = AtomicU32::new(0);
    let n = if ok { &OK } else { &BAD }.fetch_add(1, Ordering::Relaxed) + 1;
    if !ok || n % 500 == 0 {
        log::info!("blends: engine={} failed={}", OK.load(Ordering::Relaxed), BAD.load(Ordering::Relaxed));
    }
}

/// Cache maintenance for LVGL's draw-buffer handler.
///
/// LVGL's PPA unit installs a handler that ignores the area it is given and
/// asks for the *whole* draw buffer to be written back on every call — 768 KB
/// per frame at this resolution, for software drawing too. That measured 5-6%
/// of the CPU and 2 ms of render time.
///
/// The write-back direction is redundant for this BSP: [`RgbPanel::present`]
/// flushes the finished frame before the scan engine is pointed at it, which
/// is the only moment the DMA reads it. So C2M is dropped and the invalidate
/// direction is honoured.
///
/// # Safety
///
/// `addr`..`addr + size` is a live buffer the caller owns.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn esp_cache_msync(addr: *mut c_void, size: usize, flags: i32) -> i32 {
    if addr.is_null() {
        return ESP_ERR_INVALID_ARG;
    }
    if flags & MSYNC_C2M == 0 {
        // LVGL is about to read the buffer, so everything queued must have
        // landed. This is the single wait a whole task's operations share.
        if let Some(q) = queue() {
            drain(q);
        }
        cache_invalidate(addr.cast(), size);
    }
    ESP_OK
}
