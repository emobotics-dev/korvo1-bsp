// SPDX-License-Identifier: MIT OR Apache-2.0
//! Where the UI runs, and how it ranks against everything else.
//!
//! Copied from m5stack-core `examples/common/sched.rs`: threads, not an
//! InterruptExecutor. Ladder stays inside 1..=3 so esp-radio (when present)
//! cannot be starved.

use core::ffi::c_void;

pub const PRIO_APP: usize = 3;
pub const PRIO_FLUSH: u32 = 2;
pub const PRIO_RENDER: u32 = 1;

pub const RENDER_STACK: usize = 20 * 1024;
pub const FLUSH_STACK: usize = 8 * 1024;

pub fn raise_app_executor() {
    esp_rtos::CurrentThreadHandle::get().set_priority(PRIO_APP);
}

/// Which core the render thread runs on. 0 = PRO.
pub const RENDER_CORE: u32 = 0;

/// Spawn a native thread pinned to `core`.
///
/// # Safety
/// `entry` must never return: the thread is never joined and never deleted.
pub unsafe fn spawn(name: &str, entry: extern "C" fn(*mut c_void), prio: u32, stack: usize, core: u32) {
    unsafe {
        esp_radio_rtos_driver::task_create(name, entry, core::ptr::null_mut(), prio, Some(core), stack);
    }
}
