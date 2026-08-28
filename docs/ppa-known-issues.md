<!-- SPDX-License-Identifier: MIT OR Apache-2.0 -->
# PPA known issues on ESP32-S31

`Ppa::srm` (scale-rotate-mirror) never completes on this board. The blend
engine — `Ppa::fill` — works. SRM is **not** on the LVGL path (see below), so
this is a parked known-gap, not a blocker.

## 1. SRM stalls

### Symptom

Every SRM transaction stalls. PPA raises neither EOF nor a parameter error;
the 2D-DMA RX channel never moves a byte.

```
t0  ppa: int_raw=0x0 blend_st=0x0 srm_status=0x111 srm_err=0x0
t0  tx : state=0x21fb00  int=0x0  fifo=0x817f84 link=0x800000
t0  rx : state=0x81fac0  int=0x0  fifo=0x810002 conf0=0x1ec4 link=0x1100000 dscr=0x0
```

Decoded, 200 ms after `scal_rotate_start`:

| observation | meaning |
|---|---|
| `tx int=0xb` | `out_done \| out_eof \| out_total_eof` — the source is fully drained |
| `srm_status=0x111` | PPA sampled both descriptors; `tx_scan_state=4` |
| `srm_param_err=0x0` | PPA rejected no parameter |
| `rx dscr=0x0` | the RX channel never received a descriptor through the port |
| `rx link=0x1100000` | `inlink_auto_ret=1`, `inlink_park=1` — RX link parked |
| `rx int=0x0`, `in_state=0` | RX idle, no interrupt, ever |

So PPA consumes the whole source and then never emits output.

### Ruled out

Verified field-by-field against ESP-IDF v5.5.1 `esp_driver_ppa/src/ppa_srm.c`
and `hal/esp32p4/ppa_ll.h` + `dma2d_ll.h`:

- descriptor bit layout, `pbyte` (RGB565 → 3), `CM_RGB565` (2)
- burst length (64 → 3) and macro-block (NONE → 3) encodings
- `peri_sel` IDs — `SOC_DMA2D_TRIG_PERIPH_PPA_SRM_TX/RX = 1`, `BLEND_RX = 2`
- descriptor-port mode on **both** TX and RX (IDF enables RX port mode for
  `PPA_SRM`; disabling it is worse — the source then stalls too)
- the 18×18 TX descriptor-port block (`PPA_LL_SRM_DEFAULT_BLOCK_SIZE`)
- the RX descriptor's dummy `hb`/`vb` of 2 (0 raises `DESC_ERROR`)

Excluded by experiment on hardware:

| experiment | result |
|---|---|
| scale/rotate matrix — 1:1, 2:1, 0.5, rot 0/90, at origin and offset | all five fail identically |
| 2D-DMA channel 0 instead of 1 | byte-identical registers |
| PPA config after DMA start (IDF order) rather than before | no change |

S31's PPA register map is P4's plus `rgb2gray` (coefficients, inert reset
`0x555655`) and `debug_ctrl0/1` (`DBG_REPLACE_SEL` reset 0 = no replace).
No S31-only gate.

### Why it does not matter

**SRM is whole-display rotation, never per-widget.** Both halves of the vendor
stack agree:

- `esp_lvgl_port` creates its SRM context only under `flags.sw_rotate`
  ("Create LCD PPA for rotation"), operating on a framebuffer-sized buffer. It
  is the hardware replacement for software *display* rotation.
- LVGL's own PPA draw unit never calls `ppa_do_scale_rotate_mirror`. It
  registers an SRM client at init and never uses it; its `ppa_evaluate`
  explicitly rejects transformed images (`scale_x == scale_y == 256`,
  `rotation == 0`, no skew).

This board runs at native resolution and alignment with no display rotation, so
nothing in the product can reach SRM. The stall below is recorded for
completeness, not as a blocker. Espressif's headline S31 demo (47 fps, 6 ms
render) *is* a rotation benchmark, so that number is not reachable — or
relevant — for a non-rotating UI.

### Why it was parked

LVGL's own PPA draw unit (`src/draw/espressif/ppa`) does not use SRM. Its
`ppa_evaluate` claims an `LV_DRAW_TASK_TYPE_IMAGE` only when
`scale_x == 256 && scale_y == 256 && rotation == 0` and no skew — untransformed
images, dispatched to `ppa_do_blend`. It registers a `PPA_OPERATION_SRM` client
at init but never issues an SRM transaction.

### Next avenues

ESP-IDF v5.5.1 has no S31 support, so P4 is the only available reference and
the S31 PPA is a later revision (`DATE=0x20241220`). Untried:

1. IDF master / the S31 TRM, for an S31-specific PPA erratum.
2. Isolate the port handshake — drive the RX channel in plain M2M mode to prove
   it can receive a descriptor through the port at all.
3. `inlink_auto_ret` reads 1; IDF sets it to 0 (`OWNER_CPU`). It is 1 on the
   working fill path too, so it does not discriminate — but it is the last
   unexplained divergence from the reference.

Reproduce with the `Diag` capture in `board::ppa`; log it on a wait timeout.

---

## 2. The first blend transaction after boot never completes

Every boot, the first `Op::Fill` stalls; every later one succeeds. Measured
2739/2740 and 199/200 fills good, the single failure always being the first.

At the stall the configuration is demonstrably correct — `blend_trans_mode`
reads back `0x5` (blend enabled, fixed-pixel fill), `blend_tx_size` reads
`0x780320` (800x480), the RX channel is armed with the right descriptor
address — and yet `blend_st` is 0: the engine never starts. The identical
sequence works from the second op onward.

Refuted: waiting for `in_reset_avail` before the channel reset (as
`dma2d_hal_rx_reset_channel` does); powering the blend CLUT memory
(`blend_clut_mem_clk_ena` + `force_pu`); resetting both channels during
`init_dma2d` so the first op is not the channel's first touch.

Contained, not fixed: [`Queue::abort`] drops the batch and re-arms the ring
when a fence misses its deadline, so one lost completion costs a frame instead
of wedging the queue forever. **This is containment of an unexplained
hardware-bring-up defect, not a root-cause fix.** The root cause is still open.

## 3. `blend_fix_pixel` is ARGB8888 — fixed

Recorded because it cost real time. The register takes ARGB8888 whatever the
output colour mode (IDF passes `color_pixel_argb8888_data_t`); the engine
converts to `blend_tx_cm`. Writing a raw RGB565 there painted magenta as green.
`rgb565_to_argb8888` now does the expansion. RGB565 itself is correct for this
board: 16 muxed `LCD_DATA` lines, `lcd_wire_mode = 1`, and a CPU-written
reference bar renders the same colour as the PPA fill.

---

## 4. What the engine costs, and when it can win

Measured on the LVGL demo, 800x480, panel at 31 fps. Each row changes one
thing from the row above:

| configuration | CPU | render |
|---|---:|---:|
| software only (`LV_USE_PPA 0`) | 16% | 5 ms |
| PPA on, spin wait, LVGL's cache handler | 25% | 6 ms |
| + park on the completion interrupt instead of spinning | 21% | 7 ms |
| + drop LVGL's redundant whole-buffer write-back | 19% | 7 ms |
| + engine actually used (threshold 4K px, 312 fills) | 22% | 7 ms |
| + engine restricted to full-width fills (none qualify here) | 20% | 7 ms |

Two costs were found and removed:

- **The waiter spun.** `ppa_lvgl::wait` busy-polled the fence, burning the
  render thread for exactly as long as the engine worked. It now parks on the
  completion interrupt, which the application supplies via `Park` — the BSP
  owns no RTOS.
- **LVGL's PPA unit flushed the whole draw buffer per call.** Its
  `invalidate_cache` handler ignores the area it is given and asks for
  `draw_buf->data_size` — 768 KB at this resolution, on every call, software
  drawing included. `RgbPanel::present` already flushes the finished frame
  before the scan engine reads it, so the write-back direction of
  `esp_cache_msync` is dropped.

What remains is inherent to the design: **cache maintenance covers every row a
fill touches, not its area.** A 66x150 rectangle costs 240 KB of cache work to
place 20 KB of pixels. Only a fill spanning whole rows escapes that, which is
why `worth_accelerating` demands full width — there the engine cannot lose.

**In this UI the engine therefore never runs.** Direct mode repaints only dirty
rectangles, and the sole full-width fill is the initial background. The ~4% CPU
that `LV_USE_PPA 1` still costs over software is LVGL's own draw unit claiming
every fill in `ppa_evaluate` and routing it through us, only for us to hand it
back to the CPU. Closing that would mean teaching `ppa_evaluate` the same
full-width test — a patch to LVGL's source in oxivgl's build, where LVGL is
already patched for an unrelated defect.

The engine is correct, proven (11 200 ops, zero failures) and ready for a UI
that repaints full-width bands — lists, page transitions, a full background.
It earns nothing on a small animated spinner.

---

## 5. What the engine actually does, in practice

Both PPA operations LVGL can reach are implemented and proven on silicon:
11 200 fills and 300 two-source blends with no failures. What reaches them
through LVGL is much narrower than "enabled" suggests.

**Fills: used.** ~2000 per benchmark pass go to the engine.

**Image blits: enabled but never invoked.** With `LV_USE_PPA_IMG 1` the blend
counter stays at zero for a whole `lv_demo_benchmark` run. LVGL's
`ppa_evaluate` accepts an image only if *all fourteen* hold: no clip radius, no
bitmap mask, no `sup`, no tile, normal blend mode, no recolour, full opacity,
no skew, no scale, no rotation, a variable (not file) source, and — decisively —
the image **and** the layer are `RGB565` or `RGB888`. The benchmark's assets are
ARGB8888, so every one is refused: per-pixel alpha cannot take this path.

So on a native-resolution UI the engine serves **opaque, untransformed RGB565
blits and large fills**. Everything else — text, arcs, borders, shadows,
gradients, and any image with alpha — is software, by hardware limitation
rather than by omission.

**"Fully hardware-accelerated" is therefore not reachable on this silicon.**
LVGL exposes 14 draw-task types; the PPA can claim 2, conditionally. The
accelerator is correctly wired, and the remaining performance lever is the
software renderer, not the hardware.

---

## 6. A blend wedged the next fill (fixed)

Two adjacent blends left the following fill programmed correctly — `mode=0x5`,
size 800x480 — but never started and never interrupted. The receive channel had
latched its descriptor and sat in FSM state `0xa`; the engine reported idle and
error-free; ring accounting showed one RX interrupt per blend and **none** for
the fill batch.

Cause: `start_fill` and `start_blend` raised the transfer mode and the `update`
bit in a **single** register write, so the engine sampled a configuration that
was still changing. IDF's `ppa_ll_blend_start` writes them separately. Splitting
the write fixes it.

The same defect caused the **cold-start failure** — the first fill after boot,
contained until now behind `abort()` and a CPU fallback. Both were this. The
example reports 300/300 fills with three blends a frame, where two blends
previously stopped fills entirely.

Ruled out along the way, each disproved on hardware: the ring wrap, descriptor
chaining, the descriptor-format refactor, stale `blend0/1_rx_cm`, source
channels left attached or un-reset, `out_page_bound_en`/`out_eof_mode`,
`inlink_stop` before reset, gating retirement on a TX completion event, a full
PPA reset, and a full 2D-DMA reset. None of them mattered; the single-write
update did.

## 7. ARGB8888 with per-pixel alpha (working)

The blend engine takes a 32-bit foreground carrying its own alpha: descriptor
`pbyte` 5, blend colour mode 0, `blend1_rx_alpha_mod` 0 so the source's alpha is
used rather than a constant.

Verified by pixel readback, not by fence completion: an alpha ramp blended over
a known background returns the background at the transparent end and the source
at the opaque end. An earlier run that showed the source contributing nothing
was measured on the wedged engine above, and against a source the example had
painted but never flushed from cache — `Ppa::sync_in` now does that.

---

## 8. A8 coverage masks - text on the engine (working)

The blend engine has a foreground mode built for exactly one thing: an **A8
coverage mask with the colour from a register** (`blend_rgb`'s
`blend1_rx_r/g/b`, IDF's `fg_fix_rgb_val`). That is the shape of a font glyph -
per-pixel coverage, one pen colour - so **text is a hardware-capable draw type
on this silicon**, not a software one.

Verified by pixel readback: a coverage ramp with a magenta pen over a navy
background reads back `0x0213` at the transparent edge and `0xf81f` at the
opaque edge.

Cause of the long detour: **the register encoding for A8 is 6, not 4.** Four is
the value of `PPA_BLEND_COLOR_MODE_A8` in IDF's public header, and the register
wants something else - the same remapping ARGB8888 (0), RGB888 (1) and RGB565
(2) all go through in `ppa_ll_blend_set_rx_fg_color_mode`. Register value 4 is
the palette mode, so the engine composited a plausible but wrong colour rather
than rejecting the operation, which is what made it look like an alpha problem.

Found by running the same A8 blend through IDF's own `ppa_do_blend` on this
board and diffing the PPA register block against ours. One nibble differed:
`BLEND_COLOR_MODE` read `0x262` under IDF and `0x242` under this driver. Four
field-level guesses before that - alpha mode, colour keying, mask placement,
descriptor `pbyte` - all failed. The probe lives at `esp/korvo1-a8-probe` and
is worth reaching for early next time a register-level disagreement is
suspected, rather than late.

---

## 9. Per-operation overhead, not capability, bounds this workload

Every draw type the engine can serve is working, and the benchmark barely
moved. That is the useful finding: the limit is not what the PPA can do, it is
what each call to it costs.

A blend or fill is a register program, a DMA start and an interrupt. For a
full-screen fill that is nothing; for a 20x28 glyph it is most of the work.
Measured with LVGL's PPA unit widened to send images and glyphs
(`emobotics/oxivgl` PR #10), on `lv_demo_benchmark` at 800x480 RGB565:

| | fps | render |
|---|---|---|
| fills only, waiting per op | 15 | 50-53 ms |
| + ARGB8888 images | 15 | 49-52 ms |
| + glyphs on the engine | 14-15 | 52-56 ms |
| **ops left in flight, one wait per task** | **15-16** | **45-50 ms** |

Glyph acceleration is *negative* while each operation is waited for
individually. Amortising the wait is worth more than any of the new draw
types: LVGL invalidates the draw buffer once per task rather than per
operation, so ops can be left in flight and the fence settled at that
invalidate, where a whole label's glyphs share one wait.

`ppa_do_fill` and `ppa_do_blend` therefore submit and return. `esp_cache_msync`
settles the outstanding fence before invalidating, and so does any path that
falls back to the CPU or finds the ring full.

That change did introduce one fallback per boot, and it was worth chasing
rather than tolerating. Counting the ring-full path showed
`ring full=1 drain_fail=1`: the ring filled once and the drain timed out.

The wake bound was the cause. `wait` gave up after a few wake-ups, which was
right when a fence sat behind a single operation. With ops left in flight a
fence can sit behind a whole ring of them, each producing its own wake, so the
bound ran out while the queue was still working and reported a stall that was
not one. Sizing it to `QUEUE_DEPTH` fixes it: 14 000 engine fills with
`cpu-failed=0` and no ring-full failures.

A fallback now logs. Silence is what let this hide for a whole measurement
round.
