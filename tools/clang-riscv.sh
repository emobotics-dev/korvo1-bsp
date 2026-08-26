#!/bin/sh
# SPDX-License-Identifier: MIT OR Apache-2.0
# clang wrapper for RISC-V ESP32-S31 LVGL C (cc-rs looks for *-gcc).
# Freestanding ILP32. stdint comes from oxivgl-sys's riscv-shim (-I via that
# crate's build.rs / DEP_LV_RISCV_SHIM), not from a path in this repo.
set -e
exec clang \
    --target=riscv32-unknown-none-elf \
    -march=rv32imafc \
    -mabi=ilp32f \
    -ffreestanding \
    -nostdinc \
    "$@"
