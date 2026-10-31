# SPDX-License-Identifier: MIT OR Apache-2.0
# The korvo1-bsp CI image (registry:3000/emobotics/korvo1-bsp/korvo1-ci).
# The shared m5stack-core-ci base carries the `esp` toolchain, which builds the
# ESP32-S31's RISC-V target from rust-src, plus libclang, Python and Node. This
# layer adds Espressif's RISC-V GCC (newlib) for oxivgl-sys's LVGL C.
#
# Built + published by .forgejo/workflows/build-ci-image.yml; consumed by
# .forgejo/workflows/ci.yml. Tagged by IMAGE_VERSION there, never :latest.
FROM registry:3000/emobotics/m5stack-core/m5stack-core-ci:v9

# The same release oxicharge-ci carries. The release *tag* has an `esp-` prefix
# the asset name does not.
ARG RISCV_TAG=esp-16.1.0_20260609
ARG RISCV_VERSION=16.1.0_20260609
RUN curl -fsSL -o /tmp/riscv.tar.xz \
        "https://github.com/espressif/crosstool-NG/releases/download/${RISCV_TAG}/riscv32-esp-elf-${RISCV_VERSION}-x86_64-linux-gnu.tar.xz" \
    && tar -C /opt -xJf /tmp/riscv.tar.xz && rm /tmp/riscv.tar.xz \
    && test -x /opt/riscv32-esp-elf/bin/riscv32-esp-elf-gcc
ENV PATH="/opt/riscv32-esp-elf/bin:${PATH}"

WORKDIR /workspace
