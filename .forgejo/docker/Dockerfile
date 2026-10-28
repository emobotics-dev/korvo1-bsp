# SPDX-License-Identifier: MIT OR Apache-2.0
# The korvo1-bsp CI image (registry:3000/emobotics/korvo1-bsp/korvo1-ci).
# Stock nightly + RISC-V ESP32-S31 target, libclang for bindgen, Espressif
# RISC-V GCC (newlib) for oxivgl-sys LVGL C. Not the Xtensa `esp` rustc.
#
# Built + published by .forgejo/workflows/build-ci-image.yml; consumed by
# .forgejo/workflows/ci.yml. Tagged by IMAGE_VERSION there, never :latest.
FROM debian:bookworm-slim

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update -q && \
    apt-get install -y --no-install-recommends \
        git curl ca-certificates \
        build-essential pkg-config cmake \
        libclang-dev \
        python3 python3-pip python3-dev libffi-dev && \
    pip3 install --break-system-packages --no-cache-dir pypng lz4 && \
    rm -rf /var/lib/apt/lists/*

# Node 22 — bookworm's apt only carries 18.x, below actions/checkout@v4's node20+
# floor. The rust/esp32 runner labels' default images carry no Node.
RUN curl -fsSL https://deb.nodesource.com/setup_22.x | bash - && \
    apt-get install -y --no-install-recommends nodejs && \
    rm -rf /var/lib/apt/lists/*

ENV RUSTUP_HOME=/opt/rustup \
    CARGO_HOME=/opt/cargo \
    PATH=/opt/cargo/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin

# The repo's pinned nightly + rust-src + the S31 target, baked (containers.md
# §1: no rustup at job time). Must equal rust-toolchain.toml's `channel`;
# ci.yml runs with RUSTUP_AUTO_INSTALL=0, so a mismatch fails instead of
# downloading.
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs | \
        sh -s -- -y --no-modify-path --default-toolchain nightly-2026-10-28 && \
    rustup component add rust-src && \
    rustup target add riscv32imafc-unknown-none-elf

# Espressif RISC-V GCC + newlib (oxivgl-sys C / bindgen sysroot).
# Pin: IDF tools.json linux-amd64 esp-14.2.0_20241119.
RUN curl -fsSL -o /tmp/riscv32-esp-elf.tar.xz \
        https://github.com/espressif/crosstool-NG/releases/download/esp-14.2.0_20241119/riscv32-esp-elf-14.2.0_20241119-x86_64-linux-gnu.tar.xz && \
    echo "7faaa86d272f3e43c233f8a5ffeba327673224a752c2eb72394655d5e7950000  /tmp/riscv32-esp-elf.tar.xz" | sha256sum -c && \
    tar -C /opt -xJf /tmp/riscv32-esp-elf.tar.xz && \
    rm /tmp/riscv32-esp-elf.tar.xz && \
    test -x /opt/riscv32-esp-elf/bin/riscv32-esp-elf-gcc
ENV PATH="/opt/riscv32-esp-elf/bin:${PATH}"

# libclang for bindgen. clang derives its resource dir from dirname(LIBCLANG_PATH).
RUN llvm_lib="$(dirname "$(find /usr/lib -name 'libclang.so' -o -name 'libclang.so.*' | sort | tail -1)")" && \
    test -n "$llvm_lib" && test -d "$llvm_lib" && \
    ln -sfn "$llvm_lib" /opt/libclang
ENV LIBCLANG_PATH=/opt/libclang

WORKDIR /workspace
