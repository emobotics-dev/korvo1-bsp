# syntax=docker/dockerfile:1
#
# clco dev environment for korvo1-bsp: cross-compile ESP32-S31 firmware, and
# build/run the `korvo1-hil` harness that drives a board over its console.
#
# The container filesystem is transient — only the mounted project dir survives
# teardown — so this file is the only durable place to install a tool. A runtime
# `apt-get`/`cargo install` is a throwaway probe; it is not real until it
# survives `clco --build`.
#
# Keep the riscv32-esp-elf pin in lockstep with .forgejo/docker/Dockerfile, so
# the compiler that builds firmware here is the one CI builds it with.
FROM registry:3000/emobotics/claude-code:latest

USER root

# ── System packages (only what's NOT in the base image) ──────────
# libudev-dev + libusb: espflash and probe-rs enumerate serial and USB devices.
# libclang-dev + llvm: bindgen, via oxivgl-sys, which generates the LVGL
#   bindings for the `ex-lvgl` example.
# python3-dev + libffi-dev: build deps for the pip packages below.
# cmake + ninja: oxivgl-sys builds LVGL's C sources.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
        libudev-dev \
        libusb-1.0-0-dev \
        libclang-dev llvm \
        cmake ninja-build \
        python3-dev libffi-dev

# ── Python packages ──────────────────────────────────────────────
# LVGL's `LVGLImage.py`, run by oxivgl/oxivgl-sys build scripts to convert the
# bundled image assets, imports `png` (pypng) and `lz4`.
RUN pip3 install --break-system-packages --no-cache-dir pypng lz4

# ── Espressif RISC-V GCC + newlib ────────────────────────────────
# The linker `.cargo/config.toml` names as CC for the target, and the newlib
# sysroot bindgen needs. The same release CI uses.
ARG RISCV_TAG=esp-16.1.0_20260609
ARG RISCV_VERSION=16.1.0_20260609
RUN curl -fsSL -o /tmp/riscv.tar.xz \
        "https://github.com/espressif/crosstool-NG/releases/download/${RISCV_TAG}/riscv32-esp-elf-${RISCV_VERSION}-x86_64-linux-gnu.tar.xz" \
    && tar -C /opt -xJf /tmp/riscv.tar.xz && rm /tmp/riscv.tar.xz \
    && test -x /opt/riscv32-esp-elf/bin/riscv32-esp-elf-gcc

# ── libclang for bindgen ─────────────────────────────────────────
# clang derives its resource dir from dirname(LIBCLANG_PATH), so point at the
# directory rather than the file. Resolved rather than hard-coded: the llvm
# version in the base image is not this file's business.
RUN llvm_lib="$(dirname "$(find /usr/lib -name 'libclang.so' -o -name 'libclang.so.*' | sort | tail -1)")" && \
    test -n "$llvm_lib" && test -d "$llvm_lib" && \
    ln -sfn "$llvm_lib" /opt/libclang

# ── Rust toolchain ───────────────────────────────────────────────
# The `esp` toolchain, rust-toolchain.toml's `channel`, at the one release every
# repo builds with: bump with the CI base image and rustfmt.toml. It builds the
# RISC-V target's core/alloc from rust-src (`build-std`). Stable only builds
# espup and espflash.
USER claude
ENV RUSTUP_HOME=/home/claude/.rustup \
    CARGO_HOME=/home/claude/.cargo \
    PATH="/home/claude/.cargo/bin:/opt/riscv32-esp-elf/bin:${PATH}"
RUN curl --proto '=https' --tlsv1.2 -sSf https://sh.rustup.rs \
    | sh -s -- -y --no-modify-path --default-toolchain stable --profile minimal \
    && cargo install espup --locked \
    && espup install -t esp32s3 --toolchain-version 1.99.0.0 --export-file /dev/null

# ── Flashing ─────────────────────────────────────────────────────
# espflash from GIT, not crates.io: `--chip esp32s31` landed after the 4.5.0
# release, and .cargo/config.toml's runner plus korvo1-hil's flash path both
# pass it. A released espflash simply does not know this chip.
#
# probe-rs-tools is deliberately NOT installed. korvo1-hil can reset over JTAG
# (`reset = "probe-rs"` in hil.toml), but that route is opt-in and speculative
# here: probe-rs gained ESP32-S3 support long before it will have the S31's, and
# the default route needs no probe at all — it pulses the console tty's RTS line
# in-process, which works because the CP2102N is a separate chip from the SoC.
# Baking in a large, slow build for a path that cannot yet address this target
# would trade image build time for nothing. If it becomes useful, add it here;
# until then the harness fails with "cannot run probe-rs — is it installed?",
# which is the honest answer.
RUN --mount=type=cache,target=/home/claude/.cargo/registry,uid=1000,gid=1000,sharing=locked \
    --mount=type=cache,target=/home/claude/.cargo/git,uid=1000,gid=1000,sharing=locked \
    cargo install --git https://github.com/esp-rs/espflash espflash

# ── Environment, wired into BOTH .clco-env and .bashrc ───────────
# The base image sets BASH_ENV=/home/claude/.clco-env, which is sourced for
# every non-interactive bash invocation — i.e. every tool call. .bashrc alone
# would leave an interactive shell working and every agent command broken.
#
# BINDGEN_EXTRA_CLANG_ARGS is set EMPTY on purpose. bindgen runs against the
# NATIVE clang here (there is no Xtensa fork in this toolchain), and an inherited
# non-empty value from the environment is the thing that breaks it; CI sets the
# same variable to the same empty value for the same reason.
RUN bash -c 'for f in /home/claude/.clco-env /home/claude/.bashrc; do \
      { \
        echo "export PATH=\"/home/claude/.cargo/bin:/opt/riscv32-esp-elf/bin:\$PATH\""; \
        echo "export LIBCLANG_PATH=/opt/libclang"; \
        echo "export BINDGEN_EXTRA_CLANG_ARGS="; \
        echo "export CC_riscv32imafc_unknown_none_elf=riscv32-esp-elf-gcc"; \
      } >> "$f"; \
    done'

USER claude
WORKDIR /workspace
