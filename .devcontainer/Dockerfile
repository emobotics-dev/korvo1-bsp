# syntax=docker/dockerfile:1
#
# clco dev environment for korvo1-bsp: cross-compile ESP32-S31 firmware, and
# build/run the `korvo1-hil` harness that drives a board over its console.
#
# The container filesystem is transient — only the mounted project dir survives
# teardown — so this file is the only durable place to install a tool. A runtime
# `apt-get`/`cargo install` is a throwaway probe; it is not real until it
# survives `clco --build`.

# Stage 1: the toolchain, prebuilt in esp-dev (emobotics/ci-images): CI's esp-ci (the `esp`
# toolchain 1.100.0.0, which builds the S31's RISC-V target from rust-src, esp-clang for
# LVGL's C, esp-llvm, Miri) plus espflash (with `--chip esp32s31`), probe-rs, ESP-IDF,
# openocd and gdb, so a developer builds with exactly what CI builds with.
# Keep the tag in step with .forgejo/workflows/ci.yml's esp-ci.
FROM registry:3000/emobotics/ci-images/esp-dev:v7 AS toolchain

# Stage 2: the clco base container.
FROM registry:3000/emobotics/claude-code:latest

USER root

# ── System packages (only what's NOT in the base image) ──────────
# libudev-dev / libusb-1.0-0-dev: espflash, probe-rs and openocd (serial + USB).
# python3 + pypng + lz4: LVGL's `LVGLImage.py`, run by oxivgl's build scripts to
#   convert the bundled image assets, imports the `png` (pypng) and `lz4` modules.
RUN --mount=type=cache,target=/var/cache/apt,sharing=locked \
    --mount=type=cache,target=/var/lib/apt/lists,sharing=locked \
    apt-get update && apt-get install -y --no-install-recommends \
        libudev-dev \
        libusb-1.0-0-dev \
        python3 python3-pip \
    && pip3 install --no-cache-dir --break-system-packages pypng lz4

# ── Toolchain, from esp-dev ──────────────────────────────────────
# rustup (stable, nightly with Miri, esp 1.100.0.0 with esp-clang), cargo and its tools
# (espflash, probe-rs), /opt/esp-llvm, ESP-IDF, and /opt/esp-env.sh, which names every path
# inside them and the image's ESP_TOOLCHAIN. No ESP GCC: LVGL's C is esp-clang's, and the
# RISC-V target links with rustc's rust-lld.
COPY --from=toolchain --chown=claude:claude /opt/rustup /opt/rustup
COPY --from=toolchain --chown=claude:claude /opt/cargo /opt/cargo
COPY --from=toolchain --chown=claude:claude /opt/esp /opt/esp
COPY --from=toolchain --chown=claude:claude /opt/miri-cache /opt/miri-cache
COPY --from=toolchain /opt/esp-llvm /opt/esp-llvm
COPY --from=toolchain /opt/esp-env.sh /opt/esp-env.sh

# MIRI_SYSROOT and the rest of the toolchain's environment come from /opt/esp-env.sh, which
# every shell sources below: a copy of its path here was what kept Miri broken in esp-dev v5.
ENV PATH="/opt/cargo/bin:${PATH}" \
    RUSTUP_HOME=/opt/rustup \
    CARGO_HOME=/opt/cargo

USER claude
# Non-interactive tool calls read ~/.clco-env, interactive shells ~/.bashrc.
RUN printf '%s\n' \
      'export RUSTUP_HOME=/opt/rustup CARGO_HOME=/opt/cargo' \
      '. /opt/esp-env.sh' \
      | tee -a "$HOME/.bashrc" >> "$HOME/.clco-env"

WORKDIR /workspace
