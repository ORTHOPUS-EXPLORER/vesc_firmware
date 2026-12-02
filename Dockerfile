# Firmware build image: make + git + the ARM toolchain expected by the Makefile.
# Usage (from the repo root):
#   docker run --rm -v "$PWD":/src -w /src ghcr.io/orthopus-explorer/vesc_firmware make a50s_v23c_8s

ARG ARM_SDK_URL=https://developer.arm.com/-/media/Files/downloads/gnu-rm/7-2018q2/gcc-arm-none-eabi-7-2018-q2-update-linux.tar.bz2

# --- Stage 1: download and unpack the toolchain (wget/bzip2 don't end up in the final image)
FROM ubuntu:22.04 AS toolchain
ARG ARM_SDK_URL
RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates wget bzip2 \
    && mkdir -p /opt/gcc-arm \
    && wget -qO- "$ARM_SDK_URL" | tar -xj -C /opt/gcc-arm --strip-components=1 \
    && rm -rf /opt/gcc-arm/share/doc /var/lib/apt/lists/*

# --- Stage 2: final image
FROM ubuntu:22.04

LABEL org.opencontainers.image.source="https://github.com/ORTHOPUS-EXPLORER/vesc_firmware" \
      org.opencontainers.image.description="VESC firmware build environment (arm-none-eabi-gcc 7-2018-q2)" \
      org.opencontainers.image.vendor="ORTHOPUS-EXPLORER"

RUN apt-get update && apt-get install -y --no-install-recommends \
        make \
        git \
        ca-certificates \
    && rm -rf /var/lib/apt/lists/* \
    # Sources are usually mounted from the host with another owner: let git read them anyway (git hash in the firmware)
    && git config --system --add safe.directory '*'

COPY --from=toolchain /opt/gcc-arm /opt/gcc-arm
# tools.mk falls back to "arm-none-eabi-" from PATH when tools/ has no SDK
ENV PATH=/opt/gcc-arm/bin:$PATH

WORKDIR /src
