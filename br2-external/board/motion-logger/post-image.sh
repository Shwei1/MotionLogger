#!/usr/bin/env bash

set -eo pipefail

BOARD_DIR="$(dirname "$0")"
OUT="${BINARIES_DIR}/rpi-firmware/overlays"
mkdir -p "$OUT"
cpp -nostdinc -undef -D__DTS__ -x assembler-with-cpp \
    -I "${BUILD_DIR}/linux-custom/include" "${BOARD_DIR}/dts/overlay.dts" \
    | "${HOST_DIR}/bin/dtc" -@ -I dts -O dtb -o "${OUT}/motion-logger.dtbo" -
