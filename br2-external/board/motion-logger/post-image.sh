#!/usr/bin/env bash

set -eo pipefail

BOARD_DIR="$(dirname "$0")"
OUT="${BINARIES_DIR}/rpi-firmware/overlays"
mkdir -p "$OUT"
cpp -nostdinc -undef -D__DTS__ -x assembler-with-cpp \
    -I "${BUILD_DIR}/linux-custom/include" "${BOARD_DIR}/dts/overlay.dts" \
    | "${HOST_DIR}/bin/dtc" -@ -I dts -O dtb -o "${OUT}/motion-logger.dtbo" -

# The SD card image: boot, rootfs and a data partition for the logs. Same
# boot file list as board/raspberrypi5/post-image.sh, our own layout.
GENIMAGE_CFG="${BINARIES_DIR}/genimage.cfg"
GENIMAGE_TMP="${BUILD_DIR}/genimage.tmp"

FILES=()
for i in "${BINARIES_DIR}"/*.dtb "${BINARIES_DIR}"/rpi-firmware/*; do
    FILES+=("${i#"${BINARIES_DIR}"/}")
done
FILES+=("$(sed -n 's/^kernel=//p' "${BINARIES_DIR}/rpi-firmware/config.txt")")

BOOT_FILES=$(printf '\\t\\t\\t"%s",\\n' "${FILES[@]}")
sed "s|#BOOT_FILES#|${BOOT_FILES}|" "${BOARD_DIR}/genimage.cfg.in" \
    > "${GENIMAGE_CFG}"

# An empty rootpath: the rootfs image is prebuilt, and data.ext4 is empty
ROOTPATH_TMP="$(mktemp -d)"
trap 'rm -rf "${ROOTPATH_TMP}"' EXIT
rm -rf "${GENIMAGE_TMP}"

genimage \
    --rootpath "${ROOTPATH_TMP}" \
    --tmppath "${GENIMAGE_TMP}" \
    --inputpath "${BINARIES_DIR}" \
    --outputpath "${BINARIES_DIR}" \
    --config "${GENIMAGE_CFG}"
