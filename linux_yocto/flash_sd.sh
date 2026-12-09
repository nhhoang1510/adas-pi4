#!/bin/bash
set -e

DEPLOY_DIR="/home/hoang/demo/yocto-adas/build/tmp/deploy/images/raspberrypi4-64"
IMAGE="${DEPLOY_DIR}/adas-image-raspberrypi4-64.rootfs.wic.bz2"
# build/tmp da don: dung ban sao trong images/ khi chua build lai
[ -f "$IMAGE" ] || IMAGE="/home/hoang/demo/yocto-adas/images/adas-image-raspberrypi4-64.rootfs.wic.bz2"
TARGET="/dev/sda"

if [ "$EUID" -ne 0 ]; then
  echo "[-] Vui long chay voi sudo: sudo ./flash_sd.sh"
  exit 1
fi

if [ ! -b "$TARGET" ]; then
  echo "[-] Khong tim thay thiet bi $TARGET!"
  exit 1
fi

if [ ! -f "$IMAGE" ]; then
  echo "[-] Khong tim thay file image $IMAGE!"
  exit 1
fi

echo "[+] Dang unmount cac phan vung cua $TARGET..."
umount ${TARGET}* 2>/dev/null || true

echo "[+] Dang flash ADAS Image vao the nho ($TARGET)..."
echo "[+] Tien trinh:"
bzcat "$IMAGE" | dd of="$TARGET" bs=4M status=progress conv=fsync

sync
echo ""
echo "[✓] HOAN TAT! The nho da duoc nạp xong he dieu hanh ADAS."
echo "[✓] Ban co the rut the nho cam vao Raspberry Pi 4 de khoi dong."
