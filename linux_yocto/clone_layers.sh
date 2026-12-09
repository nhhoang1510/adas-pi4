#!/bin/bash
# Script clone cac upstream Yocto layers (branch: scarthgap 5.0 LTS)
set -e

TOPDIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SOURCES_DIR="${TOPDIR}/sources"

echo "=== Dang clone Yocto Scarthgap Layers vao ${SOURCES_DIR} ==="

# 1. Poky
if [ ! -d "${SOURCES_DIR}/poky/.git" ]; then
    echo "[1/4] Cloning poky (scarthgap)..."
    git clone -b scarthgap https://git.yoctoproject.org/poky "${SOURCES_DIR}/poky"
else
    echo "[1/4] poky da ton tai, bo qua."
fi

# 2. meta-raspberrypi
if [ ! -d "${SOURCES_DIR}/meta-raspberrypi/.git" ]; then
    echo "[2/4] Cloning meta-raspberrypi (scarthgap)..."
    git clone -b scarthgap https://github.com/agherzan/meta-raspberrypi.git "${SOURCES_DIR}/meta-raspberrypi"
else
    echo "[2/4] meta-raspberrypi da ton tai, bo qua."
fi

# 3. meta-openembedded
if [ ! -d "${SOURCES_DIR}/meta-openembedded/.git" ]; then
    echo "[3/4] Cloning meta-openembedded (scarthgap)..."
    git clone -b scarthgap https://github.com/openembedded/meta-openembedded.git "${SOURCES_DIR}/meta-openembedded"
else
    echo "[3/4] meta-openembedded da ton tai, bo qua."
fi

# 4. meta-qt5
if [ ! -d "${SOURCES_DIR}/meta-qt5/.git" ]; then
    echo "[4/4] Cloning meta-qt5 (scarthgap)..."
    git clone -b scarthgap https://github.com/meta-qt5/meta-qt5.git "${SOURCES_DIR}/meta-qt5"
else
    echo "[4/4] meta-qt5 da ton tai, bo qua."
fi

echo "=== Hoan tat clone cac layers! ==="
echo "Tiep theo:"
echo "  source sources/poky/oe-init-build-env build"
echo "  bitbake adas-image"
