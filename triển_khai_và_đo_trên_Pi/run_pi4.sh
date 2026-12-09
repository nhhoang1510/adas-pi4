#!/bin/bash
# ==============================================================================
# Script khoi dong ADAS Hybrid Dual-Cadence Pipeline tren Raspberry Pi 4
# Core Map: Qt=Core0, FastPath=Core1, ONNX=Core2+3
# ==============================================================================

# Cho cac thiet bi va framebuffer on dinh
sleep 2

# Khoi dong fbcp mirror frame sang man hinh SPI neu co cai dat
if command -v fbcp-ili9341 &> /dev/null; then
    sudo killall fbcp-ili9341 2>/dev/null
    /usr/local/bin/fbcp-ili9341 &
    sleep 1
fi

# Chon nen tang render Qt
if [ -e /dev/fb1 ]; then
    export QT_QPA_PLATFORM=linuxfb:fb=/dev/fb1
else
    export QT_QPA_PLATFORM=eglfs
fi

# Cau hinh Touch XPT2046
if [ -e /dev/input/event0 ]; then
    export QT_QPA_EVDEV_TOUCHSCREEN_PARAMETERS=/dev/input/event0:rotate=90
    export TSLIB_TSDEVICE=/dev/input/event0
fi

export QT_FONT_DPI=96
export QSG_RENDER_LOOP=basic

# ============================================================
# ONNX Model Dir (NanoDet-Plus)
# ============================================================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ADAS_MODEL_PATH=""
for md in "/opt/adas/models" "$SCRIPT_DIR/models" "$SCRIPT_DIR/build/models"; do
    if [ -f "$md/nanodet-plus-m_320.onnx" ]; then
        ADAS_MODEL_PATH="$md"
        break
    fi
done
export ADAS_MODEL_PATH

# ============================================================
# CPU Governor: performance (giu 1.5GHz co dinh, tranh latency spike)
# ============================================================
for cpu in /sys/devices/system/cpu/cpu[0-3]/cpufreq/scaling_governor; do
    echo performance > "$cpu" 2>/dev/null
done

echo "========================================="
echo " ADAS Hybrid Dual-Cadence Pipeline"
echo " Model dir: ${ADAS_MODEL_PATH:-'(auto-detect)'}"
echo " Core Map: Qt=0, FastPath=1, ONNX=2+3"
echo "========================================="

cd "$SCRIPT_DIR/build" || exit 1

# Chay voi --cadence 5 (ONNX moi 5 frame = ~5 FPS deep path)
./adas_pi4 --cadence 5 "$@"
