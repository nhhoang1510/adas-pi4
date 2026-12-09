#!/bin/bash
# ==============================================================================
# run_laptop.sh - Chạy ADAS App trên Laptop (x86) để xem cả QML HUD + AI Stream
# ==============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
APP_DIR="$SCRIPT_DIR/sources/meta-adas/recipes-apps/adas-app/files/adas-app"
BUILD_DIR="$APP_DIR/build-x86"
BIN="$BUILD_DIR/adas_pi4"
# ./run_laptop.sh [video] [--cv]   --cv: computer vision co dien, khong deep learning
CV_ONLY=0
ARGS=()
for a in "$@"; do if [ "$a" = "--cv" ]; then CV_ONLY=1; else ARGS+=("$a"); fi; done
VIDEO="${ARGS[0]:-$SCRIPT_DIR/test_chuan.mp4}"
MODEL_DIR="$APP_DIR/models"

if [ ! -f "$BIN" ]; then
    echo "❌ Chưa tìm thấy binary build tại: $BIN"
    echo "👉 Hãy chạy: ./setup_laptop_build.sh trước!"
    exit 1
fi

if [ ! -f "$VIDEO" ]; then
    echo "⚠️ Video không tồn tại: $VIDEO"
fi

echo "========================================================="
echo "  🚀 KHOI DONG ADAS APP TREN LAPTOP"
echo "========================================================="
echo "  📹 Video Source : $VIDEO"
if [ "$CV_ONLY" = 1 ]; then
    echo "  👁️  Che do      : CV co dien (loc anh + phoi canh/BEV + diem tu + Kalman), KHONG deep learning"
    export ADAS_CV_ONLY=1
    MODEL_ARG=""
elif [ -f "$MODEL_DIR/twinlitenet.onnx" ] || [ -f "$MODEL_DIR/nanodet-plus-m_320.onnx" ]; then
    echo "  🧠 ONNX Models  : $MODEL_DIR (TwinLiteNet + NanoDet-Plus)"
    MODEL_ARG="--model $MODEL_DIR"
else
    echo "  ⚠️ Không tìm thấy model ONNX -> Chạy Fast-Path OpenCV Mode"
    MODEL_ARG=""
fi
echo "  🖥️  QML HUD      : Cửa sổ màn hình hiển thị trực tiếp"
echo "  🌐 AI Stream    : Mở trình duyệt tại http://localhost:8080/"
echo "========================================================="
echo ""

cd "$BUILD_DIR"
export QT_QPA_PLATFORM=xcb
exec ./adas_pi4 --src "$VIDEO" $MODEL_ARG --cadence 2
