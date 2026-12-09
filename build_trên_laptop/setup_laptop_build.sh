#!/bin/bash
# ==============================================================================
# setup_laptop_build.sh - Cài đặt + Build ADAS app trên laptop x86 (Ubuntu 20.04+)
# ==============================================================================
set -e

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ADAS_SRC="$SCRIPT_DIR/sources/meta-adas/recipes-apps/adas-app/files/adas-app"
BUILD_DIR="$ADAS_SRC/build-x86"
ORT_VERSION="1.16.3"
NCNN_VERSION="20250503"
NCNN_PREFIX="$HOME/.local/ncnn"

echo "========================================="
echo " ADAS Laptop Build Setup (Ubuntu x86_64)"
echo "========================================="

# ============================================================
# 1. Cài Qt5 + OpenCV + build tools
# ============================================================
echo ""
echo "[1/4] Cai dat Qt5, OpenCV, CMake..."
sudo apt-get update -qq
sudo apt-get install -y -qq \
    cmake g++ pkg-config \
    qtbase5-dev qtdeclarative5-dev qtquickcontrols2-5-dev \
    qml-module-qtquick2 qml-module-qtquick-controls2 \
    qml-module-qtquick-window2 qml-module-qtquick-layouts \
    qml-module-qtquick-shapes \
    libopencv-dev

echo "  ✅ Qt5 + OpenCV installed"

# ============================================================
# 2. Cài ONNX Runtime (tải pre-built binary từ GitHub)
# ============================================================
echo ""
echo "[2/4] Cai dat ONNX Runtime $ORT_VERSION..."

if [ ! -f /usr/local/lib/libonnxruntime.so ]; then
    ORT_PKG="onnxruntime-linux-x64-${ORT_VERSION}.tgz"
    ORT_URL="https://github.com/microsoft/onnxruntime/releases/download/v${ORT_VERSION}/${ORT_PKG}"

    cd /tmp
    if [ ! -f "$ORT_PKG" ]; then
        echo "  Downloading ONNX Runtime..."
        wget -q --show-progress "$ORT_URL"
    fi

    echo "  Installing headers + library..."
    tar xzf "$ORT_PKG"
    ORT_DIR="onnxruntime-linux-x64-${ORT_VERSION}"

    sudo cp -r "$ORT_DIR/include/"* /usr/local/include/
    sudo cp "$ORT_DIR/lib/libonnxruntime.so.${ORT_VERSION}" /usr/local/lib/
    sudo ln -sf "libonnxruntime.so.${ORT_VERSION}" /usr/local/lib/libonnxruntime.so
    sudo ldconfig

    rm -rf "$ORT_DIR"
    echo "  ✅ ONNX Runtime $ORT_VERSION installed"
else
    echo "  ✅ ONNX Runtime already installed"
fi

# ============================================================
# 2b. Cai ncnn (runtime thu hai, nhanh hon ORT tren ARM; tren x86 nhanh hon o FP32)
# ============================================================
echo ""
echo "[2b/4] Cai ncnn $NCNN_VERSION..."
if [ ! -f "$NCNN_PREFIX/lib/cmake/ncnn/ncnnConfig.cmake" ]; then
    sudo apt-get install -y -qq git build-essential libprotobuf-dev protobuf-compiler
    NCNN_SRC=/tmp/ncnn-$NCNN_VERSION
    [ -d "$NCNN_SRC" ] || git clone --depth 1 --branch "$NCNN_VERSION" https://github.com/Tencent/ncnn.git "$NCNN_SRC"
    cmake -S "$NCNN_SRC" -B "$NCNN_SRC/build" \
        -DCMAKE_BUILD_TYPE=Release -DNCNN_VULKAN=OFF -DNCNN_INT8=ON \
        -DNCNN_BUILD_EXAMPLES=OFF -DNCNN_BUILD_BENCHMARK=OFF -DNCNN_SHARED_LIB=OFF \
        -DCMAKE_INSTALL_PREFIX="$NCNN_PREFIX" > /dev/null
    make -C "$NCNN_SRC/build" -j"$(nproc)" install > /dev/null
    echo "  ✅ ncnn installed -> $NCNN_PREFIX"
else
    echo "  ✅ ncnn already installed"
fi

# ============================================================
# 3. Build ADAS app cho x86
# ============================================================
echo ""
echo "[3/4] Build ADAS app..."
mkdir -p "$BUILD_DIR"
cd "$BUILD_DIR"
rm -f CMakeCache.txt

# CMake: dùng system libraries, không dùng ARM flags
cmake "$ADAS_SRC" \
    -DCMAKE_BUILD_TYPE=Release \
    -Dncnn_DIR="$NCNN_PREFIX/lib/cmake/ncnn" \
    -DCMAKE_CXX_FLAGS="-O2 -ffast-math"

make -j$(nproc)

echo "  ✅ Build thành công: $BUILD_DIR/adas_pi4"

# ============================================================
# 4. Hướng dẫn chạy
# ============================================================
echo ""
echo "========================================="
echo " ✅ BUILD HOÀN TẤT!"
echo "========================================="
echo ""
echo " Chạy với test video:"
echo "   cd $BUILD_DIR"
echo "   QT_QPA_PLATFORM=xcb ./adas_pi4 --src $SCRIPT_DIR/test_chuan.mp4"
echo ""
echo " Mở browser xem AI overlay:"
echo "   http://localhost:8080/"
echo ""
echo " Nếu có model ONNX:"
echo "   QT_QPA_PLATFORM=xcb ./adas_pi4 --src $SCRIPT_DIR/test_chuan.mp4 --model ../models"
echo ""
