# meta-adas/recipes-ml/ncnn/ncnn_20250503.bb
SUMMARY   = "ncnn - neural network inference framework, hand-written NEON kernels for Cortex-A72"
HOMEPAGE  = "https://github.com/Tencent/ncnn"
LICENSE   = "BSD-3-Clause"
LIC_FILES_CHKSUM = "file://LICENSE.txt;md5=8c8b5b19ef89ee9cfa47e768aa904935"

SRC_URI = "git://github.com/Tencent/ncnn.git;protocol=https;branch=master;nobranch=1"
SRCREV = "305837fd4a722ebc47c5d72e72d8ec9ae970e932"
PV = "20250503"

S = "${WORKDIR}/git"

inherit cmake

DEPENDS = "protobuf-native"

# Vulkan off (the Pi 4 GPU driver is not worth the memory), INT8 on, tools/examples not needed on target.
EXTRA_OECMAKE = " \
    -DNCNN_VULKAN=OFF \
    -DNCNN_INT8=ON \
    -DNCNN_OPENMP=ON \
    -DNCNN_SHARED_LIB=OFF \
    -DNCNN_BUILD_TOOLS=OFF \
    -DNCNN_BUILD_EXAMPLES=OFF \
    -DNCNN_BUILD_BENCHMARK=OFF \
    -DNCNN_BUILD_TESTS=OFF \
    -DNCNN_SIMPLEOCV=OFF \
    -DCMAKE_BUILD_TYPE=Release \
"

TARGET_CXXFLAGS:append = " -mcpu=cortex-a72 -O3"

# Static library: everything lands in -dev / -staticdev, the runtime package is empty.
ALLOW_EMPTY:${PN} = "1"
FILES:${PN}-staticdev += "${libdir}/libncnn.a"
FILES:${PN}-dev += "${includedir}/ncnn ${libdir}/cmake/ncnn ${libdir}/pkgconfig/ncnn.pc"
