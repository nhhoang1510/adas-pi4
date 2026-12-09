cmake_minimum_required(VERSION 3.16)
project(adas_perception CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs videoio video)
find_package(Threads REQUIRED)

# ONNX Runtime: set -DONNXRUNTIME_DIR=/path (contains include/ and lib/) or install system-wide
set(ONNXRUNTIME_DIR "" CACHE PATH "ONNX Runtime root (include/, lib/)")
find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS ${ONNXRUNTIME_DIR}/include /usr/include/onnxruntime /usr/local/include/onnxruntime)
find_library(ORT_LIB onnxruntime HINTS ${ONNXRUNTIME_DIR}/lib /usr/lib /usr/local/lib)
if(NOT ORT_INCLUDE OR NOT ORT_LIB)
  message(FATAL_ERROR "ONNX Runtime not found: pass -DONNXRUNTIME_DIR=...")
endif()

# ncnn (optional, preferred at run time): hand-written NEON kernels, faster than ORT on Cortex-A72.
# Pass -Dncnn_DIR=<prefix>/lib/cmake/ncnn, or install it system-wide. Without it the app uses ONNX Runtime.
find_package(ncnn QUIET)
if(ncnn_FOUND)
  message(STATUS "ncnn found: the vehicle engine prefers .ncnn.param/.bin models")
else()
  message(STATUS "ncnn NOT found: ONNX Runtime only")
endif()

# Pi 4 flags (Cortex-A72, NEON). Native x86 builds get plain -O3.
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64")
  set(ADAS_ARCH_FLAGS -O3 -mcpu=cortex-a72 -ftree-vectorize)
elseif(CMAKE_SYSTEM_PROCESSOR MATCHES "arm")
  set(ADAS_ARCH_FLAGS -O3 -mcpu=cortex-a72 -mfpu=neon-fp-armv8 -mfloat-abi=hard -ftree-vectorize)
else()
  set(ADAS_ARCH_FLAGS -O3)
endif()

add_library(adas_core INTERFACE)
# Mã nguồn chia theo chủ đề: mỗi thư mục là một đường dẫn include
target_include_directories(adas_core INTERFACE
  ${CMAKE_CURRENT_SOURCE_DIR}/vạch_làn
  ${CMAKE_CURRENT_SOURCE_DIR}/nhận_diện_xe_AI
  ${CMAKE_CURRENT_SOURCE_DIR}/theo_dõi_và_cảnh_báo
  ${CMAKE_CURRENT_SOURCE_DIR}/hiệu_chỉnh_camera
  ${CMAKE_CURRENT_SOURCE_DIR}/OBD_tốc_độ_xe
  ${CMAKE_CURRENT_SOURCE_DIR}/giao_diện_Qt_QML
  ${CMAKE_CURRENT_SOURCE_DIR}/web_MJPEG
  ${CMAKE_CURRENT_SOURCE_DIR}/luồng_xử_lý_chính
  ${ORT_INCLUDE})
target_link_libraries(adas_core INTERFACE ${OpenCV_LIBS} ${ORT_LIB} Threads::Threads ${CMAKE_DL_LIBS})
if(ncnn_FOUND)
  target_link_libraries(adas_core INTERFACE ncnn)
  target_compile_definitions(adas_core INTERFACE HAVE_NCNN=1)
endif()
target_compile_options(adas_core INTERFACE ${ADAS_ARCH_FLAGS} -Wall -Wextra -Wno-unused-parameter)

# Standalone CLI application (DualEngine pipeline)
add_executable(adas_main luồng_xử_lý_chính/adas_main.cpp)
target_link_libraries(adas_main adas_core)

# Desktop unit tests (synthetic ground truth)
add_executable(test_noise vạch_làn/kiểm_thử/test_noise.cpp)
target_link_libraries(test_noise adas_core)
add_executable(test_calib hiệu_chỉnh_camera/kiểm_thử/test_calib.cpp)
target_link_libraries(test_calib adas_core)
add_executable(test_full luồng_xử_lý_chính/kiểm_thử/test_full.cpp)
target_link_libraries(test_full adas_core)
add_executable(test_pipeline luồng_xử_lý_chính/kiểm_thử/test_pipeline.cpp)
target_link_libraries(test_pipeline adas_core)
add_executable(test_flow theo_dõi_và_cảnh_báo/kiểm_thử/test_flow.cpp)
target_link_libraries(test_flow adas_core)

# Qt5 GUI + MJPEG web server application (for Yocto BitBake recipe & Desktop GUI)
find_package(Qt5 QUIET COMPONENTS Core Gui Qml Quick QuickControls2 Network)
if(Qt5_FOUND)
  set(CMAKE_AUTOMOC ON)
  set(CMAKE_AUTORCC ON)
  add_executable(adas_pi4
    giao_diện_Qt_QML/main_qt.cpp
    giao_diện_Qt_QML/AdasController.h
    giao_diện_Qt_QML/FrameProvider.h
    luồng_xử_lý_chính/CameraWorker.h
    giao_diện_Qt_QML/qml.qrc
  )
  target_link_libraries(adas_pi4
    adas_core
    Qt5::Core
    Qt5::Gui
    Qt5::Qml
    Qt5::Quick
    Qt5::QuickControls2
    Qt5::Network
  )
endif()
