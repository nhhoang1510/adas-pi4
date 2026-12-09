cmake_minimum_required(VERSION 3.16)
project(adas_pi4 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release)
endif()

# Compiler optimization cho ARM Cortex-A72 / Raspberry Pi 4
if(CMAKE_SYSTEM_PROCESSOR MATCHES "aarch64|arm")
    add_compile_options(
        -O3
        -march=armv8-a+simd
        -ffast-math
        -funroll-loops
        -fopenmp
    )
    message(STATUS "Target: ARM64 / Raspberry Pi 4 - NEON enabled")
else()
    add_compile_options(-O3 -march=native -ffast-math -fopenmp)
endif()

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

find_package(Qt5 COMPONENTS Core Gui Qml Quick QuickControls2 REQUIRED)
message(STATUS "Qt5 version: ${Qt5_VERSION}")

find_package(OpenCV REQUIRED COMPONENTS core imgproc videoio video)
message(STATUS "OpenCV version: ${OpenCV_VERSION}")

# Thêm resource file để đóng gói QML vào binary (Fix 7)
qt5_add_resources(QML_RESOURCES qml.qrc)

add_executable(adas_pi4
    src/main_qt.cpp
    src/AdasController.h
    src/FrameProvider.h
    src/CameraWorker.h
    src/MjpegServer.hpp
    ${QML_RESOURCES}
)

target_include_directories(adas_pi4 PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${OpenCV_INCLUDE_DIRS}
)

if(ONNXRUNTIME_DIR)
    target_include_directories(adas_pi4 PRIVATE 
        ${ONNXRUNTIME_DIR}/include
        ${ONNXRUNTIME_DIR}/include/onnxruntime
    )
    target_link_directories(adas_pi4 PRIVATE ${ONNXRUNTIME_DIR}/lib)
elseif(NOT CMAKE_CROSSCOMPILING)
    target_include_directories(adas_pi4 PRIVATE 
        /usr/local/include
        /usr/local/include/onnxruntime
    )
    target_link_directories(adas_pi4 PRIVATE /usr/local/lib)
endif()

target_link_libraries(adas_pi4 PRIVATE
    Qt5::Core
    Qt5::Gui
    Qt5::Qml
    Qt5::Quick
    Qt5::QuickControls2
    ${OpenCV_LIBS}
    onnxruntime
    pthread
    gomp
)
# Copy QML files sang thu muc build
file(GLOB QML_FILES "${CMAKE_SOURCE_DIR}/qml/*.qml")
foreach(_qml ${QML_FILES})
    get_filename_component(_name ${_qml} NAME)
    configure_file(${_qml} ${CMAKE_BINARY_DIR}/${_name} COPYONLY)
endforeach()

# Standalone ADAS Unit Test & Benchmark Target (x86 host only)
if(NOT CMAKE_CROSSCOMPILING)
    add_executable(test_adas_pipeline
        tests/test_adas_pipeline.cpp
    )
    target_include_directories(test_adas_pipeline PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${OpenCV_INCLUDE_DIRS}
        /usr/local/include
    )
    target_link_directories(test_adas_pipeline PRIVATE /usr/local/lib)
    target_link_libraries(test_adas_pipeline PRIVATE
        ${OpenCV_LIBS}
        onnxruntime
        pthread
    )
endif()

include(GNUInstallDirs)
install(TARGETS adas_pi4 RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR})
