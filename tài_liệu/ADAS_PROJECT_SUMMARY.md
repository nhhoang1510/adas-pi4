# 📋 BÁO CÁO TỔNG KẾT DỰ ÁN ADAS
## Hệ Thống Hỗ Trợ Lái Xe Nâng Cao trên Raspberry Pi 4

---

## 1. GIỚI THIỆU ĐỀ TÀI VÀ LÝ DO CHỌN ĐỀ TÀI

### 1.1. Bối cảnh
Hệ thống Hỗ trợ Lái xe Nâng cao (ADAS - Advanced Driver Assistance Systems) đang trở thành tiêu chuẩn bắt buộc trong ngành ô tô hiện đại. Các tính năng như **Cảnh báo Lệch làn (LDW)**, **Cảnh báo Va chạm phía trước (FCW)**, và **Nhận dạng Biển báo (TSR)** giúp giảm thiểu tai nạn giao thông đáng kể.

### 1.2. Lý do chọn đề tài
- **Ứng dụng thực tiễn cao**: ADAS là bài toán kết hợp AI + Embedded Linux, đòi hỏi tối ưu hiệu năng trên phần cứng hạn chế.
- **Thách thức kỹ thuật**: Triển khai mô hình Deep Learning (YOLOPv2) trên Raspberry Pi 4 — một SBC (Single Board Computer) giá rẻ — đòi hỏi giải quyết nhiều vấn đề: lượng tử hóa mô hình, tối ưu pipeline đa luồng, xây dựng hệ điều hành nhúng bằng Yocto.
- **Tính đa lĩnh vực**: Dự án tích hợp Computer Vision, Embedded Systems, Linux Kernel, Qt/QML HUD, Web Streaming — phù hợp cho đồ án tốt nghiệp mang tính tổng hợp.

### 1.3. Mục tiêu dự án
1. Xây dựng hệ thống ADAS chạy thời gian thực trên Raspberry Pi 4
2. Sử dụng mô hình YOLOPv2 (Panoptic Driving Perception) để nhận diện đồng thời: vạch kẻ đường, vùng lái xe, và phương tiện
3. Phát triển giao diện HUD hiển thị trên màn LCD TFT MPI3501 3.5"
4. Cung cấp Web Dashboard qua HTTP để debug/giám sát từ xa
5. Build hệ điều hành nhúng tùy chỉnh bằng Yocto Project (Scarthgap 5.0 LTS)

---

## 2. CƠ SỞ LÝ THUYẾT

### 2.1. YOLOPv2 — Panoptic Driving Perception Network

YOLOPv2 là mạng neural đa nhiệm (multi-task) giải quyết **3 bài toán đồng thời** trong một lần suy luận duy nhất:

| Đầu ra | Mô tả | Ứng dụng |
|--------|--------|----------|
| **Vehicle Detection** | Phát hiện phương tiện (bounding box + confidence + class) | FCW, Tracking |
| **Drivable Area Segmentation** | Phân vùng mặt đường có thể lái | Hỗ trợ LDW xác định ranh giới đường |
| **Lane Line Segmentation** | Phân đoạn vạch kẻ đường (binary mask) | LDW, xác định hành lang xe chủ |

**Ưu điểm cốt lõi**: Thay vì chạy 3 mô hình riêng biệt, YOLOPv2 chia sẻ backbone (CSPDarknet) và chỉ tách 3 đầu ra ở cuối → tiết kiệm tính toán gấp 2-3 lần.

### 2.2. Thuật toán Cảnh báo Lệch làn (LDW - Lane Departure Warning)

Pipeline xử lý LDW trong dự án:

```
Lane Mask (YOLOPv2) → Collect Points → RANSAC Line Fitting → Vanishing Point
                                                                     ↓
Ego Lane Corridor ← Merge Close Lines ← Select Left/Right Boundaries
         ↓
Offset Calculation → TLC (Time-to-Line-Crossing) → Debounce → Alert
```

**Các thành phần chính:**

1. **RANSAC Line Fitting**: Trích xuất các đường thẳng từ lane mask bằng thuật toán RANSAC (Random Sample Consensus) với 80 lần lặp, ngưỡng inlier 5 pixel
2. **Vanishing Point Estimation**: Tính điểm triệt tiêu (intersection của các đường làn) để xác định đường chân trời, làm mượt bằng exponential smoothing (α = 0.08)
3. **Ego Lane Extraction**: Chọn vạch trái gần nhất (a < 0.15) và vạch phải gần nhất (a > -0.15) so với tâm xe
4. **Offset Calculation**: Tính độ lệch tâm xe so với tâm làn (mét), sử dụng tỷ lệ pixel-to-meter từ chiều rộng làn chuẩn (3.5m)
5. **TLC (Time-to-Line-Crossing)**: Dự đoán thời gian xe sẽ chạm vạch, dựa trên vận tốc dịch ngang (`offset_rate_mps`)
6. **Debounce theo thời gian**: Tránh cảnh báo giả bằng hysteresis (lên: 0.25s, xuống: 0.20s)

### 2.3. Thuật toán Cảnh báo Va chạm phía trước (FCW - Forward Collision Warning)

```
Vehicle Detections → Kalman Filter 8D Tracking (SORT-like)
         ↓
Distance Estimation (Ground Plane + Width Fusion)
         ↓
Lane Classification (Hysteresis) + Cut-in Detection
         ↓
Lead Vehicle Selection (Hysteresis 5 frame) → TTC → Alert
```

**Các thành phần chính:**

1. **Multi-Object Tracking (SORT-like)**: Sử dụng Kalman Filter 8D (x1, y1, x2, y2, vx1, vy1, vx2, vy2) để theo vết, ghép nối detection-track bằng IoU + proximity affinity
2. **Distance Estimation (Dual-method Fusion)**:
   - *Ground Plane*: `z_ground = (camera_height × f_pixel) / (bottom_y - horizon_y)`
   - *Vehicle Width*: `z_width = (real_width × f_pixel) / bbox_width`
   - Kết hợp bằng **trọng số nghịch phương sai** (inverse variance weighting)
3. **TTC (Time-to-Collision)**: Hồi quy tuyến tính trên chuỗi thời gian cự ly (1.5s window, ≥ 4 mẫu)
4. **Cut-in Detection**: Phát hiện xe tạt đầu bằng vận tốc ngang chuẩn hóa theo bề rộng xe (> 0.02), kéo dài ≥ 3 frame
5. **Lead Vehicle Hysteresis**: Chỉ đổi lead vehicle khi xe mới gần hơn rõ rệt (> 2m) trong 5 frame liên tiếp

### 2.4. Yocto Project — Hệ Thống Hệ Điều Hành Nhúng Tùy Chỉnh (Chuyên Sâu)

Hệ thống ADAS trên Raspberry Pi 4 không sử dụng các hệ điều hành thông dụng như Raspberry Pi OS (Raspbian) hay Ubuntu Server, mà được **may đo độc quyền (custom-tailored)** từ mã nguồn bằng **Yocto Project (nhánh Scarthgap 5.0 LTS)**. Đây là tiêu chuẩn công nghiệp trong ngành ô tô (Automotive Grade Linux - AGL) nhằm đảm bảo hệ thống có độ tin cậy tuyệt đối, tối ưu hóa phần cứng và khởi động theo thời gian thực.

```
┌───────────────────────────────────────────────────────────────────────────┐
│                          ADAS Yocto Architecture                          │
├───────────────────────────────────────────────────────────────────────────┤
│ [Applications & HMI]     adas-app (Qt5 QML Kiosk, C++ Pipeline, ONNX)     │
│ [System Services]        systemd, hostapd (Hotspot AP), udev (Device maps)│
│ [Frameworks & Libs]      Qt5 (linuxfb), OpenCV 4.x, GStreamer 1.22, ORT   │
│ [Board Support (BSP)]    meta-raspberrypi (BCM2711, VC4 GPU, DTBO Overlays)│
│ [Custom Linux Kernel]    linux-raspberrypi (fbtft ILI9486, Touch, CAN Bus)│
│ [Base OS & Toolchain]    Poky Scarthgap 5.0 LTS (glibc, busybox, aarch64) │
└───────────────────────────────────────────────────────────────────────────┘
```

---

#### 2.4.1. Lý do chọn Yocto Project cho Hệ thống ADAS Ô tô

So sánh thực tế giữa việc dùng OS dựng sẵn và Yocto trong dự án:

| Tiêu chí | Raspberry Pi OS / Ubuntu | Yocto Project (Dự án ADAS) | Lợi ích trong ADAS |
|----------|--------------------------|----------------------------|-------------------|
| **Dung lượng hệ điều hành** | ~4 GB - 8 GB (rất nhiều gói thừa) | ~800 MB - 1.2 GB (thuần nhúng) | Giảm thời gian đọc thẻ nhớ, tăng tốc độ boot |
| **Window System** | X11 / Wayland / Desktop GUI | **Không có X11/Wayland** (Strip hoàn toàn) | Tiết kiệm 300MB RAM, giải phóng GPU/CPU cho AI |
| **Giao diện hiển thị** | Cửa sổ Desktop thông thường | **Direct Linux Framebuffer (`linuxfb`)** | Khởi động thẳng vào ứng dụng Kiosk, không lộ màn hình desktop |
| **Quản lý thiết bị ngoại vi** | Driver động, thiết bị gán ngẫu nhiên | **Udev rule định danh cứng** (`/dev/fb-lcd`, `/dev/adas-cam`) | Camera, màn hình luôn hoạt động đúng cổng khi khởi động xe |
| **Kernel & Trình điều khiển** | Kernel tổng quát | **Kernel rút gọn + Driver chuyên dụng** | Tích hợp sẵn `fbtft` (LCD SPI), `ads7846` (Touch), `can-bus` |
| **Độ tin cậy (Automotive Grade)** | Dễ lỗi file system khi tắt nguồn đột ngột | Phân vùng tối ưu, hỗ trợ **Hardware Watchdog** | Đảm bảo an toàn khi rút chìa khóa xe đột ngột |
| **Tính tái tạo (Reproducibility)** | Cài đặt bằng `apt` dễ xung đột phiên bản | **Ghim cứng commit hash** qua `layers.lock` | Build ở bất kỳ máy tính nào cũng ra kết quả giống hệt 100% |

---

#### 2.4.2. Cấu trúc Phân tầng Layer (`bblayers.conf` & `layers.lock`)

Yocto tổ chức mã nguồn theo các **Layers (Lớp)** xếp chồng lên nhau. Cấu hình được khai báo trong [`build/conf/bblayers.conf`](file:///home/hoang/demo/yocto-adas/build/conf/bblayers.conf):

```python
# Danh sách Layers trong dự án ADAS
BBLAYERS ?= " \
  ${BSPDIR}/sources/poky/meta \
  ${BSPDIR}/sources/poky/meta-poky \
  ${BSPDIR}/sources/meta-openembedded/meta-oe \
  ${BSPDIR}/sources/meta-openembedded/meta-python \
  ${BSPDIR}/sources/meta-openembedded/meta-networking \
  ${BSPDIR}/sources/meta-openembedded/meta-multimedia \
  ${BSPDIR}/sources/meta-raspberrypi \
  ${BSPDIR}/sources/meta-qt5 \
  ${BSPDIR}/sources/meta-adas \
"
```

##### Vai trò và nguồn gốc của từng Layer:
1. **`poky/meta` & `poky/meta-poky`**:
   - Cung cấp OpenEmbedded-Core (OE-Core), công cụ BitBake, thư viện chuẩn C (glibc), trình biên dịch GCC đa nền tảng và các lệnh hệ thống nhúng cơ sở.
2. **`meta-openembedded`** (Tập hợp 4 sub-layers thiết yếu):
   - `meta-oe`: Cung cấp các thư viện C/C++ bổ sung, công cụ benchmark, chẩn đoán phần cứng (`can-utils`, `fbset`, `spidev-test`).
   - `meta-python`: Runtime Python 3 và các module tính toán khoa học (`python3-numpy`, `python3-opencv`).
   - `meta-networking`: Hạ tầng mạng nâng cao, dịch vụ phát Access Point Wi-Fi (`hostapd`, `wpa-supplicant`).
   - `meta-multimedia`: Nền tảng đa phương tiện GStreamer 1.22, codec video, plugin V4L2 xử lý camera.
3. **`meta-raspberrypi`**:
   - Board Support Package (BSP) chính thức cho phần cứng Raspberry Pi 4 Model B (SoC Broadcom BCM2711).
   - Quản lý bootloader firmware (`bootcode.bin`, `start4.elf`), Kernel `linux-raspberrypi`, và các file cấu hình Device Tree (`.dtb`, `.dtbo`).
4. **`meta-qt5`**:
   - Cung cấp toàn bộ hệ sinh thái Qt 5 (QtBase, QtDeclarative/QML, QtQuickControls2, QtGraphicalEffects).
   - Cung cấp class `cmake_qt5.bbclass` hỗ trợ biên dịch chéo (cross-compile) các dự án CMake sử dụng Qt5 cho ARM.
5. **`meta-adas` (Custom Layer - Độ ưu tiên cao nhất: `PRIORITY = 10`)**:
   - Layer do nhóm phát triển tự viết, chứa toàn bộ "linh hồn" của dự án: công thức tạo hệ điều hành (`adas-image`), ứng dụng HMI (`adas-app`), engine AI (`onnxruntime`), cấu hình thiết bị (`adas-base-config`), và Kernel patch cho màn hình cảm ứng SPI.

##### Cơ chế khóa phiên bản (`layers.lock`):
Để đảm bảo bản build có tính tái lập tuyệt đối (reproducible build) trong chuẩn ô tô, toàn bộ các layer thượng tầng được ghim chính xác mã commit hash tại branch `scarthgap` (5.0 LTS) thông qua file [`layers.lock`](file:///home/hoang/demo/yocto-adas/layers.lock):
- `poky`: commit `4fb7016a07507683359ebd620f1951fd5ea44bfa`
- `meta-raspberrypi`: commit `018d44467c4f09eb63f8ea5e86e85d755250cf89`
- `meta-openembedded`: commit `0f00f8b9a21950640da8c5707343e5540133f86e`
- `meta-qt5`: commit `916d37e38077850ff5a0ac4fce6f2a55ba5b2a86`

Script [`clone_layers.sh`](file:///home/hoang/demo/yocto-adas/clone_layers.sh) tự động hóa việc tải và kiểm tra toàn bộ các layer này vào thư mục `sources/`.

---

#### 2.4.3. Cấu hình Toàn Cục Hệ Thống ([`build/conf/local.conf`](file:///home/hoang/demo/yocto-adas/build/conf/local.conf))

File `local.conf` là trung tâm chỉ huy của BitBake, định hình toàn bộ tham số phần cứng, tính năng bản phân phối và tối ưu hóa hệ thống:

```ini
# --- 1. Mục tiêu phần cứng & Kiến trúc CPU ---
MACHINE      = "raspberrypi4-64"
DISTRO       = "poky"
DEFAULTTUNE  = "cortexa72"
PACKAGE_CLASSES = "package_ipk"
INIT_MANAGER = "systemd"

# --- 2. Tinh gọn tính năng hệ điều hành (Distro Features) ---
DISTRO_FEATURES:append = " wifi bluetooth"
DISTRO_FEATURES:remove = "x11 wayland vulkan"
LICENSE_FLAGS_ACCEPTED += "synaptics-killswitch commercial"

# --- 3. Phần cứng Raspberry Pi 4 & Màn hình SPI LCD MPI3501 ---
GPU_MEM              = "64"
DISABLE_RPI_BOOT_LOGO = "1"
DISABLE_SPLASH       = "1"
BOOT_DELAY           = "0"
BOOT_DELAY_MS        = "0"
ENABLE_SPI_BUS       = "1"
ENABLE_I2C           = "1"
ENABLE_UART          = "1"

RPI_KERNEL_DEVICETREE_OVERLAYS:append = " overlays/piscreen.dtbo overlays/piscreen2r.dtbo"
RPI_EXTRA_CONFIG = "dtoverlay=piscreen,speed=32000000,rotate=90,fps=20"
CMDLINE_DEBUG = "audit=0 quiet loglevel=3"

# --- 4. Tùy biến thư viện (Package Configs) ---
PACKAGECONFIG:append:pn-opencv = " gstreamer v4l python3 jpeg png eigen"
PACKAGECONFIG:append:pn-qtbase = " linuxfb fontconfig"
PACKAGECONFIG:append:pn-gstreamer1.0-plugins-good = " v4l2 jpeg"
PACKAGECONFIG:remove:pn-gstreamer1.0-plugins-bad = "vulkan"
```

##### Giải thích chi tiết các thiết lập cốt lõi:
1. **`MACHINE = "raspberrypi4-64"` & `DEFAULTTUNE = "cortexa72"`**:
   - Chỉ thị BitBake biên dịch hệ thống chạy ở chế độ **AArch64 (ARM 64-bit)** hoàn toàn.
   - `DEFAULTTUNE = "cortexa72"` ép trình biên dịch GCC sinh mã nhị phân khai thác tối đa tập lệnh ARMv8-A, các thanh ghi vector 128-bit **NEON SIMD** và bộ hướng dẫn tính toán dấu phẩy động của 4 lõi Broadcom BCM2711.
2. **`INIT_MANAGER = "systemd"` & `PACKAGE_CLASSES = "package_ipk"`**:
   - `systemd` cung cấp khả năng khởi động song song các dịch vụ, quản lý tiến trình kiosk theo cgroup, tích hợp watchdog và socket activation.
   - `package_ipk` (OPKG): Định dạng gói phần mềm nhúng tối ưu dung lượng và tốc độ giải nén cao hơn so với `.rpm` hay `.deb`.
3. **Lược bỏ `x11`, `wayland`, `vulkan` (`DISTRO_FEATURES:remove`)**:
   - Giúp loại bỏ hàng trăm gói phụ thuộc nặng nề (Xorg server, Wayland compositor, Mesa Vulkan driver). Điều này không chỉ tiết kiệm hàng gigabyte bộ nhớ build mà còn ngăn chặn các tiến trình đồ họa trung gian gây trễ (latency) cho hệ thống HUD.
4. **Cấu hình Màn hình LCD SPI TFT MPI3501 (3.5 inch, 480×320, ILI9486 + XPT2046)**:
   - `ENABLE_SPI_BUS = "1"`: Kích hoạt bộ điều khiển phần cứng SPI trên SoC BCM2711 qua chân GPIO.
   - `RPI_KERNEL_DEVICETREE_OVERLAYS`: Nạp Device Tree Overlay `piscreen.dtbo`.
   - `RPI_EXTRA_CONFIG = "dtoverlay=piscreen,speed=32000000,rotate=90,fps=20"`: Ép xung giao tiếp SPI lên **32 MHz**, xoay góc 90° (landscape 480×320), khóa tốc độ quét 20 FPS phù hợp với băng thông bus SPI.
5. **Tối ưu hóa GPU & Fast Boot**:
   - `GPU_MEM = "64"`: Chỉ cấp 64 MB cho VC4 GPU (vừa đủ decode camera JPEG), dành trọn vẹn ~3.9 GB RAM còn lại cho việc suy luận mô hình Deep Learning và đệm frame.
   - `DISABLE_RPI_BOOT_LOGO = "1"`, `DISABLE_SPLASH = "1"`, `BOOT_DELAY = "0"`, `CMDLINE_DEBUG = "audit=0 quiet loglevel=3"`: Tắt logo 4 quả dâu, tắt màn hình chờ, loại bỏ độ trễ bootloader và chặn log audit của kernel xuất ra màn hình console, tạo trải nghiệm khởi động sạch sẽ và chuyên nghiệp.

---

#### 2.4.4. Tùy biến Kernel Linux & Device Tree

Nằm trong thư mục [`recipes-kernel/`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-kernel/) và [`recipes-bsp/`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-bsp/):

1. **Kernel Config Fragment ([`adas-display.cfg`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-kernel/linux/files/adas-display.cfg))**:
   Kernel của Raspberry Pi được vá bổ sung các driver quan trọng thông qua file `linux-raspberrypi_%.bbappend`:
   ```ini
   # 1. Driver hiển thị Framebuffer màn hình TFT qua SPI
   CONFIG_STAGING=y
   CONFIG_FB=y
   CONFIG_FB_TFT=m
   CONFIG_FB_TFT_ILI9486=m
   CONFIG_FRAMEBUFFER_CONSOLE=y
   CONFIG_FRAMEBUFFER_CONSOLE_ROTATION=y

   # 2. Driver cảm ứng điện trở SPI (Touch XPT2046)
   CONFIG_TOUCHSCREEN_ADS7846=m
   CONFIG_INPUT_EVDEV=y

   # 3. Giao thức Mạng Ô tô SocketCAN (kết nối ECU / OBD-II)
   CONFIG_CAN=m
   CONFIG_CAN_RAW=m
   CONFIG_CAN_BCM=m
   CONFIG_CAN_GW=m

   # 4. Driver Camera USB UVC (Logitech C270 / Webcams)
   CONFIG_USB_VIDEO_CLASS=m
   CONFIG_MEDIA_USB_SUPPORT=y
   CONFIG_V4L_PLATFORM_DRIVERS=y
   ```
2. **Cấu hình Boot Console ([`rpi-cmdline.bbappend`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-bsp/bootfiles/rpi-cmdline.bbappend))**:
   - Thêm `console=tty1 consoleblank=0` vào `cmdline.txt` để màn hình TFT SPI nhận diện làm console hiển thị log hệ thống, đồng thời vô hiệu hóa tính năng tự động tắt màn hình (screen blanking) sau thời gian chờ.

---

#### 2.4.5. Phân Tích Chi Tiết Từng Công Thức (Recipes) Trong `meta-adas`

`meta-adas` là layer độc quyền gồm 5 recipe chính, chịu trách nhiệm xây dựng toàn bộ hệ thống từ kernel đến ứng dụng:

```
sources/meta-adas/
├── conf/layer.conf                                # Cấu hình độ ưu tiên và tương thích layer
├── recipes-bsp/bootfiles/rpi-cmdline.bbappend     # Tùy biến tham số boot cmdline.txt
├── recipes-kernel/linux/                          # Tùy biến Kernel module (LCD, Touch, CAN)
│   ├── linux-raspberrypi_%.bbappend
│   └── files/adas-display.cfg
├── recipes-ml/onnxruntime/                        # Recipe đóng gói ONNX Runtime NEON
│   └── onnxruntime_1.18.1.bb
├── recipes-core/
│   ├── images/adas-image.bb                       # Recipe tạo RootFS Image hoàn chỉnh
│   └── adas-base-config/                          # Cấu hình phần cứng, mạng, udev
│       ├── adas-base-config_1.0.bb
│       └── files/ (90-adas.rules, hostapd.conf, 25-wlan0.network, 10-watchdog.conf, ...)
└── recipes-apps/adas-app/                         # Recipe build ứng dụng C++ Qt5 ADAS
    ├── adas-app_1.0.bb
    └── files/ (adas.service, adas-launch.sh, adas.env, adas-app mã nguồn C++)
```

##### 1. `recipes-core/images/adas-image.bb` (Hệ điều hành tổng thể)
Kế thừa từ `core-image-base.bb`, tập hợp toàn bộ các gói phần mềm cần thiết vào một ảnh đĩa duy nhất:
- **Core Base**: `kernel-modules`, `adas-base-config`, `openssh`, `openssh-sftp-server`.
- **Ứng dụng ADAS**: `adas-app`, `onnxruntime`.
- **Qt5 GUI Stack**: `qtbase`, `qtbase-plugins`, `qtdeclarative`, `qtdeclarative-qmlplugins`, `qtquickcontrols2`, `qtquickcontrols2-qmlplugins`, `qtgraphicaleffects-qmlplugins`, `fontconfig`, **`ttf-dejavu-sans`** (sửa lỗi thiếu font chữ hiển thị giao diện HUD).
- **Multimedia & Thị giác máy**: `opencv`, `gstreamer1.0`, `gstreamer1.0-plugins-base-meta`, `gstreamer1.0-plugins-good-meta`, `gstreamer1.0-plugins-bad-meta`, `gstreamer1.0-libav`, `python3-opencv`, `python3-numpy`.
- **Công cụ chẩn đoán & Phần cứng (Diagnostic)**: `v4l-utils` (test camera), `i2c-tools`, `can-utils` (test mạng CAN), `htop`, `evtest` (test cảm ứng), `fbset` (test framebuffer), `spidev-test` (test bus SPI).
- **Hạ tầng Mạng & Wi-Fi Access Point**: `wpa-supplicant`, `hostapd`, `iw`, `rfkill`, `linux-firmware-rpidistro-bcm43455` (driver firmware chính thức cho chip Wi-Fi Broadcom BCM43455 trên Pi 4).

##### 2. `recipes-apps/adas-app/adas-app_1.0.bb` (Biên dịch ứng dụng HMI C++)
- Kế thừa các class: `inherit cmake_qt5 systemd pkgconfig`.
- **Tối ưu hóa phần cứng ARMv8 Cortex-A72**:
  ```bitbake
  TARGET_CXXFLAGS:append = " -march=armv8-a+simd -mtune=cortex-a72 -O3 -ffast-math"
  ```
  Tham số `-O3` kích hoạt mức tối ưu code tối đa, `-ffast-math` tăng tốc các phép tính lượng giác/đại số trong thuật toán RANSAC và Kalman Filter, `-mtune=cortex-a72` cấu hình pipeline chỉ lệnh tối ưu cho CPU Pi 4.
- **Quy trình đóng gói `do_install:append()`**:
  - Đóng gói file thực thi nhị phân `/usr/bin/adas_pi4`.
  - Copy trọng số mô hình AI `/opt/adas/models/yolopv2_192x320_int8.onnx`.
  - Cài đặt kịch bản khởi động Kiosk `/usr/libexec/adas/adas-launch.sh`.
  - Cài đặt file cấu hình môi trường đồ họa `/etc/adas/adas.env`.
  - Tự động kích hoạt dịch vụ chạy nền theo chuẩn ô tô: `SYSTEMD_SERVICE:${PN} = "adas.service"`, `SYSTEMD_AUTO_ENABLE:${PN} = "enable"`.

##### 3. `recipes-ml/onnxruntime/onnxruntime_1.18.1.bb` (Đóng gói ONNX Runtime NEON)
- Thay vì biên dịch mã nguồn ONNX Runtime từ C++ (vốn mất từ 6 đến 12 giờ trên máy trạm và dễ phát sinh lỗi xung đột submodules đa nền tảng), dự án áp dụng kỹ thuật đóng gói **Prebuilt Official AArch64 Binary** trực tiếp từ GitHub Releases của Microsoft (`onnxruntime-linux-aarch64-1.18.1.tgz`).
- Cấu hình vô hiệu hóa bước compile thông thường:
  ```bitbake
  do_configure[noexec] = "1"
  do_compile[noexec]   = "1"
  INHIBIT_PACKAGE_STRIP = "1"
  INSANE_SKIP:${PN} += "ldflags already-stripped"
  ```
- File `.so` và headers được cài đặt chuẩn vào `${libdir}` và `${includedir}/onnxruntime` của sysroot, cho phép `adas-app` liên kết động (dynamic linking) ổn định, khai thác trọn vẹn thư viện tăng tốc NEON SIMD của ARM.

##### 4. `recipes-core/adas-base-config/adas-base-config_1.0.bb` (Cấu hình Nền tảng Thiết bị)
Cung cấp các file cấu hình vận hành cốt lõi:
- **Định danh Thiết bị Udev ([`90-adas.rules`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-core/adas-base-config/files/90-adas.rules))**:
  ```udev
  # Định danh màn hình SPI Framebuffer thành /dev/fb-lcd
  SUBSYSTEM=="graphics", KERNEL=="fb[0-9]*", ATTR{name}=="*ili9486*|*piscreen*|*fbtft*|*ili9341*|*fb_*", SYMLINK+="fb-lcd"

  # Định danh cảm ứng điện trở thành /dev/input/touch-lcd
  SUBSYSTEM=="input", KERNEL=="event[0-9]*", ATTRS{name}=="*ADS7846*|*XPT2046*|*Goodix*|*piscreen*", SYMLINK+="input/touch-lcd"

  # Tự động gán Camera USB index 0 hoặc Logitech C270 thành /dev/adas-cam
  SUBSYSTEM=="video4linux", KERNEL=="video[0-9]*", SUBSYSTEMS=="usb", ATTR{index}=="0", SYMLINK+="adas-cam"
  SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="0825", ATTR{index}=="0", SYMLINK+="adas-cam"
  ```
  Nhờ có udev rule này, dù Linux cắm bao nhiêu camera hay màn hình thì phần mềm ADAS luôn trỏ đúng `/dev/fb-lcd` và `/dev/adas-cam`.
- **Mạng Wi-Fi Access Point ([`hostapd.conf`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-core/adas-base-config/files/hostapd.conf) & [`25-wlan0.network`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-core/adas-base-config/files/25-wlan0.network))**:
  - Tự động cấu hình Pi 4 phát ra một mạng Wi-Fi riêng biệt: SSID `pi4`, mật khẩu `DOI_MAT_KHAU_NAY`, chuẩn bảo mật WPA2-PSK trên kênh 7.
  - Tích hợp DHCP Server cấp phát IP trong dải `192.168.4.1/24`.
  - **Lợi ích**: Kỹ sư kiểm thử chỉ cần mang laptop ngồi trong xe hơi, kết nối vào Wi-Fi `pi4`, mở trình duyệt truy cập `http://192.168.4.1:8080/` là có thể xem trực tiếp video overlay AI, telemetry, hoặc upload video test mà không cần dây cáp mạng hay router phụ trợ.
- **Bảo vệ hệ thống ([`10-watchdog.conf`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-core/adas-base-config/files/10-watchdog.conf))**:
  - Khai báo watchdog phần cứng của BCM2711, sẵn sàng kích hoạt để tự động reset phần cứng nếu phát hiện hệ điều hành bị treo quá 15 giây.

---

#### 2.4.6. Cơ Chế Khởi Động Kiosk Mode Ô Tô Độc Quyền

Hệ thống được thiết kế theo mô hình **Automotive Kiosk Mode**, khởi động tự động không cần người dùng can thiệp:

```mermaid
graph TD
    A[Power On / Bootloader] --> B[Linux Kernel Init]
    B --> C[systemd Target: multi-user.target]
    C --> D[adas.service Kiosk Service]
    D --> E[Exec: adas-launch.sh]
    E --> F[Scan sysfs & Bind /dev/fb-lcd]
    E --> G[Scan & Bind /dev/adas-cam]
    E --> H[Set CPU Governor: performance]
    E --> I[Set QT_QPA_PLATFORM=linuxfb]
    E --> J[Exec: /usr/bin/adas_pi4]
    J --> K[LCD Display HUD + HTTP Web Server :8080]
```

##### 1. Dịch vụ hệ thống ([`adas.service`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas.service))
- Thiết lập `Conflicts=getty@tty1.service`: Tắt hoàn toàn màn hình nhắc đăng nhập (login prompt) của Linux trên `tty1` để ngăn chặn việc chữ console vẽ đè lên giao diện Qt QML.
- Thiết lập `Nice=-5`: Gán độ ưu tiên lịch trình CPU cao hơn các tiến trình hệ thống thông thường.
- Thiết lập `RuntimeDirectory=adas` và `Environment="XDG_RUNTIME_DIR=/run/adas"`: Tạo thư mục runtime độc lập, đúng chuẩn đồ họa nhúng.
- Tự động hồi sinh khi có sự cố: `Restart=on-failure`, `RestartSec=2`.

##### 2. Kịch bản tiền xử lý phần cứng ([`adas-launch.sh`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-launch.sh))
Trước khi ứng dụng C++ chạy, kịch bản shell này thực hiện hàng loạt bước kiểm tra thông minh:
1. **Dò tìm Framebuffer LCD**: Quét `/sys/class/graphics/fb*`, tìm driver có tên `piscreen`, `ili9486`, hoặc `fbtft`. Nếu tìm thấy sẽ link tới `/dev/fb-lcd`. Nếu không, tự động fallback về `/dev/fb0`.
2. **Dò tìm Camera**: Quét các node Video4Linux gắn qua USB, kiểm tra cờ hỗ trợ `Video Capture`. Nếu không có camera thật, script tự động export cờ `ADAS_CAMERA_MISSING=1` để ứng dụng chuyển sang chế độ mô phỏng (demo mode).
3. **Cấu hình xung nhịp CPU**:
   ```sh
   for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do
       echo performance > "$g"
   done
   ```
   Ép cả 4 nhân Cortex-A72 chạy cố định ở xung nhịp tối đa (1.5 GHz - 1.8 GHz), ngăn chặn việc CPU tự hạ xung (throttling) làm giật lag pipeline xử lý AI.
4. **Kiểm tra Model Trọng số (Phát hiện lỗi Git LFS)**:
   Nếu file `yolopv2_192x320_int8.onnx` có dung lượng < 1000 bytes (chứng tỏ chỉ là con trỏ Git LFS chưa tải ruột file), script sẽ cảnh báo và kích hoạt cờ `ADAS_NO_MODEL=1` để bảo vệ ứng dụng không bị crash.
5. **Khởi chạy ứng dụng**:
   Xuất biến đồ họa `export QT_QPA_PLATFORM="linuxfb:fb=${FB_DEV}:size=480x320:mmSize=73x49"` và `exec /usr/bin/adas_pi4 --models /opt/adas/models`.

##### 3. Biến môi trường đồ họa ([`adas.env`](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas.env))
- `QT_QUICK_BACKEND=software`: Sử dụng Software Renderer của Qt Quick để vẽ QML trực tiếp vào bộ nhớ Framebuffer CPU, loại bỏ sự phụ thuộc vào EGL/OpenGL ES vốn không ổn định trên các màn hình hiển thị qua bus SPI.
- `QSG_RENDER_LOOP=basic`: Vòng lặp render đơn giản, tránh xung đột bất đồng bộ trên màn hình nhúng.
- `QT_FONT_DPI=96`: Khóa tỷ lệ điểm ảnh DPI chuẩn để các thành phần text HUD không bị co giãn méo mó trên màn hình nhỏ 3.5 inch.

---

#### 2.4.7. Chu Trình Build, Nạp Thẻ Nhớ & Triển Khai Nóng (Live Deploy)

Dự án thiết lập quy trình phát triển và triển khai khép kín từ máy trạm x86 sang xe:

##### Bước 1: Khởi tạo và Biên dịch toàn bộ Hệ thống (Full Build)
```bash
# 1. Tải toàn bộ upstream layers chuẩn nhánh Scarthgap
./clone_layers.sh

# 2. Khởi tạo môi trường BitBake
source sources/poky/oe-init-build-env build

# 3. Biên dịch toàn bộ hệ điều hành (Kernel + RootFS + Apps)
bitbake adas-image

# Kết quả đầu ra nằm tại:
# build/tmp/deploy/images/raspberrypi4-64/adas-image-raspberrypi4-64.rootfs.wic.bz2
```

##### Bước 2: Nạp Hệ Điều Hành vào Thẻ Nhớ SD ([`flash_sd.sh`](file:///home/hoang/demo/yocto-adas/flash_sd.sh))
Thay vì dùng công cụ giao diện như BalenaEtcher, script `flash_sd.sh` tự động hóa việc xả nén và ghi đĩa trực tiếp với tốc độ cao:
```bash
sudo ./flash_sd.sh
# Lệnh thực thi: bzcat "$IMAGE" | dd of="$TARGET" bs=4M status=progress conv=fsync
```
Bản nạp hoàn tất chia thẻ nhớ thành 2 phân vùng chuẩn: phân vùng `boot` (FAT32 chứa firmware, device tree overlays và kernel image `Image`) và phân vùng `rootfs` (EXT4 chứa toàn bộ hệ điều hành và ứng dụng ADAS).

##### Bước 3: Cơ Chế Triển Khai Nóng Không Cần Tháo Thẻ Nhớ ([`deploy_to_pi.sh`](file:///home/hoang/demo/yocto-adas/deploy_to_pi.sh))
Trong quá trình tinh chỉnh thuật toán ADAS hoặc giao diện QML, việc tháo thẻ nhớ ra flash lại (mất 20 - 30 phút mỗi lần) là bất khả thi. Nhóm phát triển đã xây dựng cơ chế **Live Deploy qua mạng Wi-Fi Hotspot**:
```bash
./deploy_to_pi.sh
```
Quy trình thực thi bên trong `deploy_to_pi.sh`:
1. Kiểm tra kết nối tới Pi 4 qua địa chỉ IP `192.168.4.1` (hoặc biến môi trường `PI_IP`).
2. Biên dịch chéo mã nguồn C++ trên máy host x86 thông qua bộ công cụ SDK (`build-rpi4`).
3. Tạm dừng dịch vụ trên Pi: `ssh root@192.168.4.1 "systemctl stop adas.service"`.
4. Dùng `scp` đồng bộ file nhị phân mới `/usr/bin/adas_pi4`, giao diện `Main.qml`, script khởi chạy và mô hình ONNX sang Pi.
5. Cập nhật quyền thực thi và khởi động lại dịch vụ: `ssh root@192.168.4.1 "systemctl start adas.service"`.
6. Theo dõi ngay lập tức log khởi động: `ssh root@192.168.4.1 "journalctl -u adas.service -f"`.

Toàn bộ chu trình chỉnh sửa code → test thực tế trên xe chỉ mất **chưa đầy 10 giây**.

---

## 3. KIẾN TRÚC TỔNG QUAN HỆ THỐNG

### 3.1. Sơ đồ kiến trúc

```mermaid
graph TB
    subgraph "Raspberry Pi 4 (Yocto Linux)"
        subgraph "Core 0: Qt Main + GStreamer"
            A[main_qt.cpp] --> B[AdasController<br/>Qt Backend]
            B --> C[Main.qml<br/>HUD Display]
            C --> D[LCD TFT 3.5"<br/>MPI3501]
        end
        
        subgraph "Core 1: Fast Path"
            E[CameraWorker<br/>Thread] --> F[OpenCV LDW<br/>+ FCW mỗi frame]
            F --> G[PerceptionOutput]
        end
        
        subgraph "Core 2+3: Deep Path"
            H[ONNX Thread] --> I[YOLOPv2 INT8<br/>192×320]
            I --> J[OnnxFrameQueue]
        end
        
        subgraph "Network"
            K[MjpegServer<br/>:8080] --> L[Web Dashboard<br/>+ Upload Video]
        end
    end
    
    subgraph "PC Development"
        M[app_yolopv2.py<br/>Tkinter GUI] --> N[YOLOPv2 Engine<br/>ONNX/PyTorch]
        N --> O[ADASController<br/>Python]
    end
    
    E --> H
    G --> B
    G --> K
    J --> F
```

### 3.2. Kiến trúc Dual-Cadence Pipeline (Hybrid)

Đây là thiết kế cốt lõi của hệ thống trên Pi 4, giải quyết bài toán **real-time trên phần cứng hạn chế**:

| Path | Core | Tần suất | Nhiệm vụ | Latency |
|------|------|----------|-----------|---------|
| **Fast Path** | Core 1 | Mỗi frame (30 FPS) | OpenCV LDW + FCW (dùng cache ONNX) | ~8-12ms |
| **Deep Path** | Core 2+3 | Mỗi N frame (N=5) | YOLOPv2 ONNX INT8 inference | ~150-200ms |
| **Fusion** | Core 1 | Mỗi frame | Gộp kết quả ONNX cache vào fast path | ~1ms |

**Nguyên lý hoạt động:**
1. **Fast Path** (Core 1): Chạy thuật toán LDW + FCW thuần OpenCV mỗi frame, sử dụng kết quả detection/segmentation được cache từ ONNX
2. **Deep Path** (Core 2+3): Thread ONNX riêng, lấy frame từ `OnnxFrameQueue` (bounded queue, drop oldest), inference YOLOPv2, cache kết quả
3. **Fusion**: Fast Path merge kết quả ONNX mới nhất vào output hiện tại

### 3.3. Cấu trúc thư mục dự án

```
demo/
├── file/adas/                          # Phiên bản Python Desktop
│   ├── app_yolopv2.py                  # GUI Tkinter chính (1516 dòng)
│   ├── adas_algorithm.py               # Thuật toán ADAS core (1191 dòng)
│   ├── yolop_engine.py                 # YOLOPv2 inference engine
│   ├── test_algo.py                    # Smoke test tự động
│   ├── model/                          # Weights (yolopv2.pt, onnx)
│   └── utils/                          # Tiện ích (NMS, letterbox, ...)
│
└── yocto-adas/                         # Phiên bản Embedded (Raspberry Pi 4)
    ├── sources/
    │   ├── poky/                        # Yocto core (scarthgap)
    │   ├── meta-raspberrypi/            # BSP Pi4
    │   ├── meta-openembedded/           # Libraries
    │   ├── meta-qt5/                    # Qt 5 framework
    │   └── meta-adas/                   # ★ Custom layer
    │       ├── recipes-apps/adas-app/
    │       │   └── files/adas-app/
    │       │       ├── src/
    │       │       │   ├── main_qt.cpp         # Entry point
    │       │       │   ├── CameraWorker.h      # Pipeline chính (2082 dòng)
    │       │       │   ├── AdasController.h    # Qt backend
    │       │       │   ├── FrameProvider.h      # ImageProvider cho QML
    │       │       │   ├── MjpegServer.hpp      # HTTP streaming (673 dòng)
    │       │       │   └── yolopv2_engine.hpp   # C++ ONNX inference
    │       │       ├── qml/Main.qml            # HUD display
    │       │       └── models/                 # ONNX INT8 weights
    │       ├── recipes-core/
    │       │   ├── images/adas-image.bb        # Image recipe
    │       │   └── adas-base-config/           # Network, systemd
    │       ├── recipes-ml/onnxruntime/         # ONNX Runtime recipe
    │       ├── recipes-kernel/linux/           # Kernel config
    │       └── recipes-bsp/                    # Boot config
    ├── build/                           # Yocto build output
    ├── deploy_to_pi.sh                  # Live deploy qua SSH
    ├── convert_dequant.py               # Dequantize INT8 model
    ├── setup_laptop_build.sh            # Build trên laptop
    └── run_laptop.sh                    # Chạy thử trên x86
```

---

## 4. CHI TIẾT CÁC THÀNH PHẦN

### 4.1. YOLOPv2 Engine ([yolop_engine.py](file:///home/hoang/demo/file/adas/yolop_engine.py))

Engine suy luận đa nền tảng hỗ trợ:

| Backend | Định dạng | Mô tả |
|---------|-----------|-------|
| **ONNX Runtime** | `.onnx` | Hỗ trợ DML/CPU, INT8 quantization |
| **PyTorch** | `.pt` | JIT traced model, CUDA/CPU |

**Các model đã sử dụng:**
- `yolopv2.pt` — Full model PyTorch (CUDA, ~350MB)
- `yolopv2.onnx` — ONNX FP32 640×640
- `yolopv2_192x320.onnx` — ONNX FP32 thu nhỏ (siêu tốc)
- `yolopv2_192x320_int8.onnx` — **ONNX INT8 (~37MB)** — phiên bản tối ưu cho Pi 4

### 4.2. Thuật toán ADAS ([adas_algorithm.py](file:///home/hoang/demo/file/adas/adas_algorithm.py))

File cốt lõi chứa toàn bộ thuật toán, gồm 6 class chính:

| Class | Dòng | Chức năng |
|-------|------|-----------|
| `LaneDepartureWarning` | 101-479 | LDW: RANSAC, vanishing point, TLC, debounce |
| `SingleVehicleTracker` | 485-616 | Kalman 8D, cut-in detection, hysteresis |
| `MultiVehicleTracker` | 619-697 | SORT-like tracker (IoU + proximity matching) |
| `ForwardCollisionWarning` | 703-866 | FCW: distance estimation, TTC, lead selection |
| `ADASController` | 872-1065 | Điều phối LDW + FCW, render HUD overlay |
| `ADASAlgorithmPipeline` | 1086-1191 | Pipeline độc lập (auto-load weights, cadence) |

### 4.3. Ứng dụng Desktop ([app_yolopv2.py](file:///home/hoang/demo/file/adas/app_yolopv2.py))

Giao diện GUI đầy đủ trên PC bằng Tkinter + PySide6 (Qt/QML):
- **Dashboard chuyên nghiệp** với dark theme, sidebar điều khiển, telemetry gauge
- **Video player** với seek bar, pause/resume, open file/webcam
- **Chọn engine**: PyTorch CUDA / ONNX 640 / ONNX 192×320 / ONNX INT8
- **Toggle switches**: Drivable area, Lane lines, Vehicle detection, Tracking, Sound, LDW, FCW
- **HUD Cockpit** (Qt/QML embedded): Hiển thị tốc độ, khoảng cách, mức nguy cơ

### 4.4. Ứng dụng Embedded C++ ([CameraWorker.h](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app/src/CameraWorker.h))

Port toàn bộ thuật toán Python sang C++ cho Pi 4:
- **Thread affinity**: Pin Core 0 (Qt), Core 1 (Fast Path), Core 2+3 (ONNX)
- **GStreamer camera**: Auto-detect USB camera qua V4L2, MJPEG pipeline
- **Video source switching**: Webcam ↔ Video test qua HTTP API
- **MJPEG Server**: Embedded HTTP server phát stream video + overlay qua cổng 8080

### 4.5. Web Dashboard ([MjpegServer.hpp](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app/src/MjpegServer.hpp))

HTTP server nhúng trực tiếp trong ứng dụng C++:
- `/stream` — MJPEG live stream (RFC-compliant, boundary-based)
- `/upload` — Upload video test (atomic write, disk space check)
- `/api/source` — Chuyển đổi nguồn phát (camera/video)
- `/api/status` — Telemetry JSON (FPS, khoảng cách, frameSeq, health monitoring)

---

## 5. QUÁ TRÌNH PHÁT TRIỂN VÀ CÁC LỖI ĐÃ GẶP

### 5.1. Giai đoạn 1: Thiết lập Yocto Build System

> **Thời gian**: ~14/10/2026

#### Lỗi 1: Không tìm thấy `qt5-cmake.bbclass`
```
ERROR: ParseError at adas-app_1.0.bb:15: Could not inherit file classes/qt5-cmake.bbclass
```
- **Nguyên nhân**: Chưa clone layer `meta-qt5` vào thư mục sources, hoặc chưa thêm đường dẫn vào `bblayers.conf`.
- **Giải pháp**: Thêm `meta-qt5` vào [clone_layers.sh](file:///home/hoang/demo/yocto-adas/clone_layers.sh) và khai báo `${BSPDIR}/sources/meta-qt5` trong [bblayers.conf](file:///home/hoang/demo/yocto-adas/build/conf/bblayers.conf).

#### Lỗi 2: `qtbase-fonts` không tồn tại trong Scarthgap
```
ERROR: Nothing RPROVIDES 'qtbase-fonts'
```
- **Nguyên nhân**: Tên package `qtbase-fonts` của các phiên bản Yocto cũ (Dunfell/Kirkstone) đã bị tách và đổi tên trong nhánh Qt5 Scarthgap.
- **Giải pháp**: Thay thế `qtbase-fonts` bằng font TrueType mã nguồn mở `ttf-dejavu-sans` cùng với `fontconfig` trong file [adas-image.bb](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-core/images/adas-image.bb).

#### Lỗi 3: ONNX Runtime fetch checksum mismatch
```
ERROR: onnxruntime-1.18.1-r0 do_fetch: Checksum mismatch
```
- **Nguyên nhân**: File archive `.tgz` tải từ GitHub Release của Microsoft bị cập nhật hoặc hash trong recipe khai báo sai lệch.
- **Giải pháp**: Tính lại SHA256 chính xác (`c1dcd8ab29e8d227d886b6ee415c08aea893956acf98f0758a42a84f27c02851`) và cập nhật `SRC_URI[sha256sum]` trong [onnxruntime_1.18.1.bb](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-ml/onnxruntime/onnxruntime_1.18.1.bb).

#### Lỗi 3.1: BitBake QA Issue khi đóng gói binary prebuilt ONNX Runtime
```
ERROR: QA Issue: onnxruntime: Architecture of binaries was not correct / File already stripped
```
- **Nguyên nhân**: BitBake mặc định kiểm tra binary strip và so khớp cờ biên dịch (ldflags/strip check). Khi dùng prebuilt binary, QA check sẽ báo lỗi và dừng build.
- **Giải pháp**: Bổ sung các chỉ thị bỏ qua QA check trong recipe:
  ```bitbake
  INHIBIT_PACKAGE_STRIP = "1"
  INHIBIT_PACKAGE_DEBUG_SPLIT = "1"
  INSANE_SKIP:${PN} += "ldflags already-stripped"
  ```

#### Lỗi 3.2: Lỗi Git LFS làm rỗng file mô hình ONNX trong rootfs
- **Triệu chứng**: Khi boot vào Pi 4, ứng dụng crash ngay lập tức khi khởi tạo ONNX Session.
- **Nguyên nhân**: File mô hình `.onnx` được quản lý bằng Git LFS, khi clone không có `git lfs pull` nên file trên đĩa chỉ là một text pointer dung lượng 130 bytes thay vì file nhị phân 37MB.
- **Giải pháp**:
  - Chạy `git lfs pull` để tải đầy đủ weight mô hình.
  - Thêm cơ chế kiểm tra an toàn trong [adas-launch.sh](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-launch.sh): kiểm tra kích thước file mô hình, nếu `< 1000 bytes` thì cảnh báo và chuyển sang chế độ demo, bảo vệ ứng dụng không bị crash.

#### Lỗi 3.3: Màn hình console đăng nhập `getty@tty1` vẽ đè lên GUI Qt Kiosk
- **Triệu chứng**: Giao diện Qt QML trên màn hình LCD TFT thỉnh thoảng xuất hiện con trỏ nhấp nháy hoặc dòng nhắc đăng nhập `adas-pi4 login:`.
- **Nguyên nhân**: `systemd` mặc định kích hoạt dịch vụ console login `getty@tty1.service` trên framebuffer `fb0`/`fb1`.
- **Giải pháp**: Trong [adas.service](file:///home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas.service), khai báo `Conflicts=getty@tty1.service`, đồng thời trong `adas-launch.sh` tắt con trỏ console `echo 0 > /sys/class/graphics/fbcon/cursor_blink` và xóa màn hình tty1.

### 5.2. Giai đoạn 2: Debug Video Upload + Web Stream

> **Thời gian**: ~19/10/2026

#### Lỗi 4: Upload video lên web nhưng không hiển thị và không xử lý AI
- **Triệu chứng**: Trang web không hiển thị video sau khi upload, overlay AI không được vẽ
- **Nguyên nhân**: 
  - Luồng xử lý video upload không được kết nối đúng với pipeline AI
  - MJPEG server chưa nhận frame đã xử lý
- **Giải pháp**: 
  - Thiết kế lại `switchSource()` với `std::promise<bool>` để đồng bộ an toàn giữa các thread
  - Upload file sử dụng atomic write (temp file + rename) để tránh corrupt
  - Kết nối pipeline: `upload → switchSource("video:path") → CameraWorker mở file → inference → stream overlay`

#### Lỗi 5: Video bị giật frame, skip frame khi phân tách
- **Triệu chứng**: Phát video test bị giật, không mượt mà
- **Nguyên nhân**: Không có cơ chế điều tiết nhịp phát video theo thời gian thực
- **Giải pháp**: Thêm `next_video_frame_time` sử dụng `std::chrono::steady_clock` để đảm bảo phát đúng 30 FPS, với cơ chế bù trễ (nếu trễ > 100ms thì reset timer)

#### Lỗi 6: Kết nối SSH tới Pi bị hỏi xác nhận fingerprint
```
The authenticity of host '192.168.4.1' can't be established
```
- **Giải pháp**: Thêm `-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null` vào tất cả lệnh SSH/SCP trong [deploy_to_pi.sh](file:///home/hoang/demo/yocto-adas/deploy_to_pi.sh)

### 5.3. Giai đoạn 3: Tối ưu AI Model và Nhận dạng

> **Thời gian**: ~20-21/10/2026

#### Lỗi 7: Mô hình AI nhận diện xe phía trước sai tum lum
- **Triệu chứng**: Bounding box "nhảy" lung tung, phát hiện sai object, tracking không ổn định
- **Nguyên nhân ban đầu**: Sử dụng phương pháp Computer Vision truyền thống (OpenCV) để phát hiện xe → độ chính xác rất thấp
- **Giải pháp**: 
  - **Bỏ hoàn toàn phương pháp OpenCV truyền thống** cho phát hiện xe
  - Chuyển sang sử dụng **YOLOPv2 ONNX** cho tất cả các tác vụ nhận diện
  - Thêm **Kalman Filter 8D** để làm mượt trajectory
  - Thêm **hysteresis** cho lane classification (cần 3-4 frame liên tiếp để xác nhận)
  - Thêm **cut-in detection** chuẩn hóa theo bề rộng xe

#### Lỗi 8: Model INT8 cho kết quả khác với FP32
- **Nguyên nhân**: ONNX INT8 quantization sử dụng `ConvInteger` operator, cần dequantize đúng cách
- **Giải pháp**: Viết script [convert_dequant.py](file:///home/hoang/demo/yocto-adas/convert_dequant.py) để chuyển đổi `ConvInteger` → `Conv` tiêu chuẩn với weight đã dequantize, giữ nguyên accuracy

#### Lỗi 9: HUD hiển thị bị lộn xộn, chữ chồng lên nhau
- **Triệu chứng**: Các phần tử HUD trên LCD TFT bị đè lên nhau, khoảng cách hiển thị sai vị trí
- **Giải pháp**: 
  - Thiết kế lại layout `Main.qml` phù hợp LCD 480×320
  - Di chuyển tốc độ ra giữa, khoảng cách xuống dưới
  - Bỏ giới hạn tốc độ (không có nguồn dữ liệu)
  - Thêm icon xi nhan hai bên (tín hiệu từ OBD-II)

#### Lỗi 10: Giật frame trên Pi 4 khi chạy AI
- **Triệu chứng**: FPS rất thấp, frame bị giật mỗi khi ONNX inference chạy
- **Giải pháp**: 
  - Thiết kế **Hybrid Dual-Cadence Pipeline**: Fast Path (mỗi frame, 30 FPS) + Deep Path (mỗi 5 frame)
  - Pin thread vào core cụ thể: Core 0 (Qt), Core 1 (Fast Path), Core 2+3 (ONNX)
  - Sử dụng `OnnxFrameQueue` (bounded, drop oldest) để tránh backpressure
  - Resize video xuống 640px trước khi xử lý

#### Lỗi 11: Không load được Main.qml từ QRC
```
[ERROR] Khong the tai Main.qml tu QRC hoac bat ky duong dan nao!
```
- **Nguyên nhân**: File QML chưa được đóng gói đúng vào Qt Resource System
- **Giải pháp**: Sửa `qml.qrc` và `CMakeLists.txt` để include đúng path QML

#### Lỗi 12: Quay ngược màn hình HUD 180°
- **Yêu cầu**: LCD TFT gắn ngược trên kính lái xe (HUD reflection)
- **Giải pháp**: Cấu hình kernel `display_rotate=2` hoặc xoay trong Qt

### 5.4. Giai đoạn 4: Hoàn thiện và Tích hợp

> **Thời gian**: ~22/10/2026

#### Lỗi 13: Xi nhan nhấp nháy khi lệch làn (sai logic)
- **Nguyên nhân**: Xi nhan được kích hoạt bởi trạng thái lệch làn thay vì tín hiệu OBD-II thực
- **Giải pháp**: Tách biệt xi nhan — chỉ lấy từ cổng OBD-II, khi không đọc được OBD thì để tắt

#### Lỗi 14: Luồng AI gây giật frame trên trang theo dõi web
- **Nguyên nhân**: ONNX inference chạy trên cùng thread với stream output
- **Giải pháp**: Đảm bảo ONNX chạy trên thread riêng (Core 2+3), stream overlay chỉ sử dụng kết quả cache

---

## 6. MÔ HÌNH TỔNG QUÁT VÀ LUỒNG DỮ LIỆU

### 6.1. Luồng xử lý chính (Pi 4)

```mermaid
sequenceDiagram
    participant CAM as USB Camera<br/>(GStreamer)
    participant FP as Fast Path<br/>(Core 1)
    participant DP as Deep Path<br/>(Core 2+3)
    participant QT as Qt HUD<br/>(Core 0)
    participant WEB as Web Stream<br/>(:8080)

    CAM->>FP: Frame BGR (640×480, 30fps)
    
    Note over FP: Mỗi frame:
    FP->>FP: OpenCV LDW (lane mask cache)
    FP->>FP: OpenCV FCW (detection cache)
    
    Note over FP,DP: Mỗi 5 frame:
    FP->>DP: Push frame vào OnnxFrameQueue
    DP->>DP: YOLOPv2 INT8 Inference (~180ms)
    DP->>FP: Cache: detections + da_mask + ll_mask
    
    FP->>FP: Fusion (merge ONNX cache)
    FP->>QT: PerceptionOutput → QMetaObject::invokeMethod
    FP->>WEB: Overlay frame → MJPEG stream
    QT->>QT: Update Main.qml HUD
```

### 6.2. Luồng xử lý chính (PC Desktop)

```mermaid
sequenceDiagram
    participant SRC as Video/Webcam
    participant ENG as YOLOPv2 Engine
    participant ALGO as ADASController
    participant GUI as Tkinter GUI
    participant HUD as Qt/QML HUD

    SRC->>ENG: Frame BGR
    ENG->>ENG: Inference (ONNX/PyTorch)
    ENG->>ALGO: da_mask, ll_mask, vehicle_dets
    ALGO->>ALGO: LDW.process() → lane result
    ALGO->>ALGO: FCW.process() → threat result  
    ALGO->>ALGO: render_hud() → annotated frame
    ALGO->>GUI: Display on Canvas
    ALGO->>HUD: Update ADASBackend properties
```

---

## 7. KẾT QUẢ ĐẠT ĐƯỢC

### 7.1. Hiệu năng

| Metric | PC (GTX 1060) | Raspberry Pi 4 |
|--------|---------------|----------------|
| **FPS tổng** | 25-40 FPS | 20-25 FPS |
| **YOLOPv2 latency** | ~15ms (ONNX) | ~180ms (INT8, cadence 5) |
| **LDW + FCW** | ~3ms | ~8-12ms |
| **Model size** | ~350MB (.pt) | **37MB** (INT8) |
| **Resolution** | 720p/1080p | 640×480 |

### 7.2. Smoke Test ([test_algo.py](file:///home/hoang/demo/file/adas/test_algo.py))

Test tự động trên 600 frame video chuẩn:
- ✅ Mất vạch làn < 30% số frame
- ✅ Báo nguy hiểm ảo < 20% số frame
- ✅ Lead vehicle đổi ID < 3 lần (tracking ổn định)

### 7.3. Tính năng hoàn thiện

- [x] **LDW**: Cảnh báo lệch làn với RANSAC + TLC + debounce
- [x] **FCW**: Cảnh báo va chạm với Kalman tracking + TTC + cut-in
- [x] **HUD**: Giao diện cockpit trên LCD TFT 3.5" (Qt/QML)
- [x] **Web Dashboard**: Live stream + upload video + API status
- [x] **Yocto Image**: Linux nhúng tùy chỉnh, systemd kiosk, auto-start
- [x] **Live Deploy**: SSH deploy không cần tháo thẻ nhớ
- [x] **Desktop App**: GUI đầy đủ trên PC với Tkinter + Qt

---

## 8. ĐÁNH GIÁ VÀ HƯỚNG PHÁT TRIỂN

### 8.1. Điểm mạnh
- **Kiến trúc Hybrid Dual-Cadence** giải quyết triệt để bài toán real-time trên SBC giá rẻ
- **Multi-task model** (YOLOPv2) tiết kiệm tài nguyên so với chạy nhiều model riêng lẻ
- **Full-stack**: Từ AI model → Algorithm → Embedded OS → HUD → Web Dashboard
- **INT8 quantization** giảm model xuống 37MB mà vẫn giữ accuracy

### 8.2. Hạn chế
- Chưa có nguồn **tốc độ xe thật** (CAN bus / GPS / Optical Flow) → tốc độ hiển thị = 0
- **TTC** phụ thuộc vào distance estimation từ monocular camera → sai số ở khoảng cách xa
- **YOLOPv2 INT8** trên ARM CPU vẫn chậm (~180ms) → cần NPU/GPU accelerator cho production
- Chưa tích hợp **OBD-II** cho xi nhan, RPM, tốc độ thực

### 8.3. Hướng phát triển
1. Tích hợp **CAN bus / OBD-II** qua ELM327 Bluetooth
2. Sử dụng **Coral Edge TPU** hoặc **Hailo-8** để giảm inference xuống < 20ms
3. Thêm **Traffic Sign Recognition (TSR)** — nhận dạng biển báo tốc độ
4. Phát triển **stereo camera** để ước lượng khoảng cách chính xác hơn
5. Tích hợp **audio warning** qua speaker/buzzer GPIO

---

> **Tổng kết**: Dự án đã xây dựng thành công một hệ thống ADAS prototype hoàn chỉnh từ phần mềm (AI + Algorithm) đến phần cứng (Embedded Linux + HUD), trải qua 14+ lỗi kỹ thuật được giải quyết trong quá trình phát triển, từ build system Yocto, web streaming, đến tối ưu AI model cho ARM.
