# Trang 05 — Embedded Linux & Yocto

[← Trang trước: C++ & Qt](04_CPP_VA_QT.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Phần cứng →](06_PHAN_CUNG.md)

> **Câu hỏi của trang này:** Raspberry Pi cần một hệ điều hành. Vì sao dự án không cài sẵn Raspberry Pi OS mà tự **"may"** một hệ điều hành riêng, và may bằng cách nào?

---

## 1. Ý tưởng đời thường

- **Raspberry Pi OS** giống **áo may sẵn ngoài chợ**: mặc được ngay, nhưng rộng thùng thình — có desktop, trình duyệt, game, hàng trăm thứ không dùng. Boot chậm, tốn RAM, nhiều thứ có thể hỏng.
- **Yocto** giống **thợ may đo**: bạn đưa số đo (công thức), thợ may đúng một chiếc áo vừa khít: chỉ có Linux, driver màn hình, camera, Qt, OpenCV, ONNX Runtime và app ADAS. Không thừa gì.

Với thiết bị gắn trên ô tô, điều đó quan trọng: **boot nhanh**, **ít thứ để hỏng**, và **build lại được y hệt** sau 5 năm.

---

## 2. Khái niệm cốt lõi

### 2.1. Embedded Linux
Linux chạy trong một thiết bị **chuyên dụng** (router, TV, ô tô) thay vì máy tính đa năng. Người dùng không cài app, không có bàn phím — thiết bị bật lên là làm đúng một việc.

### 2.2. Các thành phần của một hệ Linux
| Thành phần | Vai trò | Ví dụ đời thường |
|---|---|---|
| Bootloader | Khởi động phần cứng, nạp kernel | Người mở cửa nhà máy buổi sáng |
| Kernel | Lõi điều khiển phần cứng (driver, bộ nhớ, tiến trình) | Ban quản lý nhà máy |
| Rootfs | Tất cả file còn lại: thư viện, chương trình, cấu hình | Toàn bộ máy móc, nguyên liệu |
| Init (systemd) | Chương trình đầu tiên, khởi động mọi thứ khác | Quản đốc phân ca |

### 2.3. Yocto / BitBake / Poky
| Từ | Nghĩa |
|---|---|
| **Yocto Project** | Bộ công cụ để tự build bản Linux cho thiết bị |
| **BitBake** | "Đầu bếp" thực thi — đọc công thức, tải mã nguồn, biên dịch, đóng gói |
| **Poky** | Bản Linux mẫu của Yocto, làm nền để thêm vào |
| **Recipe `.bb`** | **Công thức** cho một gói: tải gì, build thế nào, cài vào đâu |
| **`.bbappend`** | "Ghi chú thêm" vào công thức có sẵn của người khác, không sửa bản gốc |
| **Layer `meta-*`** | Một **cuốn sách công thức** theo chủ đề |
| **Image** | Công thức đặc biệt: liệt kê **mọi gói** sẽ có trong hệ điều hành |
| **MACHINE** | Phần cứng đích |
| **sstate-cache** | Bộ nhớ đệm: thứ gì đã build và không đổi thì không build lại |

### 2.4. Biên dịch chéo (cross-compile)
Pi dùng chip **ARM 64-bit**, laptop dùng **x86-64** — hai "ngôn ngữ máy" khác nhau. Build trên Pi thì chậm kinh khủng, nên Yocto dùng một **trình biên dịch chéo** chạy trên laptop nhưng sinh mã cho ARM.

### 2.5. systemd
Chương trình quản lý dịch vụ. Mỗi dịch vụ mô tả bằng một file **unit** `.service`: chạy lệnh gì, sau cái gì, chết thì làm gì.

### 2.6. udev
Khi cắm thiết bị (camera, màn hình), kernel đặt tên kiểu `/dev/video0`, `/dev/fb1`… — nhưng **số có thể đổi** giữa các lần boot. **udev** đọc luật và tạo thêm **tên cố định** (alias), ví dụ `/dev/adas-cam`.

### 2.7. Framebuffer
Một vùng nhớ mà mỗi ô tương ứng một điểm trên màn hình. Ghi số vào là màn hình hiện màu. Không cần X11 hay Wayland (hệ thống cửa sổ của desktop). Thiết bị: `/dev/fb0`, `/dev/fb1`…

---

## 3. Trong dự án của bạn

### 3.1. Phiên bản và cấu hình chính
- Yocto **Scarthgap (5.0 LTS)** — các layer được ghim đúng commit trong `layers.lock` để build lại y hệt; `clone_layers.sh` tải về.
- `build/conf/local.conf`:
```
MACHINE      = "raspberrypi4-64"      # Pi 4, 64-bit
DEFAULTTUNE  = "cortexa72"            # tối ưu cho CPU của Pi 4
INIT_MANAGER = "systemd"
DISTRO_FEATURES:append = " wifi bluetooth"
DISTRO_FEATURES:remove = "x11 wayland vulkan"   # không desktop → nhỏ, boot nhanh
GPU_MEM = "64"            # chỉ chia 64 MB RAM cho GPU (không dùng đồ hoạ 3D)
DISABLE_SPLASH = "1"      # bỏ màn hình cầu vồng lúc khởi động
BOOT_DELAY = "0"          # không chờ ở bootloader
RPI_EXTRA_CONFIG = "dtoverlay=piscreen,speed=32000000,rotate=90,fps=20 ..."
```
Dòng cuối bật driver màn hình SPI "piscreen" ở 32 MHz, xoay 90°, 20 khung/s, và tắt âm thanh.

### 3.2. Các layer
```
sources/
├── poky/                ← Yocto lõi
├── meta-openembedded/   ← thêm rất nhiều gói (OpenCV…)
├── meta-raspberrypi/    ← hỗ trợ phần cứng Raspberry Pi (BSP)
├── meta-qt5/            ← Qt 5
└── meta-adas/           ← LAYER CỦA BẠN
    ├── recipes-apps/adas-app/          app + service + script
    ├── recipes-bsp/bootfiles/          rpi-cmdline.bbappend
    ├── recipes-core/adas-base-config/  mạng, udev, watchdog, hostapd, font
    ├── recipes-core/images/adas-image.bb
    ├── recipes-kernel/linux/           cấu hình kernel thêm
    └── recipes-ml/onnxruntime/         onnxruntime_1.18.1.bb
```

### 3.3. Image `adas-image.bb`
Dựa trên `core-image-base`, thêm:
- app: `adas-app`, `adas-base-config`, `onnxruntime`
- Qt: `qtbase`, `qtdeclarative`, `qtquickcontrols2`, plugin QML, font DejaVu
- GStreamer: plugin base/good, `gstreamer1.0-libav`
- tiện ích: `kmod`, `e2fsck`, `iproute2`, `usbutils`
- `ssh-server-openssh` (để deploy) và `debug-tweaks` (cho đăng nhập root không mật khẩu — **chỉ hợp cho bản phát triển**)

### 3.4. Recipe app `adas-app_1.0.bb`
```bitbake
inherit cmake_qt5 systemd pkgconfig        # build bằng CMake, có Qt5, có service systemd
DEPENDS = "qtbase qtdeclarative ... opencv onnxruntime gstreamer1.0 ..."   # cần khi BUILD
RDEPENDS:${PN} = "adas-base-config onnxruntime opencv v4l-utils bluez5 ..." # cần khi CHẠY
TARGET_CXXFLAGS:append = " -march=armv8-a+simd -mtune=cortex-a72 -O3 -ffast-math"
```
`do_install` cài:
- model → `/opt/adas/models`, hiệu chỉnh → `/opt/adas/calib`, QML → `/opt/adas/qml`
- binary → `/usr/bin/adas_pi4`
- script → `/usr/libexec/adas/`
- 3 service → thư mục systemd

### 3.5. Ba dịch vụ systemd
**`adas.service`** — chạy app:
| Dòng | Ý nghĩa |
|---|---|
| `DefaultDependencies=no` + `After=...udev...` | Khởi động **ngay sau udev**, không chờ mạng/timer → HUD lên nhanh |
| `Type=notify`, `WatchdogSec=10` | App phải báo READY rồi "còn sống" mỗi giây; im 10 s → bị giết và chạy lại (trang 04) |
| `ExecStart=/usr/libexec/adas/adas-launch.sh` | Lệnh khởi động |
| `Restart=always`, `RestartSec=2` | Chết là 2 s sau chạy lại |
| `StartLimitBurst=5` trong 120 s + `StartLimitAction=reboot` | Chết 5 lần trong 2 phút → **khởi động lại cả Pi** |
| `Nice=-5` | Ưu tiên CPU cao hơn các chương trình nền |
| `Conflicts=getty@tty1.service` | Tắt màn hình đăng nhập chữ trên LCD |
| `StateDirectory=adas` + `XDG_CACHE_HOME` | Lưu cache QML ở `/var/lib/adas/cache` → lần boot sau khỏi biên dịch lại |

**`adas-splash.service`** — hiện ảnh `splash.rgb565` (ảnh thô 16-bit màu) lên LCD lúc đang khởi động.

**`adas-obd-pair.service`** — ghép đôi adapter OBD Bluetooth.

**`adas-launch.sh`** — viết cho BusyBox `sh`:
1. Tìm framebuffer của LCD: theo tên driver (piscreen/ili9486/fbtft…) → `/dev/fb-lcd` → `fb1` → `fb0`.
2. Chờ camera và cảm ứng xuất hiện (kiểm tra mỗi 0.1 s).
3. `exec` app — app **thay thế** script, nên systemd theo dõi đúng tiến trình app.

Biến môi trường đọc từ `/etc/adas/adas.env` (Qt, camera, phân nhân AI, OBD — xem trang 04).

### 3.6. Kernel — `adas-display.cfg` (gắn vào kernel qua `linux-raspberrypi_%.bbappend`)
| Cấu hình | Để làm gì |
|---|---|
| `CONFIG_FB_TFT`, `CONFIG_FB_TFT_ILI9486` (staging) | Driver màn hình SPI chip ILI9486 |
| `CONFIG_SPI_BCM2835` | Bộ điều khiển SPI của Pi |
| `CONFIG_TOUCHSCREEN_ADS7846` | Cảm ứng của LCD |
| `CONFIG_USB_VIDEO_CLASS` | Camera USB chuẩn UVC |
| `CONFIG_CAN*` (module) | Bus CAN của ô tô — dự phòng |
| `CONFIG_FRAMEBUFFER_CONSOLE_ROTATION` | Xoay chữ console theo màn |

`rpi-cmdline.bbappend` thêm `consoleblank=0 vt.global_cursor_default=0`: màn hình không tự tắt, không có con trỏ nhấp nháy.

### 3.7. Cấu hình hệ thống (`adas-base-config`)
- **`90-adas.rules`** (udev): tạo `/dev/fb-lcd`, `/dev/input/touch-lcd`, `/dev/adas-cam` (có luật riêng cho camera Logitech `046d:0825`).
- **`10-watchdog.conf`**: systemd nuôi **watchdog phần cứng** (`RuntimeWatchdogSec=15`, `RebootWatchdogSec=30`) — nếu cả hệ điều hành treo, chip tự reset Pi.
- **`99-adas-grayscale.conf`**: fontconfig cho chữ trên LCD.
- `hostapd.conf`, `20-eth0.network`, `25-wlan0.network`: mạng (trang 07).

> Ba lớp an toàn: app treo → systemd watchdog (10 s); app chết liên tục → reboot; cả hệ thống treo → watchdog phần cứng.

---

## 4. Tự kiểm tra

1. Vì sao không dùng Raspberry Pi OS?
2. `DEPENDS` và `RDEPENDS` khác nhau thế nào?
3. `.bbappend` dùng để làm gì?
4. Nếu app bị treo (không chết), chuyện gì xảy ra?
5. Vì sao cần udev tạo `/dev/adas-cam` thay vì dùng thẳng `/dev/video0`?

<details><summary>Đáp án gợi ý</summary>

1. Thừa nhiều thứ, boot chậm; Yocto chỉ chứa đúng thứ cần và build lại được y hệt.
2. DEPENDS cần khi build; RDEPENDS cần khi chạy trên Pi.
3. Sửa/thêm vào recipe của layer khác mà không đụng file gốc.
4. Không còn ping WATCHDOG → sau 10 s systemd giết và chạy lại.
5. Số thứ tự thiết bị có thể đổi giữa các lần boot; alias thì cố định.
</details>

---

[← Trang trước: C++ & Qt](04_CPP_VA_QT.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Phần cứng →](06_PHAN_CUNG.md)
