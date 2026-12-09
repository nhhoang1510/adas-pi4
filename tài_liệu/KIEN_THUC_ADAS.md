# Tổng Hợp Kiến Thức Dự Án ADAS (bản đối chiếu mã nguồn)

> Viết lại từ mã nguồn `sources/meta-adas` ngày 04/11/2026, thay cho bản recap do Antigravity tạo
> (bản đó sai mô hình AI chính, sai thuật toán làn và FCW). Mỗi con số dưới đây có trong code hoặc log của dự án;
> chỗ nào chưa kiểm chứng được thì ghi rõ.

---

## Bản đồ tổng quan

Hệ thống ADAS chạy trên Raspberry Pi 4, ảnh hệ điều hành tự build bằng Yocto, giao diện HUD Qt/QML trên LCD SPI 3.5" (480×320).

```mermaid
flowchart TD
    CAM["Camera USB (V4L2 / GStreamer)"] --> FP["Fast Path – mỗi khung<br/>Làn bằng CV + tracker xe + FCW"]
    CAM --> DET["NanoDet-Plus INT8<br/>xe, ~5 lần/s, nhân 2"]
    CAM --> TSR["YOLO11n tsr17 INT8<br/>biển báo, ~1.6 lần/s, nhân 0+3"]
    DET -->|"box trễ ~0.2 s, kéo về khung hiện tại bằng optical flow"| FP
    TSR --> SV["SpeedValueReader<br/>đọc số trên biển tốc độ"]
    OBD["ELM327 OBD-II<br/>tốc độ xe (PID 010D)"] --> FP
    FP --> HUD["HUD Qt/QML<br/>/dev/fb-lcd 480×320"]
    SV --> HUD
    FP --> WEB["MJPEG + dashboard web<br/>cổng 8080"]
```

8 lĩnh vực: AI, thị giác máy tính, thuật toán ADAS, C++/Qt, Embedded Linux/Yocto, phần cứng, mạng/triển khai, công cụ.

---

## 1. AI & Deep Learning

### 1.1. Khái niệm nền
| Thuật ngữ | Giải thích |
|---|---|
| Inference | Chạy mô hình đã huấn luyện để dự đoán (trên Pi chỉ làm việc này) |
| Training | Huấn luyện trên PC/GPU (ví dụ tsr17 train bằng Ultralytics) |
| ONNX | Định dạng model trung gian; app chạy bằng ONNX Runtime 1.18.1 (`recipes-ml/onnxruntime/onnxruntime_1.18.1.bb`) |
| INT8 (QDQ) | Lượng tử hoá tĩnh float32 → int8, hiệu chỉnh trên ảnh dashcam thật (`tools/quant_int8.py`) |

### 1.2. Các model thực sự có trong app (`models/`)
| Model | File | Kích thước | Nhiệm vụ |
|---|---|---|---|
| NanoDet-Plus-m 320 | `nanodet-plus-m_320_int8.onnx` (FP32: `nanodet-plus-m_320.onnx`) | 1.7 MB (FP32 4.8 MB) | Phát hiện xe (COCO 80 lớp → map về ô tô / xe máy / xe đạp / bus-tải) |
| tsr17 (YOLO11n, 17 lớp) | `tsr_640x224_int8.onnx` (FP32: `tsr_640x224.onnx`) | 3.2 MB (FP32 10.6 MB) | Phát hiện biển báo VN trên dải ảnh 640×224 |
| speed_value | `speed_value.onnx` | 0.8 MB | CNN 25 lớp, 206 k tham số, đọc số trên crop xám 32×32 của biển "Giới hạn tốc độ" (lớp i<24 → (i+1)×5 km/h) |

**Không có YOLOPv2 trong app.** Thư mục `yolopv2-opencv-onnxrun-cpp-py` ở gốc repo chỉ là mã tham khảo; vạch làn được phát hiện bằng CV thuần (mục 2.2).

App nạp `models/<tên>_int8.onnx` nếu có; `ADAS_INT8=0` để dùng FP32. `ADAS_CV_ONLY=1` tắt NanoDet, chỉ dùng CV cổ điển (xe từ bóng gầm + đối xứng, `fast_vehicle_detector.hpp`).

### 1.3. Một số chi tiết đáng học trong `nanodet_engine.hpp`
- Ảnh vào phải là **BGR** với mean (103.53, 116.28, 123.675), std (57.375, 57.12, 58.395) — đổi sang RGB làm model nhầm đèn hậu đỏ.
- Center prior = `x*stride` (không phải `(x+0.5)*stride`).
- **Letterbox** thay vì kéo giãn: khung 640×360 vào input 320×320; phần đệm phía dưới được tận dụng chứa cửa sổ 320×128 quanh điểm tụ ở tỉ lệ ×2 (xe ở 60 m to ~14 px thay vì ~7 px).
- Hạ ngưỡng score ban đêm.

### 1.4. Đo trên Pi (`pi_bench_models.log`, model FP32)
| Model | 2 luồng | 4 luồng |
|---|---|---|
| tsr_640x224 | 651 ms | 424 ms |
| tsr_320 | 461 ms | 306 ms |
| tsr_640 | 1882 ms | 1170 ms |

Vì vậy tsr dùng dải 640×224 + INT8 và chỉ chạy ~1.6 lần/s.

### 1.5. SIMD/NEON
`adas-app_1.0.bb`: `TARGET_CXXFLAGS:append = " -march=armv8-a+simd -mtune=cortex-a72 -O3 -ffast-math"` — tối ưu cho Cortex-A72, bật NEON.

---

## 2. Thị giác máy tính

### 2.1. OpenCV + GStreamer
- `CameraWorker.h` mở camera qua `cv::VideoCapture(..., cv::CAP_GSTREAMER)` (`autoFindAndOpenGStreamer`), tự kết nối lại khi mất tín hiệu, có chế độ mô phỏng khi không có camera.
- Khung rộng hơn 640 px được resize về 640 px ngang.
- udev tạo alias `/dev/adas-cam` cho camera USB (có luật riêng cho Logitech `046d:0825`).

### 2.2. Phát hiện làn — `lane_detector.hpp` v4 (CV thuần)
Quy trình: mask vạch sơn → chiếu BEV → sliding windows → fit bền vững → Kalman.
- Mask: median dọc 3 điểm (khử muối tiêu/loá), **độ tương phản ridge tương đối** (vạch trong bóng râm), so sánh hai bên vạch.
- BEV: chỉ giữ thành phần liên thông dài, mảnh dọc đường.
- Fit: **Tukey IRLS** (mỗi hàng BEV cùng trọng số), chỉ thêm độ cong khi nó có ý nghĩa.
- Fit chung "hai đường song song": hai bên dùng chung hướng/độ cong (vạch đứt mượn hình vạch liền).
- Kalman mỗi bên với state `[c0, rate, c1, c2]`.
- Kết quả đo trên video nhiễu tổng hợp (v3 → v4): RMSE offset 0.37 → 0.08 m, cảnh báo LDW sai 222 → 0 khung.

### 2.3. Hình học mặt đường — `road_geometry.hpp`
Mô hình pinhole, mặt đường phẳng: `z = f·h / (v − v_h)`, `x = (u − c_x)·z / f`. Làm việc trên mặt đất (mét) để vạch song song và độ rộng làn là số mét.

### 2.4. Tự hiệu chỉnh — `auto_calibrator.hpp`
Tìm đường chân trời `v_h` và chiều cao camera từ chính video:
- A. **Điểm tụ của làn**: RANSAC tìm vạch trái/phải trên mask, giao điểm là một mẫu horizon; lấy trung vị.
- B. **Từ xe**: `y_bottom = v_h + (h_cam / W_car)·w_px` (f triệt tiêu) → fit đường thẳng cho nhiều xe ra `v_h` và `h_cam`.
- Kết quả lưu cạnh video, ví dụ `test_chuan.mp4.calib.json`; file mặc định trong `calib/` (`video_default.json`, `picam.json`).

### 2.5. Box flow — `box_flow.hpp`
Kết quả NanoDet trễ ~0.2 s. `FrameHistory` giữ bản xám nhỏ ~0.5 s gần nhất; điểm góc trong mỗi box được theo dõi bằng **Lucas-Kanade pyramid**, box dịch theo trung vị chuyển động → đưa về khung hiện tại (~1 ms/khung trên Pi). Trên 6 clip: IoU trung bình tăng (highway 0.57 → 0.68).

### 2.6. BEV — `bev_transformer.hpp`
Biến đổi phối cảnh sang góc nhìn từ trên xuống, dùng cho bước tìm làn.

---

## 3. Thuật toán ADAS

### 3.1. LDW — Cảnh báo lệch làn (`lane_detector.hpp`)
- Độ rộng làn mặc định 3.5 m, chấp nhận 2.8–4.3 m.
- Cảnh báo khi lề trái/phải ≤ `depart_margin_m` và xe đang trôi về phía đó.
- Debounce: **bật sau 0.25 s, tắt sau 0.40 s**.
- TLC (thời gian chạm vạch) được tính nhưng `tlc_warn_s = 0.0` → **cảnh báo theo TLC đang tắt** (trước đây báo mỗi lần xe lắc nhẹ).

### 3.2. FCW — Cảnh báo va chạm phía trước (`vehicle_tracker.hpp`)
**Không dùng TTC** (code ghi rõ "no TTC: not needed in this product"). Dùng khoảng cách + headway:

| Mức | Điều kiện |
|---|---|
| 2 – "NGUY HIỂM: PHANH GẤP!" | đang chạy và xe trước ≤ 10 m, hoặc đang áp sát và < 3.5 m |
| 1 – cảnh báo | đang chạy và ≤ 18 m, hoặc headway < 0.8 s (khi biết tốc độ), hoặc đang áp sát và < 6 m |

"Đang chạy" = tốc độ > 2 m/s, hoặc chưa biết tốc độ nhưng khoảng cách đang giảm (tránh báo khi kẹt xe 5 km/h). Tăng mức ngay, giảm mức sau 0.5 s.

**Tracker:**
- Kalman 8D kiểu SORT: `[cx, cy, w, h, vx, vy, vw, vh]` với dt thật.
- Xác nhận track ở lần khớp thứ 2; ghép bằng IoU + khoảng cách tâm, cùng lớp, greedy.
- Lọc khoảng cách `[z, vz]` riêng cho mỗi track.
- Xe "trong làn" = độ rộng xe chồng lên hành lang của làn (có trễ vào 0.7 / ra 0.3).
- Lead = xe gần nhất trong làn; chỉ đổi khi xe khác gần hơn ≥ 3 m trong 0.3 s; giữ 0.4 s khi bị che.
- Cắt đầu (cut-in): vận tốc ngang ≥ 0.7 m/s về phía làn, giữ 0.4 s → nhãn "[TẠT ĐẦU!]".

**Ước lượng khoảng cách** (`RoadGeometry::estimateRange`): kết hợp hai cách theo trọng số nghịch đảo phương sai
- theo bề rộng: `z_w = W_lớp·f / w_px`
- theo điểm chạm đất: `z_g = h_cam·f / (y_đáy − v_h)`

Box bị cắt ở mép ảnh chỉ dùng điểm chạm đất. Kết quả kẹp trong 2–120 m.

### 3.3. TSR — Nhận dạng biển báo (`traffic_sign_engine.hpp`)
- Model tsr17 (YOLO11n, 17 lớp), train trên VR-TSD-2 + VNTS + ảnh render; export `imgsz=(224, 640)` opset 12.
- Kết quả trên video giữ lại (10/2026): mAP50 0.63 trên 13 lớp có mặt, biển tốc độ 0.90.
- 17 lớp: Giới hạn tốc độ, Hết hạn chế tốc độ, Hết mọi lệnh cấm, Khu đông dân cư / Hết, Đường cao tốc / Hết, Cấm đi ngược chiều, Dừng lại, các biển nguy hiểm (giao đường ưu tiên/không ưu tiên, người đi bộ, trẻ em, đường sắt, chỗ ngoặt, gờ giảm tốc) và "Biển báo" (khác).
- NMS không phân lớp: một biển, một nhãn.
- Số trên biển tốc độ đọc bằng model `speed_value.onnx` (mục 1.2); train bằng `tools/train_speed_value.py`, dữ liệu tổng hợp bằng `tools/speed_sign_synth.py`, đánh giá bằng `tools/eval_speed_value.py`.
- Đang có kế hoạch thay bằng tsr21 (21 lớp).

### 3.4. OBD-II (`obd_reader.hpp`)
- Adapter ELM327 (USB/serial hoặc Bluetooth `/dev/rfcomm0`); tự dò cổng bằng lệnh `ATZ`.
- **Chỉ đọc tốc độ xe**: PID `010D` (0–255 km/h), tối đa 10 lần/s (`ADAS_OBD_PERIOD_MS=100`).
- Xe tắt máy ("UNABLE TO CONNECT") → thử lại mỗi 3 s; Bluetooth vắng mặt → thử lại 15 s trong 2 phút đầu, sau đó 45 s.
- Tốc độ dùng cho FCW (headway, "đang chạy") và HUD.
- Ghép đôi Bluetooth: `adas-obd-pair.sh` + `adas-obd-pair.service`; giả lập ELM327 để test: `tools/fake_elm.py`.

---

## 4. Lập trình hệ thống (C++ & Qt)

### 4.1. C++17
`std::thread`, `std::mutex` / `std::condition_variable`, `std::atomic`, `std::unique_ptr` (ví dụ `Ort::Session`), `std::array`, `std::clamp`. Header-only: phần lớn logic nằm trong các file `.hpp`.

### 4.2. Kiến trúc đa luồng "Hybrid Dual-Cadence" (`CameraWorker.h`, `adas.env`)
```
Nhân 0   : Qt main + GStreamer (main_qt.cpp)      | + 1 luồng TSR
Nhân 1   : Fast Path – mỗi khung: làn CV + tracker + FCW (mục tiêu 25 FPS)
Nhân 2   : NanoDet INT8, 1 luồng (~5 lần/s)       ADAS_AI_CORES=2, ADAS_DET_THREADS=1
Nhân 0+3 : TSR INT8, 2 luồng (~1.6 lần/s)        ADAS_TSR_CORES=0,3, ADAS_TSR_THREADS=2
```
Hai model AI không dùng chung nhân (trước đây chung nhân 3 làm nhân đó bận 98 %). Fast path dùng kết quả AI mới nhất đã được box flow đưa về khung hiện tại. Trạng thái HUD gửi một lần mỗi khung qua struct `HudState`, thay vì 14 lần `invokeMethod`.

### 4.3. Qt5 / QML
- `AdasController.h`: QObject đưa dữ liệu lên QML bằng `Q_PROPERTY` + signal.
- QML (`qml/`): `Main.qml` (HUD), `SegmentDisplay.qml`, `SevenSegmentDigit.qml`, `Telltale.qml`, `SignIcon.qml`, `PixRect.qml`.
- Render phần mềm, không cần OpenGL: `QT_QPA_PLATFORM=linuxfb:fb=/dev/fb-lcd:size=480x320`, `QT_QUICK_BACKEND=software`; cảm ứng qua `evdevtouch:/dev/input/touch-lcd`.
- Cache bytecode QML lưu ở `/var/lib/adas/cache` để boot sau không biên dịch lại.

### 4.4. CMake
`CMakeLists.txt` build `adas_pi4` (app chính) và các chương trình test (`test_pipeline`, `test_dual_engine`, `test_calib`, `test_flow`, `test_noise`, ...). Bản build x86 ở `build-x86/` để chạy trên laptop (`run_laptop.sh`).

### 4.5. MJPEG server — `MjpegServer.hpp`
HTTP server tự viết bằng socket, cổng **8080**, stream `multipart/x-mixed-replace` kèm trang dashboard "ADAS AI Studio". Xem tại `http://192.168.4.1:8080` khi nối Wi-Fi của Pi.

---

## 5. Embedded Linux & Yocto

### 5.1. Cấu hình (`build/conf/local.conf`)
```
MACHINE     = "raspberrypi4-64"
DEFAULTTUNE = "cortexa72"
INIT_MANAGER = "systemd"
DISTRO_FEATURES:append = " wifi bluetooth"
DISTRO_FEATURES:remove = "x11 wayland vulkan"
```
Không X11/Wayland: Qt vẽ thẳng lên framebuffer.

### 5.2. Layer
```
sources/
├── meta-adas/            ← layer của dự án
│   ├── recipes-apps/adas-app/      app + service + script
│   ├── recipes-bsp/bootfiles/      rpi-cmdline.bbappend
│   ├── recipes-core/adas-base-config/  mạng, udev, watchdog, hostapd
│   ├── recipes-core/images/adas-image.bb
│   ├── recipes-kernel/linux/       linux-raspberrypi_%.bbappend + adas-display.cfg
│   └── recipes-ml/onnxruntime/     onnxruntime_1.18.1.bb
├── meta-raspberrypi/
├── meta-qt5/
├── meta-openembedded/
└── poky/
```
`clone_layers.sh` clone các layer; phiên bản được ghim trong `layers.lock`.

### 5.3. Recipe `adas-app_1.0.bb`
- `inherit cmake_qt5 systemd pkgconfig`
- `DEPENDS`: qtbase, qtdeclarative, qtquickcontrols2, qtgraphicaleffects, opencv, onnxruntime, gstreamer1.0, gstreamer1.0-plugins-base
- `RDEPENDS`: adas-base-config, onnxruntime, opencv, v4l-utils, bluez5, các plugin Qt
- Cài vào `/opt/adas/{models,calib,qml}`, binary `/usr/bin/adas_pi4`, script `/usr/libexec/adas/`.

### 5.4. systemd
- `adas.service`:
  - `Type=notify` + `WatchdogSec=10`: app gửi READY=1 rồi WATCHDOG=1 mỗi giây; treo thì bị restart như crash.
  - `ExecStart=/usr/libexec/adas/adas-launch.sh`, `Restart=always`, `RestartSec=2`, `Nice=-5`.
  - `DefaultDependencies=no`: khởi động ngay sau udev để boot nhanh.
  - 5 lần restart trong 2 phút → reboot Pi (`StartLimitAction=reboot`).
- `adas-splash.service`: hiện ảnh `splash.rgb565` khi boot.
- `adas-obd-pair.service`: ghép đôi ELM327 Bluetooth.
- `adas-launch.sh`: tìm framebuffer LCD (theo tên driver → `/dev/fb-lcd` → `fb1` → `fb0`), chờ camera/cảm ứng rồi `exec` app.

### 5.5. Kernel (`adas-display.cfg`)
- LCD: `CONFIG_FB_TFT` + `CONFIG_FB_TFT_ILI9486` (staging), SPI BCM2835.
- Cảm ứng: `CONFIG_TOUCHSCREEN_ADS7846`.
- Camera: `CONFIG_USB_VIDEO_CLASS` (UVC).
- CAN: `CONFIG_CAN*` (module, dự phòng).
- Console framebuffer có xoay.

### 5.6. udev (`90-adas.rules`)
Tạo alias ổn định: `/dev/fb-lcd` (ili9486/piscreen/fbtft), `/dev/input/touch-lcd` (ADS7846/XPT2046), `/dev/adas-cam` (camera USB).

### 5.7. Cấu hình khác trong `adas-base-config`
- `10-watchdog.conf`: systemd nuôi watchdog phần cứng (`RuntimeWatchdogSec=15`, `RebootWatchdogSec=30`) — treo cả hệ thống thì Pi tự reboot.
- `99-adas-grayscale.conf`: cấu hình fontconfig cho chữ trên LCD.
- `hostapd.conf`, các file `.network` (mục 7).

---

## 6. Phần cứng

| Thành phần | Chi tiết trong dự án |
|---|---|
| Raspberry Pi 4 | Cortex-A72 4 nhân, aarch64 (`raspberrypi4-64`) |
| LCD 3.5" SPI | driver ILI9486 (fbtft), 480×320, cảm ứng ADS7846 |
| Camera | USB UVC qua V4L2/GStreamer (`/dev/adas-cam`) |
| OBD-II | ELM327 (USB hoặc Bluetooth) |

Biên dịch chéo: Yocto dùng toolchain `aarch64-poky-linux` để build trên PC x86_64.

---

## 7. Mạng & Triển khai

- `wlan0` (`25-wlan0.network` + `hostapd.conf`): Pi phát Wi-Fi **"pi4"** (2.4 GHz, kênh 7), IP `192.168.4.1/24`, DHCP server cấp 20 địa chỉ (`PoolOffset=10`, `PoolSize=20`).
- `eth0` (`20-eth0.network`): **DHCP** (không phải IP tĩnh).
- `deploy_to_pi.sh`: dừng `adas` → `scp` binary lên `root@192.168.4.1:/usr/bin/adas_pi4` → chép launch script, splash → bật lại service.
- `deploy_fast.sh`: bản nhanh, chạy lệnh qua `ssh root@192.168.4.1` và báo trạng thái + số lần restart.
- `flash_sd.sh`: ghi image `adas-image-raspberrypi4-64.rootfs.wic.bz2` lên thẻ SD.

---

## 8. Công cụ

| File | Mục đích |
|---|---|
| `tools/adas_lab.py` | Thử nghiệm pipeline trên PC với video |
| `tools/quant_int8.py` | Lượng tử hoá INT8 cho `nanodet` hoặc `tsr` |
| `tools/train_speed_value.py` / `eval_speed_value.py` | Train / đánh giá model đọc số tốc độ |
| `tools/speed_sign_synth.py` | Tạo ảnh biển tốc độ tổng hợp |
| `tools/fake_elm.py` | Giả lập ELM327 |
| `tools/cpp_test/*.cpp` | Test C++: làn, nhiễu, flow, hiệu chỉnh, pipeline |
| `pi_bench_models.sh`, `pi_bench_hybrid.sh` | Benchmark model / pipeline trên Pi |
| `pi_cpu_profile.sh`, `pi_diag.sh`, `pi_check_deploy.sh` | Profile CPU, chẩn đoán, kiểm tra deploy |
| `pi_set_mode.sh`, `pi_net.sh`, `pi_obd_pair.sh` | Đổi chế độ, mạng, ghép OBD |
| `pi_test_tsr.sh`, `pi_sign_demo.sh`, `pi_web_smooth.sh` | Test biển báo, demo, độ mượt web |
| `run_laptop.sh`, `setup_laptop_build.sh` | Chạy / build trên laptop |

---

## Lộ trình học đề xuất

1. C++17 + đa luồng (thread, mutex, condition_variable, atomic)
2. OpenCV: Mat, resize, threshold, connected components, `warpPerspective`, Lucas-Kanade
3. Hình học camera: pinhole, horizon, mặt đường phẳng, BEV
4. Ước lượng bền vững & lọc: RANSAC, IRLS/Tukey, Kalman (làn 4D, xe 8D SORT)
5. Linux + systemd (unit, watchdog, udev) và shell
6. Yocto: BitBake, recipe, bbappend, layer, image, kernel config fragment
7. Qt5 + QML: QObject, Q_PROPERTY, signal/slot, linuxfb
8. Phát hiện vật thể: NanoDet-Plus, YOLO (Ultralytics), ONNX Runtime, lượng tử hoá INT8
9. Tích hợp: OBD-II/ELM327, MJPEG/HTTP, benchmark và deploy lên Pi

---

## Tra cứu nhanh: File ↔ Kiến thức

| File | Kiến thức |
|---|---|
| `adas-app_1.0.bb`, `local.conf` | Yocto, BitBake |
| `CameraWorker.h`, `dual_engine_pipeline.hpp`, `adas_pipeline.hpp` | Đa luồng, GStreamer, kiến trúc pipeline |
| `lane_detector.hpp`, `bev_transformer.hpp` | Làn CV, BEV, IRLS, Kalman |
| `road_geometry.hpp`, `auto_calibrator.hpp`, `calibration_manager.hpp` | Mô hình camera, RANSAC điểm tụ, hiệu chỉnh |
| `nanodet_engine.hpp`, `detection_filter.hpp`, `fast_vehicle_detector.hpp` | Phát hiện xe AI / CV |
| `vehicle_tracker.hpp`, `box_flow.hpp` | Tracking SORT, optical flow, lead, FCW |
| `traffic_sign_engine.hpp` | YOLO11 ONNX, NMS, đọc số tốc độ |
| `obd_reader.hpp` | Serial, AT command, OBD-II PID |
| `AdasController.h`, `qml/Main.qml` | Qt/QML |
| `MjpegServer.hpp` | Socket, HTTP, MJPEG |
| `adas.service`, `adas-launch.sh`, `90-adas.rules` | systemd, udev, shell |
| `adas-display.cfg` | Kernel config |
| `deploy_to_pi.sh` | SSH/SCP |
