# Trang 06 — Phần Cứng

[← Trang trước: Yocto](05_YOCTO_EMBEDDED_LINUX.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Mạng & Triển khai →](07_MANG_VA_TRIEN_KHAI.md)

> **Câu hỏi của trang này:** Thiết bị gồm những linh kiện gì, chúng nói chuyện với nhau qua "dây" nào?

---

## 1. Ý tưởng đời thường

Thiết bị ADAS giống một **con người thu nhỏ**:

| Bộ phận người | Linh kiện | Nối qua |
|---|---|---|
| Não | Raspberry Pi 4 | — |
| Mắt | Camera USB | USB |
| Miệng / mặt | LCD 3.5" có cảm ứng | SPI (chân GPIO) |
| Tai nghe "đồng hồ tốc độ" của xe | Adapter ELM327 cắm cổng OBD-II | USB hoặc Bluetooth |
| Trí nhớ dài hạn | Thẻ microSD | khe thẻ |
| Miệng nói với điện thoại | Wi-Fi tích hợp | sóng 2.4 GHz |

```mermaid
flowchart LR
    CAM["Camera USB"] -- USB --> PI["Raspberry Pi 4"]
    LCD["LCD 3.5'' ILI9486<br/>+ cảm ứng ADS7846"] -- "SPI / GPIO" --- PI
    OBD["ELM327"] -- "USB / Bluetooth" --> PI
    CAR["Cổng OBD-II<br/>của ô tô"] --- OBD
    SD["microSD<br/>(hệ điều hành)"] --- PI
    PI -- "Wi-Fi 'pi4'" --> PHONE["Điện thoại / laptop"]
```

---

## 2. Khái niệm cốt lõi

### 2.1. SBC — Máy tính một bo mạch
Toàn bộ máy tính (CPU, RAM, cổng USB, Wi-Fi) trên **một bảng mạch cỡ thẻ ATM**. Rẻ, ít điện, nhưng yếu hơn laptop nhiều lần.

### 2.2. CPU ARM, nhân, SIMD/NEON
- Pi 4 dùng chip Broadcom với **4 nhân ARM Cortex-A72**, kiến trúc 64-bit (aarch64).
- **SIMD/NEON**: một lệnh xử lý **nhiều số cùng lúc** (ví dụ 4 phép nhân một lượt). Cực có lợi cho xử lý ảnh và AI, vì toàn là nhân-cộng hàng loạt. Dự án bật bằng cờ `-march=armv8-a+simd -mtune=cortex-a72`.

### 2.3. Các chuẩn giao tiếp
| Chuẩn | Đặc điểm | Trong dự án |
|---|---|---|
| **USB** | Cắm là chạy, tốc độ cao | Camera, có thể cả ELM327 |
| **SPI** | Bus nối tiếp đơn giản, nhanh, qua vài chân GPIO | LCD (chạy 32 MHz) |
| **GPIO** | Hàng chân kim loại đa năng trên Pi | Nơi gắn LCD |
| **Bluetooth** | Không dây tầm ngắn | ELM327 Bluetooth |
| **CAN** | Bus mạng bên trong ô tô | Đã bật driver trong kernel, chưa dùng |

### 2.4. Framebuffer và định dạng RGB565
Màn hình nhỏ thường dùng màu **16-bit RGB565**: 5 bit đỏ, 6 bit lục, 5 bit lam (mắt người nhạy màu lục nhất nên lục được nhiều bit hơn). Ảnh khởi động `adas-splash.rgb565` lưu sẵn đúng định dạng này để chép thẳng lên màn hình.

### 2.5. UVC và V4L2
- **UVC** (USB Video Class): chuẩn chung cho webcam — kernel có sẵn driver, cắm là nhận.
- **V4L2** (Video4Linux2): cách Linux cho chương trình đọc camera. GStreamer/OpenCV gọi V4L2 bên dưới.

### 2.6. OBD-II và ELM327
- **OBD-II**: cổng chẩn đoán bắt buộc trên ô tô đời mới, thường dưới vô-lăng.
- **ELM327**: chip trong adapter giá rẻ, dịch các lệnh chữ đơn giản (lệnh "AT" và mã PID như `010D`) thành giao thức của xe.

---

## 3. Trong dự án của bạn

### 3.1. Raspberry Pi 4 (64-bit)
- `MACHINE = "raspberrypi4-64"`, `DEFAULTTUNE = "cortexa72"`.
- Cách chia 4 nhân (trang 04): nhân 0 giao diện + một phần biển báo, nhân 1 fast path, nhân 2 NanoDet, nhân 0+3 biển báo.
- `GPU_MEM = "64"`: chỉ chia 64 MB RAM cho GPU — app vẽ bằng CPU nên GPU gần như không dùng.
- Phần cứng yếu là lý do của mọi thứ ở trang 01: model nhỏ (NanoDet-Plus "m", YOLO11 "n"), INT8, dải ảnh 640×224, AI chạy nhịp riêng.

### 3.2. Màn hình LCD 3.5" SPI
| Thông số | Giá trị trong dự án |
|---|---|
| Chip điều khiển | **ILI9486** (driver kernel `fbtft`) |
| Độ phân giải | **480×320** (`adas.env`: `size=480x320`, kích thước thật 73×49 mm) |
| Overlay | `dtoverlay=piscreen,speed=32000000,rotate=90,fps=20` |
| Cảm ứng | **ADS7846** (hoặc XPT2046 tương thích) → `/dev/input/touch-lcd` |
| Thiết bị | `/dev/fb-lcd` (alias udev; thường là `fb1`) |

Vì sao HUD **vẽ bằng phần mềm**, không dùng GPU? Màn SPI không nối với GPU; mọi điểm ảnh phải được CPU gửi qua dây SPI. 20 khung/s ở 32 MHz là giới hạn hợp lý của đường truyền này.

### 3.3. Camera
- Camera **USB chuẩn UVC**, đọc qua V4L2/GStreamer, alias `/dev/adas-cam`.
- Luật udev có dòng riêng cho mã thiết bị Logitech `046d:0825` (webcam Logitech C270).
- Có sẵn file hiệu chỉnh `calib/picam.json` cho camera Pi, và `calib/video_default.json` khi chạy từ file video.
- App thu ảnh rộng về 640 px ngang; NanoDet nhận 320×320, tsr17 nhận dải 640×224.

### 3.4. OBD-II
- Adapter ELM327 USB (`/dev/ttyUSB0..3`, `/dev/ttyACM0..1`) hoặc Bluetooth (`/dev/rfcomm0`); app tự dò cổng bằng lệnh `ATZ`.
- Chỉ đọc tốc độ (trang 03).
- Wi-Fi và Bluetooth của Pi **dùng chung một chip sóng** — đó là lý do app không thử kết nối Bluetooth quá dày.

### 3.5. Lưu trữ
Thẻ **microSD**, ghi image `.wic.bz2` do Yocto tạo bằng `flash_sd.sh`.
> Quy tắc an toàn: **không rút thẻ SD khi Pi đang có điện** — dễ hỏng hệ thống file.

---

## 4. Tự kiểm tra

1. LCD nối với Pi qua chuẩn gì? Vì sao nó giới hạn tốc độ khung hình?
2. NEON giúp gì cho AI?
3. Vì sao ảnh splash lưu ở định dạng RGB565?
4. Vì sao app thử lại Bluetooth thưa, không liên tục?
5. Nếu cắm camera khác hãng, app có nhận không?

<details><summary>Đáp án gợi ý</summary>

1. SPI; mọi điểm ảnh phải truyền qua dây SPI 32 MHz.
2. Xử lý nhiều phép nhân-cộng cùng một lệnh.
3. Đúng định dạng màn hình → chép thẳng, không cần chuyển đổi.
4. Wi-Fi và Bluetooth chung chip; thử dày làm Wi-Fi chập chờn.
5. Có, nếu là camera UVC — luật udev chung gán `/dev/adas-cam` cho camera USB đầu tiên.
</details>

---

[← Trang trước: Yocto](05_YOCTO_EMBEDDED_LINUX.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Mạng & Triển khai →](07_MANG_VA_TRIEN_KHAI.md)
