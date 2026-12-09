# Trang 04 — Lập Trình Hệ Thống: C++ & Qt

[← Trang trước: Thuật toán ADAS](03_THUAT_TOAN_ADAS.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Yocto →](05_YOCTO_EMBEDDED_LINUX.md)

> **Câu hỏi của trang này:** Toàn bộ những gì ở trang 01–03 được viết thành chương trình như thế nào để **chạy kịp thời gian thực** trên một máy tính nhỏ, và vẽ được lên màn hình?

---

## 1. Ý tưởng đời thường

Hãy nghĩ tới một **nhà bếp nhà hàng**:
- Có nhiều đầu bếp (**luồng**), mỗi người đứng một bếp (**nhân CPU**).
- Món nhanh (rau xào) ra liên tục; món lâu (vịt quay) nấu riêng, xong lúc nào bưng lúc đó.
- Bồi bàn (**giao diện**) không được đứng chờ vịt quay — khách sẽ bỏ về.

Chương trình ADAS tổ chức y như vậy.

---

## 2. Khái niệm cốt lõi

### 2.1. C++ và vì sao chọn nó
C++ là ngôn ngữ **biên dịch** thành mã máy, chạy rất nhanh và kiểm soát được bộ nhớ — quan trọng trên Pi yếu. Dự án dùng chuẩn **C++17**. Python dễ viết hơn nhưng chậm hơn nhiều, nên chỉ dùng cho công cụ trên PC (trang 08).

### 2.2. Header-only
Phần lớn logic nằm trong file **`.hpp`** (vừa khai báo vừa chứa code). Dễ đem đi dùng lại: file test chỉ cần `#include` là chạy được cùng thuật toán với app thật.

### 2.3. Luồng (thread) và các công cụ đi kèm
| Công cụ C++ | Ví dụ đời thường |
|---|---|
| `std::thread` | Thuê thêm một đầu bếp |
| `std::mutex` | Chìa khoá tủ lạnh — mỗi lúc chỉ một người mở |
| `std::condition_variable` | Chuông "món xong rồi" — đầu bếp ngủ cho tới khi chuông kêu |
| `std::atomic` | Bảng ghi số mà ai cũng đọc/ghi an toàn không cần chìa khoá |
| `std::unique_ptr` | Đồ vật có đúng một chủ; chủ đi thì đồ tự được dọn |

**Race condition** (tranh chấp): hai luồng cùng sửa một biến cùng lúc → kết quả hỏng ngẫu nhiên. Mutex ngăn điều đó.

### 2.4. Gắn luồng vào nhân (CPU affinity)
`pthread_setaffinity_np(...)` bắt một luồng **chỉ chạy trên nhân chỉ định**. Như phân mỗi đầu bếp một bếp riêng: không giành bếp của nhau.

### 2.5. Qt
**Qt** là bộ thư viện C++ lớn để làm giao diện. Hai khái niệm phải nắm:
- **Signal / slot**: một đối tượng "phát tín hiệu" (*signal*), đối tượng khác "nghe" (*slot*). Như chuông cửa: bấm (signal) → chuông kêu (slot); người bấm không cần biết chuông ở đâu.
- **`Q_PROPERTY`**: khai báo một thuộc tính mà giao diện **tự cập nhật** khi nó đổi.

### 2.6. QML
Ngôn ngữ **mô tả** giao diện (gần giống HTML + CSS). Bạn nói "ở đây có chữ hiển thị `adasBackend.speed`", Qt tự vẽ lại mỗi khi tốc độ đổi — không phải viết code "xoá rồi vẽ lại".

### 2.7. CMake
Dự án C++ có nhiều file, nhiều thư viện. **CMake** đọc file `CMakeLists.txt` mô tả "build cái gì, từ file nào, link thư viện nào" rồi sinh lệnh build. Cùng một `CMakeLists.txt` dùng được cho cả laptop (x86) và Pi (ARM, qua Yocto).

---

## 3. Trong dự án của bạn

### 3.1. Kiến trúc "Hybrid Dual-Cadence" (hai nhịp)
"Hai nhịp" = phần nhanh chạy **mỗi khung**, phần AI chậm chạy **nhịp riêng** và gửi kết quả về khi xong.

```
Nhân 0  : Qt (vẽ HUD) + GStreamer           + 1 luồng nhận biển báo
Nhân 1  : FAST PATH  — mỗi khung: vạch làn CV, tracker xe, FCW (mục tiêu 25 FPS)
Nhân 2  : NanoDet INT8 — tìm xe, ~5 lần/s
Nhân 0+3: tsr17 INT8 — biển báo, 2 luồng, ~1.6 lần/s
```
(Theo `CameraWorker.h` và `adas.env`: `ADAS_AI_CORES=2`, `ADAS_DET_THREADS=1`, `ADAS_TSR_CORES=0,3`, `ADAS_TSR_THREADS=2`.)

```mermaid
sequenceDiagram
    participant Cam as Camera
    participant Fast as Fast path (nhân 1)
    participant AI as NanoDet (nhân 2)
    participant UI as HUD (nhân 0)
    Cam->>Fast: khung 1
    Fast->>AI: gửi khung 1 (AI đang rảnh)
    Fast->>UI: kết quả khung 1 (dùng hộp xe cũ)
    Cam->>Fast: khung 2..5
    Fast->>UI: kết quả mỗi khung
    AI-->>Fast: hộp xe của khung 1 (trễ ~0.2 s)
    Note over Fast: box flow đưa hộp về khung hiện tại
```

Bài học thật ghi trong `adas.env`: trước đây hai model AI **dùng chung nhân 3** → nhân đó bận 98 %, cả hai cùng chậm. Tách nhân ra thì hết.

### 3.2. Gửi dữ liệu lên giao diện một lần mỗi khung
Luồng xử lý **không được** đụng trực tiếp vào giao diện (Qt bắt buộc giao diện chỉ được sửa từ luồng chính). Nên dự án gói mọi thứ HUD cần vào **một** struct `HudState` (fps, tốc độ, trạng thái làn, mức cảnh báo, xe dẫn đầu, biển báo, trạng thái OBD, tiến độ hiệu chỉnh…) và gửi **một lần** mỗi khung bằng `QMetaObject::invokeMethod`, thay vì 14 lần riêng lẻ như trước.

### 3.3. `AdasController.h` — cầu nối C++ ↔ QML
Khai báo **30** thuộc tính `Q_PROPERTY`, ví dụ:
```cpp
Q_PROPERTY(double fps   READ fps   WRITE setFps   NOTIFY fpsChanged)
Q_PROPERTY(int    speed READ speed WRITE setSpeed NOTIFY speedChanged)
Q_PROPERTY(int threatLevel READ threatLevel WRITE setThreatLevel NOTIFY threatLevelChanged)
```
Trong QML chỉ cần viết `adasBackend.speed` — khi C++ gọi `setSpeed()`, signal `speedChanged` phát ra, QML tự vẽ lại.

### 3.4. Giao diện QML (`qml/`, ~1300 dòng)
| File | Vai trò |
|---|---|
| `Main.qml` | Màn hình HUD chính |
| `SegmentDisplay.qml`, `SevenSegmentDigit.qml` | Số kiểu đồng hồ LED 7 đoạn |
| `Telltale.qml` | Đèn báo (như đèn trên taplo xe) |
| `SignIcon.qml` | Vẽ biểu tượng biển báo |
| `PixRect.qml` | Khối chữ nhật căn theo pixel (màn nhỏ cần nét) |

Không dùng OpenGL — vẽ bằng **phần mềm** thẳng vào framebuffer (`QT_QUICK_BACKEND=software`, `QT_QPA_PLATFORM=linuxfb`, trang 05). Cảm ứng qua `evdevtouch`.

### 3.5. Báo "còn sống" cho systemd — `app/main_qt.cpp`
- HUD lên xong → gửi `READY=1`.
- Mỗi giây gửi `WATCHDOG=1` — **chỉ khi pipeline còn khoẻ** (hoặc trong 20 s đầu đang khởi động).
- Pipeline treo → không gửi → sau 10 s systemd giết và khởi động lại app (trang 05).
- Code tự viết hàm `sdNotify` nhỏ (gửi một gói tin tới `$NOTIFY_SOCKET`), không cần link thư viện libsystemd.

### 3.6. MJPEG server — `MjpegServer.hpp`
- Một **web server tự viết bằng socket** C++, cổng **8080**, có trang dashboard "ADAS AI Studio".
- **MJPEG**: gửi liên tục từng ảnh JPEG trong một kết nối HTTP (`multipart/x-mixed-replace`). Trình duyệt nào cũng xem được như video, không cần app.
- Luồng của server cũng được gắn nhân riêng để không giành CPU của phần ADAS.

### 3.7. CMake trong dự án
`CMakeLists.txt` build:
- `adas_pi4` — app chính có HUD Qt (chạy trên Pi và trên laptop).
- `adas_main` — bản không giao diện.
- Các chương trình test: `test_noise`, `test_calib`, `test_full`, `test_pipeline`, `test_flow`, `test_dual_engine`, `test_adas_pipeline`, `test_ab_comparison`…

Bản build cho laptop nằm ở `build-x86/`.

---

## 4. Tự kiểm tra

1. Vì sao không chạy NanoDet ngay trong luồng vẽ giao diện?
2. Mutex dùng để làm gì?
3. `Q_PROPERTY` + `NOTIFY` giúp QML điều gì?
4. Vì sao gộp dữ liệu HUD vào một `HudState` thay vì gửi từng giá trị?
5. Nếu pipeline bị treo, ai phát hiện và xử lý?

<details><summary>Đáp án gợi ý</summary>

1. NanoDet mất ~0.2 s → giao diện sẽ đứng hình.
2. Ngăn hai luồng sửa cùng dữ liệu một lúc.
3. QML tự cập nhật khi giá trị đổi.
4. Ít lần chuyển luồng hơn (1 thay vì 14), nhẹ hơn và nhất quán.
5. App ngừng gửi WATCHDOG=1 → systemd khởi động lại sau 10 s.
</details>

---

[← Trang trước: Thuật toán ADAS](03_THUAT_TOAN_ADAS.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Yocto →](05_YOCTO_EMBEDDED_LINUX.md)
