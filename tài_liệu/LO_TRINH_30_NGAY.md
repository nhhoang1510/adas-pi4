# Lộ trình học 30 ngày — hiểu trọn dự án ADAS trên Raspberry Pi 4

Viết ngày 27/11/2026. Đây là bản **nén 1 tháng** của `LO_TRINH_HOC.md` (bản 11–13 tuần). Khác với bản dài, ở đây **phần kiến thức được viết sẵn để đọc ngay**, không chỉ trỏ sang tài liệu khác. Mỗi con số đều lấy từ mã nguồn hoặc từ `BAN_CHAT_KY_THUAT.md`.

**Giả định**: học 2–3 giờ mỗi ngày, 30 ngày liên tục. Ngày thứ 7, 14, 21 là ngày ôn và thực hành, nhẹ hơn.

**Khuôn của mỗi ngày**
1. **Mục tiêu hôm nay** — cuối ngày phải làm được gì.
2. **Kiến thức cần đọc** — phần lý thuyết, viết đủ để hiểu mà không cần mở sách. Đọc chậm, có giấy bút.
3. **Ứng dụng vào dự án** — kiến thức đó nằm ở file nào, con số nào, quyết định nào.
4. **Đọc trong repo** — thứ tự đọc tài liệu và code (chỉ đọc phần được chỉ).
5. **Thực hành** — 20–40 phút, để kiểm chứng.
6. **Tự kiểm tra** — trả lời được bằng lời của mình thì mới sang ngày tiếp.

**Viết tắt đường dẫn**: `APP/` = `sources/meta-adas/recipes-apps/adas-app/files/adas-app/`. `BCKT` = `BAN_CHAT_KY_THUAT.md`. `KT` = `KIEN_THUC_ADAS.md`.

**Quy tắc chung**
- Đọc "Kiến thức cần đọc" trước, rồi tài liệu repo, cuối cùng mới mở code. Mở code trước sẽ chìm.
- Mỗi tuần viết **một trang A4** bằng lời của mình, không chép.
- Chỉ học đúng phần dự án dùng. Ví dụ Kalman chỉ cần hiểu dự đoán và cập nhật, không cần chứng minh tối ưu.
- Gặp từ lạ thì tra "Từ điển siêu ngắn" ở cuối `kien_thuc/00_MUC_LUC.md`.

## Bản đồ 30 ngày

| Tuần | Ngày | Chủ đề | Kết quả cuối tuần |
|---|---|---|---|
| 1 | 1–7 | Tổng quan, phần cứng, OpenCV, **hình học một camera** | Tính tay được khoảng cách từ pixel; hiểu vì sao sai số tăng theo z² |
| 2 | 8–14 | **Vạch làn bằng CV cổ điển**, khớp bền vững, Kalman, LDW | Đọc hiểu `lane_detector.hpp`; giải thích từng luật cảnh báo lệch làn |
| 3 | 15–21 | **Mạng nơ-ron trên Pi**, theo vết, khoảng cách, FCW, biển báo | Chạy ONNX bằng Python, hiểu INT8, giải thích trần vật lý của FCW |
| 4 | 22–30 | OBD, **C++ đa luồng**, Qt, web, Linux nhúng, Yocto, tổng hợp | Vẽ lại kiến trúc 4 nhân; truy ngược mọi số trên HUD về pixel; làm một bài tập lớn |

---

# TUẦN 1 — Nền móng: hệ thống, phần cứng và hình học một camera

---

## Ngày 1 — Bức tranh toàn cảnh và ràng buộc gốc

### Mục tiêu hôm nay
- Nói lại bằng 5 câu: hệ thống làm gì, gồm những khối nào, dữ liệu chảy từ đâu đến đâu.
- Nêu được **ba hệ quả** của việc Pi 4 không đủ sức chạy mọi thứ ở mọi khung hình.
- Chạy được app trên laptop với video mẫu.

### Kiến thức cần đọc

**1. ADAS là gì.** ADAS (Advanced Driver Assistance Systems) là hệ thống *hỗ trợ* người lái: nó quan sát và cảnh báo, không điều khiển xe. Theo thang SAE, đây là mức 0 (chỉ cảnh báo). Dự án có ba chức năng:
- **LDW** (Lane Departure Warning): báo khi bánh xe sắp đè lên hoặc vượt vạch làn mà tài xế không chủ động.
- **FCW** (Forward Collision Warning): báo khi xe phía trước quá gần so với tốc độ hiện tại.
- **TSR** (Traffic Sign Recognition): nhận ra biển báo, đặc biệt là biển giới hạn tốc độ và số trên biển.

**2. Khung hình và nhịp.** Video là chuỗi ảnh. Ở 30 khung/giây (FPS), mỗi khung chỉ có **33 ms** để xử lý nếu muốn theo kịp. Mọi thuật toán trong dự án đều phải trả lời câu hỏi: "chạy trong bao nhiêu ms, và chạy ở nhịp nào?"

**3. Ngân sách phần cứng.** Raspberry Pi 4 có 4 nhân Cortex-A72 khoảng 1,5 GHz với lệnh vector NEON 128 bit. Không có NPU (bộ tăng tốc mạng nơ-ron). GPU VideoCore VI không chạy được ONNX Runtime, và vì màn hình nối qua SPI nên GPU cũng không vẽ được giao diện. Mọi thứ đều do 4 nhân CPU gánh.

**4. Chi phí đo thật trên Pi.** Detector xe NanoDet INT8 mất **85 ms** mỗi lần chạy. Detector biển báo INT8 mất **324 ms** mỗi lần (2 luồng). Chỉ hai mạng nơ-ron này đã vượt ngân sách một khung (33 ms) nhiều lần. Từ đây có ba hệ quả, và gần như mọi quyết định của dự án đều là hệ quả của chúng:

| Hệ quả | Nghĩa là gì | Dự án làm gì |
|---|---|---|
| Không thể chạy mọi thứ ở mọi khung | Phần rẻ chạy mỗi khung, phần đắt chạy thưa | Kiến trúc **nhiều nhịp**: vạch làn + theo vết mỗi khung; NanoDet ~5 lần/s; biển báo ~1,6 lần/s. Khoảng trống lấp bằng dự đoán (Kalman) và hình học (optical flow) |
| Mỗi pixel đưa vào mạng phải đáng tiền | Thời gian chạy tỷ lệ gần tuyến tính với số pixel | Letterbox, ô nhìn xa đặt vào vùng đệm, dải 640×224 cho biển báo, lượng tử hoá INT8 |
| Giải được bằng hình học thì không dùng mạng | Hình học gần như miễn phí, xác định, gỡ lỗi được | Vạch làn, khoảng cách, hiệu chỉnh, chuyển động của xe đều bằng hình học và lọc thống kê |

**Nguyên tắc ngầm của cả dự án**: mạng nơ-ron chỉ làm việc mà hình học không làm được, tức là *nhận ra* "đây là xe", "đây là biển 60". Mọi thứ còn lại do hình học và thống kê đảm nhận.

**5. Luồng dữ liệu.** Hãy ghim sơ đồ này vào đầu, mọi ngày sau đều quay về nó:

```
Camera USB ──► khung 640×360 ──┬──► FAST PATH (mỗi khung, nhân 1): mask vạch → BEV → khớp → Kalman → LDW
                               │                                   tracker xe (dự đoán) → FCW
                               ├──► NanoDet INT8 (≈5 lần/s, nhân 2) ──► hộp xe (trễ ≈0,2 s) ──► kéo về khung hiện tại bằng optical flow ──► tracker
                               └──► TSR YOLO11n INT8 (≈1,6 lần/s, nhân 0+3) ──► hộp biển ──► bộ đọc số ──► bỏ phiếu theo track
ELM327 OBD-II ──► tốc độ xe (10 lần/s) ──► FCW (headway), HUD, hiệu chỉnh thang đo
Kết quả mỗi khung ──► HudState ──► HUD Qt/QML trên LCD 480×320 (nhân 0)
                 └──► MJPEG + dashboard web cổng 8080
```

### Ứng dụng vào dự án
- Việc phân nhân nằm trong `sources/meta-adas/recipes-apps/adas-app/files/adas.env`: `ADAS_AI_CORES=2`, `ADAS_DET_THREADS=1`, `ADAS_TSR_CORES=0,3`, `ADAS_TSR_THREADS=2`. Hai mô hình AI không dùng chung nhân nào (trước đây chung nhân 3 làm nhân đó bận 98 %).
- `ADAS_CV_ONLY=1` tắt NanoDet, chỉ dùng thị giác cổ điển. Đây là cách nhìn thấy "phần hình học" tách riêng khỏi "phần mạng".
- Hai tài liệu cũ `ADAS_PROJECT_SUMMARY.md` và `BAO_CAO_DU_AN.md` còn nói về YOLOPv2. App hiện tại **không dùng** YOLOPv2. Chỉ đọc để biết lịch sử.

### Đọc trong repo
1. `kien_thuc/00_MUC_LUC.md` (toàn bộ, ngắn).
2. `KT` phần "Bản đồ tổng quan" (sơ đồ mermaid).
3. `BCKT` mục 0 "Ràng buộc gốc". Mục quan trọng nhất của toàn tài liệu, đọc hai lần.
4. `TONG_KET_CONG_VIEC.md` lướt nhanh để biết lịch sử.

### Thực hành
```bash
cd ~/demo/yocto-adas
./run_laptop.sh                 # video mặc định test_chuan.mp4, có NanoDet
./run_laptop.sh test_chuan.mp4 --cv   # chỉ thị giác cổ điển
```
Mở `http://localhost:8080` để xem dashboard. Quan sát: HUD hiện gì, cảnh báo xuất hiện khi nào, bản `--cv` khác bản thường ở đâu.

### Tự kiểm tra
- Vẽ lại sơ đồ luồng dữ liệu không nhìn tài liệu.
- Ba hệ quả của ngân sách tính toán là gì? Mỗi hệ quả dẫn đến quyết định nào trong dự án?
- Vì sao có thể nói "mạng nơ-ron chỉ làm việc mà hình học không làm được"?

---

## Ngày 2 — Phần cứng và đường đi của một khung hình

### Mục tiêu hôm nay
- Kể được một khung hình đi qua những tầng nào từ cảm biến camera đến `cv::Mat` trong app.
- Giải thích vì sao màn hình phải vẽ bằng CPU và vì sao overlay chỉ 20 fps.
- Biết ELM327 là gì và nó nói chuyện với app qua đường nào.

### Kiến thức cần đọc

**1. Raspberry Pi 4.** SoC BCM2711: 4 nhân Cortex-A72, mỗi nhân có cache L1 riêng (32 KB lệnh + 48 KB dữ liệu), cache L2 **1 MB dùng chung** cho cả 4 nhân. Băng thông RAM thực tế khoảng 4 GB/s. Hai con số này sẽ quay lại ở tuần 4: cache riêng mỗi nhân là lý do phải *ghim luồng vào nhân*, băng thông RAM là lý do thêm luồng cho một mô hình không giúp nhanh gấp đôi.

**2. Camera USB: UVC → V4L2 → GStreamer → OpenCV.**
- Camera USB theo chuẩn **UVC** (USB Video Class). Kernel Linux có driver `uvcvideo` (tùy chọn `CONFIG_USB_VIDEO_CLASS`) biến nó thành thiết bị **V4L2** (Video4Linux2) tại `/dev/video0`.
- Camera xuất khung ở hai dạng phổ biến: **MJPEG** (mỗi khung là một ảnh JPEG, cần giải mã) và **YUYV** (thô, không nén, tốn băng thông USB nên chỉ đạt vài FPS ở độ phân giải cao). Logitech C270 ở 640×480 cho 30 fps MJPEG.
- **GStreamer** là bộ khung xử lý đa phương tiện kiểu "ống nước": `v4l2src ! image/jpeg ! jpegdec ! videoconvert ! appsink`. Mỗi phần tử là một bước; `appsink` đưa khung ra cho app.
- OpenCV mở ống đó bằng `cv::VideoCapture(pipeline, cv::CAP_GSTREAMER)` và trả về `cv::Mat` kênh BGR.
- App resize khung rộng hơn 640 px về 640 px ngang. Mọi con số pixel trong các ngày sau đều tính ở bề rộng 640.

**3. Màn LCD 3,5 inch qua SPI.**
- Driver **ILI9486** điều khiển tấm LCD 480×320. Nó nhận dữ liệu qua **SPI** (bus nối tiếp 4 dây), không nối với bộ hiển thị HDMI của GPU.
- Kernel có driver **fbtft** (`CONFIG_FB_TFT_ILI9486`) tạo ra một **framebuffer** `/dev/fb1`: vùng nhớ mà ghi pixel vào là màn hình hiện. Mỗi lần cập nhật, driver đẩy cả vùng nhớ đó qua dây SPI.
- Tính: 480×320 điểm × 16 bit × 20 khung/s ≈ **49 Mbit/s**, sát giới hạn SPI 32 MHz. Vì vậy overlay chỉ cập nhật 20 fps, và vẽ bằng GPU vô nghĩa (vẽ xong vẫn phải đọc về CPU rồi đẩy qua SPI).
- Cảm ứng điện trở dùng chip **ADS7846** (hoặc bản sao XPT2046), cũng qua SPI, kernel tạo `/dev/input/eventX`.

**4. Bộ đọc OBD-II ELM327.**
- Mọi xe từ khoảng 2008 có cổng OBD-II 16 chân dưới tay lái, nói chuyện qua bus **CAN**.
- **ELM327** là một vi điều khiển "phiên dịch": một bên nói CAN với xe, bên kia là cổng nối tiếp (serial) nói chuyện bằng chữ với máy tính. Qua USB nó hiện thành `/dev/ttyUSB0`; qua Bluetooth dùng profile SPP (Serial Port Profile) và Linux tạo `/dev/rfcomm0`.
- App chỉ hỏi nó một thứ: tốc độ xe, tối đa 10 lần/s. Chi tiết lệnh học ở ngày 22.

**5. udev và tên thiết bị ổn định.** Tên `/dev/video0`, `/dev/fb1` có thể đổi tuỳ thứ tự cắm. **udev** là dịch vụ chạy luật khi thiết bị xuất hiện; luật dạng `SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", SYMLINK+="adas-cam"` tạo liên kết `/dev/adas-cam` luôn trỏ đúng camera. Dự án tạo ba alias: `/dev/fb-lcd`, `/dev/input/touch-lcd`, `/dev/adas-cam`.

### Ứng dụng vào dự án
- `recipes-core/adas-base-config/files/90-adas.rules`: ba alias trên.
- `files/adas-launch.sh`: tìm framebuffer LCD theo tên driver → `/dev/fb-lcd` → `fb1` → `fb0`, chờ camera và cảm ứng rồi `exec` app.
- `APP/CameraWorker.h` hàm `autoFindAndOpenGStreamer`: dò camera, tự nối lại khi mất tín hiệu, có chế độ mô phỏng khi không có camera.
- Kernel: `recipes-kernel/linux/files/adas-display.cfg` bật đúng các driver ở trên.

### Đọc trong repo
1. `kien_thuc/06_PHAN_CUNG.md`.
2. `KT` mục 2.1, 5.5, 5.6, 6.
3. `90-adas.rules`, `adas-launch.sh`, `adas-display.cfg` (đều ngắn).

### Thực hành
Trên laptop, nếu có webcam:
```bash
v4l2-ctl --list-devices
v4l2-ctl -d /dev/video0 --list-formats-ext | head -40   # xem MJPEG / YUYV và fps từng độ phân giải
ls -l /dev/fb*
```
Ghi lại: webcam của bạn cho MJPEG 30 fps ở độ phân giải nào.

### Tự kiểm tra
- Một khung đi qua: cảm biến → ? → ? → ? → `cv::Mat`. Điền vào.
- Vì sao màn SPI khiến GPU trở nên vô ích cho giao diện? Con số 49 Mbit/s tính ra sao?
- udev alias giải quyết vấn đề gì?

---

## Ngày 3 — Ảnh số và OpenCV vừa đủ

### Mục tiêu hôm nay
- Dùng được 8 hàm OpenCV mà dự án dựa vào, biết mỗi hàm làm gì về mặt toán.
- Hiểu hệ toạ độ ảnh để các công thức hình học ngày 4–5 không bị lộn trục.

### Kiến thức cần đọc

**1. Ảnh là ma trận.** Ảnh xám 640×360 là ma trận 360 hàng × 640 cột, mỗi ô là số 0–255. Ảnh màu có 3 kênh; OpenCV lưu thứ tự **BGR** (xanh dương, xanh lá, đỏ), không phải RGB. Chi tiết này gây một lỗi thật trong dự án (ngày 16).

**2. Hệ toạ độ.** Gốc ở **góc trên trái**. `u` là cột (tăng sang phải), `v` là hàng (tăng *xuống dưới*). Ghi nhớ: "điểm ở thấp hơn trong ảnh" nghĩa là `v` lớn hơn, và trong ảnh đường, thấp hơn nghĩa là **gần xe hơn**.

**3. `cv::Mat`.** Có `rows`, `cols`, `type()` (ví dụ `CV_8UC1` xám, `CV_8UC3` màu), `step` (số byte mỗi hàng). Cắt vùng `img(cv::Rect(x, y, w, h))` tạo **view** dùng chung bộ nhớ, không sao chép; muốn bản riêng thì `.clone()`. Cấp phát `cv::Mat` mới trong vòng lặp 30 lần/s là tốn (gọi `malloc`, phân mảnh); dự án cố ý tái dùng bộ đệm (mục "Heap trong vòng lặp" của `README_VI.md`).

**4. Tám phép toán dự án dùng.**

| Hàm | Làm gì | Dự án dùng ở đâu |
|---|---|---|
| `cvtColor(BGR→GRAY)` | Y = 0,299R + 0,587G + 0,114B | Mask vạch, optical flow, bộ đọc số (crop xám) |
| `resize` | Thu phóng; `INTER_AREA` khi thu nhỏ (trung bình vùng), `INTER_LINEAR` khi phóng | Về 640 px ngang; ảnh xám nhỏ cho box flow; letterbox |
| `medianBlur` / trung vị tự viết | Thay mỗi điểm bằng trung vị lân cận; xoá muối tiêu, không làm mờ cạnh | Trung vị **dọc 3 điểm** trong mask vạch |
| `Sobel` | Đạo hàm ảnh theo x hoặc y, cho biết cạnh | Dự án *không* dùng Sobel cho vạch (ngày 8 giải thích vì sao), nhưng cần biết để so sánh |
| `connectedComponentsWithStats` | Gán nhãn từng cụm điểm liền nhau, trả về bbox và diện tích | Lọc vệt trong BEV theo hình dạng |
| `warpPerspective` | Áp một ma trận 3×3 (homography) lên ảnh | Tạo ảnh nhìn từ trên xuống (BEV) |
| `calcOpticalFlowPyrLK` | Theo dõi điểm giữa hai khung (Lucas–Kanade có pyramid) | Kéo hộp xe trễ 0,2 s về khung hiện tại; ego-motion |
| `matchTemplate(TM_CCOEFF_NORMED)` | Tìm mẫu nhỏ trong ảnh lớn bằng tương quan chuẩn hoá | Bám biển báo giữa hai lần chạy detector |

**5. Ngưỡng và mặt nạ (mask).** Mask là ảnh nhị phân 0/255 đánh dấu "điểm này thuộc vạch". Toàn bộ bước tìm vạch bắt đầu bằng việc tạo một mask tốt; mask tốt thì mọi bước sau dễ, mask xấu thì không bộ lọc nào cứu được.

### Ứng dụng vào dự án
- `APP/lane_detector.hpp`: mask (trung vị dọc, so sánh hai bên), BEV (`warpPerspective`), connected components.
- `APP/box_flow.hpp`: `calcOpticalFlowPyrLK` trên ảnh xám thu nhỏ.
- `APP/traffic_sign_engine.hpp`: `matchTemplate` để bám biển.
- Hệ toạ độ: mọi công thức `z = f·h/(v − v_h)` ở ngày 5 dùng `v` tăng xuống dưới, nên `v > v_h` là "dưới chân trời".

### Đọc trong repo
1. `kien_thuc/02_THI_GIAC_MAY_TINH.md` phần khái niệm cốt lõi.
2. `APP/README_VI.md` mục "Heap trong vòng lặp".

### Thực hành
Viết `~/claude_scratch/hoc/ngay03.py` (tạo thư mục nếu chưa có):
```python
import cv2
cap = cv2.VideoCapture('/home/hoang/demo/yocto-adas/test_chuan.mp4')
ok, bgr = cap.read()
h, w = bgr.shape[:2]
print('kích thước', w, h)
if w > 640:
    bgr = cv2.resize(bgr, (640, int(h * 640 / w)), interpolation=cv2.INTER_AREA)
gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
vh = int(0.42 * gray.shape[0])          # horizon_y_ratio mặc định
cv2.line(bgr, (0, vh), (639, vh), (0, 255, 0), 1)
cv2.imwrite('/home/hoang/claude_scratch/hoc/ngay03_horizon.png', bgr)
print('chân trời ở hàng', vh)
```
Mở ảnh ra, xem đường xanh có trùng chỗ hai vạch làn chụm lại không.

### Tự kiểm tra
- Trong ảnh, điểm "gần xe" có `v` lớn hay nhỏ? Vì sao?
- Vì sao `img(Rect)` không tốn bộ nhớ nhưng `clone()` thì có? Điều đó liên quan gì đến 30 khung/s?
- Kể tên 3 hàm OpenCV và việc dự án dùng chúng.

---

## Ngày 4 — Mô hình camera lỗ kim

### Mục tiêu hôm nay
- Viết lại được công thức chiếu từ điểm 3D ra pixel.
- Tính được tiêu cự theo pixel từ góc nhìn và bề rộng ảnh.
- Giải thích được đường chân trời là gì và vì sao độ chúc của camera dịch nó.

### Kiến thức cần đọc

**1. Lỗ kim.** Tưởng tượng một hộp kín có lỗ nhỏ ở mặt trước. Tia sáng từ mỗi điểm ngoài đời đi thẳng qua lỗ và đập vào mặt sau. Ảnh tạo thành lật ngược, nhưng để tiện ta vẽ mặt phẳng ảnh ở *phía trước* lỗ, cách lỗ một khoảng `f` (tiêu cự). Mọi camera thật, sau khi bỏ biến dạng ống kính, đều xấp xỉ được bằng mô hình này.

**2. Hệ toạ độ camera.** Gốc tại lỗ kim. `X` sang phải, `Y` *xuống dưới*, `Z` hướng ra trước (theo hướng nhìn). Chọn `Y` xuống để khớp với `v` của ảnh tăng xuống.

**3. Phép chiếu.** Một điểm `(X, Y, Z)` rơi vào pixel:
```
u = f · X / Z + c_x
v = f · Y / Z + c_y
```
`(c_x, c_y)` là tâm ảnh (nơi trục `Z` xuyên qua mặt phẳng ảnh), thường gần giữa ảnh. `f` ở đây tính bằng **pixel**, không phải milimét: nó là "cách lỗ kim bao nhiêu pixel thì mặt phẳng ảnh có đúng kích cỡ của cảm biến". Ý nghĩa trực giác: vật rộng `W` mét ở cách `Z` mét sẽ rộng `f·W/Z` pixel. Xa gấp đôi thì nhỏ còn một nửa.

**4. Từ góc nhìn ra tiêu cự.** Nếu ảnh rộng `W_px` pixel và góc nhìn ngang (HFOV) là `θ`, thì nửa bề rộng ảnh tương ứng nửa góc nhìn:
```
tan(θ/2) = (W_px / 2) / f    →    f = (W_px / 2) / tan(θ/2)
```
Ví dụ dự án dùng để tính: ảnh 640 px, HFOV 70° → `f = 320 / tan 35° ≈ 457 px`. Camera thật trên Pi (Logitech C270, khoảng 62°) → `f ≈ 530 px`. Ống kính hẹp hơn thì `f` lớn hơn, vật ở xa to hơn trong ảnh, nhưng thấy ít hai bên hơn.

**5. Đường chân trời.** Lấy mặt đường phẳng. Các điểm trên đường càng xa thì `Z → ∞`, và `v = f·Y/Z + c_y → c_y` (với camera nhìn ngang). Vậy mọi điểm ở vô cực của mặt đường chiếu về cùng một hàng `v_h`: đó là **đường chân trời** trong ảnh. Hai vạch làn song song cũng gặp nhau tại một điểm trên hàng đó, gọi là **điểm tụ** (vanishing point). Đây là cách tìm chân trời tự động ở ngày 6.

**6. Độ chúc (pitch) và độ nghiêng (roll).**
- Camera chúc xuống một góc `α` nhỏ thì chân trời dịch **lên** khoảng `f·tan α` pixel. Với `f ≈ 457`, mỗi 1° ≈ **8 px**. Vì vậy dự án không giữ `pitch` riêng mà gộp nó vào `v_h`: biết `v_h` là biết pitch.
- Roll (nghiêng trái phải) làm chân trời xiên. Dự án giả định roll = 0, vì camera gắn trên kính lái hầu như không nghiêng.

**7. Biến dạng ống kính.** Ống kính thật làm đường thẳng ở mép ảnh hơi cong (distortion). Dự án bỏ qua, vì vạch làn và xe thường ở vùng giữa ảnh nơi biến dạng nhỏ. Đây là một nguồn sai số được chấp nhận.

### Ứng dụng vào dự án
`APP/road_geometry.hpp` có struct `CameraCalibration` với đúng các tham số ở trên:

| Trường | Mặc định | Ý nghĩa |
|---|---|---|
| `hfov_deg` | 70 | góc nhìn ngang, dùng tính `f` qua `focalPx(frame_w)` |
| `camera_height_m` | 1,35 | `h`, chiều cao camera trên mặt đường |
| `horizon_y_ratio` | 0,42 | `v_h / H`, hàng chân trời theo tỷ lệ chiều cao ảnh |
| `hood_y_ratio` | 0,88 | hàng mép capô; dưới hàng này không nhìn thấy đường |
| `vanish_x_ratio` | 0,5 | cột "thẳng phía trước", tức yaw của camera |
| `camera_lateral_offset_m` | 0 | camera lệch khỏi trục xe bao nhiêu mét |

Hàm `focalPx()` chính là công thức mục 4. File hiệu chuẩn JSON nằm cạnh video (`test_chuan.mp4.calib.json`) hoặc trong `APP/calib/` (`video_default.json`, `picam.json`).

### Đọc trong repo
1. `BCKT` mục 1.1.
2. `APP/road_geometry.hpp` dòng 1–120 (struct `CameraCalibration` và `focalPx`).
3. `test_chuan.mp4.calib.json`, `APP/calib/video_default.json`, `APP/calib/picam.json`: đối chiếu từng trường với bảng trên.

### Thực hành
Tính tay rồi kiểm bằng Python:
- `f` cho (640 px, 70°), (640 px, 62°), (1280 px, 62°). Nhận xét: tăng độ phân giải gấp đôi thì `f` tăng bao nhiêu? Vật ở xa to lên bao nhiêu lần?
- Chân trời dịch bao nhiêu px khi camera chúc 0,5°? 2°?

### Tự kiểm tra
- Vật rộng 1,8 m ở cách 30 m rộng bao nhiêu px với `f = 457`? Với `f = 530`?
- Vì sao `v_h` đã "chứa" pitch? Nếu ai đó bảo bạn "camera chúc xuống 1°", bạn sửa số nào trong file calib và sửa bao nhiêu?
- Hai vạch làn song song vì sao lại gặp nhau trong ảnh?

---

## Ngày 5 — Mặt đường phẳng: từ pixel ra mét, và sai số tăng theo z²

### Mục tiêu hôm nay
- Tự suy ra công thức `z = f·h / (v − v_h)` từ phép chiếu ngày 4.
- Lập bảng sai số và giải thích vì sao LDW tự nhiên chính xác hơn FCW.

### Kiến thức cần đọc

**1. Vì sao một camera cần mặt phẳng.** Một pixel chỉ cho biết *hướng* tia sáng, không cho biết tia đó dài bao nhiêu. Muốn ra độ sâu, phải cắt tia với một mặt đã biết. Dự án dùng **mặt đường**: nó phẳng và nằm thấp hơn camera đúng `h` mét. Không có giả định đó, một camera không đo được khoảng cách (phải dùng stereo, radar, lidar, hoặc biết trước kích thước vật).

**2. Suy ra công thức.** Điểm trên mặt đường có `Y = h` (dưới camera `h` mét, `Y` hướng xuống). Theo ngày 4, `v − c_y = f·Y/Z = f·h/Z`. Với camera nhìn ngang thì `c_y = v_h`; nếu chúc thì pitch đã gộp vào `v_h`. Đặt `Δv = v − v_h` (số hàng pixel dưới chân trời):
```
z = f · h / Δv                 (khoảng cách dọc theo đường)
x = (u − c_x) · z / f = (u − c_x) · h / Δv      (vị trí ngang)
```
Nhận xét quan trọng: `x` **không chứa `f`**. Vị trí ngang chỉ phụ thuộc `h` và tỷ số pixel.

**3. Bảng cảm nhận** với `f·h = 457 × 1,35 ≈ 617`:

| Δv (px dưới chân trời) | z |
|---|---|
| 62 | 10 m |
| 31 | 20 m |
| 15 | 40 m |
| 10 | 60 m |

Từ 40 m ra 60 m chỉ cách nhau **5 hàng pixel**. Đó là mầm của mọi khó khăn.

**4. Lan truyền sai số.** Lấy đạo hàm theo `Δv`:
```
dz/dΔv = −f·h / Δv²     →     |dz| = z² / (f·h) · |dΔv|     →     |dz| / z = z / (f·h) · |dΔv|
```
Sai số **tương đối** tăng tuyến tính theo `z`, nên sai số **tuyệt đối** tăng theo `z²`. Bảng:

| z | Lệch 1 px | Xe chồng chềnh ±0,5° (≈ ±4 px) |
|---|---|---|
| 10 m | ±0,16 m (1,6 %) | ±0,6 m |
| 20 m | ±0,65 m (3 %) | ±2,6 m |
| 40 m | ±2,6 m (6,5 %) | ±10 m |
| 60 m | ±5,8 m (10 %) | ±23 m |

Xe phanh, qua gờ, chở nặng đều làm camera chúc ±0,5°, tức chân trời nhảy ±4 px. **Ngoài 40 m, khoảng cách theo điểm chạm đất gần như vô dụng.** Ngày 19 sẽ thấy code bù bằng phép đo thứ hai.

**5. Vì sao LDW chính xác hơn FCW.** LDW cần *vị trí ngang ở gần* (vạch cách bánh xe bao nhiêu, ở tầm 5–15 m, `Δv` 40–120 px): 1 px chỉ lệch vài phần trăm và không phụ thuộc `f`. FCW cần *khoảng cách ở xa* (Δv 10–30 px): 1 px lệch 3–10 %. Đây là đặc tính vật lý của camera đơn, không phải lỗi code.

**6. Capô.** Dưới hàng `hood_y_ratio = 0,88` là nắp capô, không có đường. Với `H = 360`, hàng 317 cho `Δv = 317 − 151 = 166` → `z ≈ 3,7 m`: đó là khoảng cách gần nhất mà điểm chạm đất còn thấy được. Xe gần hơn thì đáy bị capô che (ngày 19 xử lý).

### Ứng dụng vào dự án
- `APP/road_geometry.hpp`: các hàm chuyển pixel ↔ mét dùng đúng công thức trên; `estimateRange()` dùng phương sai `(4/Δv)²` cho phép đo điểm chạm đất, tức con số **4 px** chính là ±0,5° của mục 4.
- Khoảng cách được kẹp trong 2–120 m.
- Mọi ngưỡng của dự án (vạch cách bánh xe 0,30 m; xe cách 18 m; làn rộng 3,5 m) có nghĩa vật lý cố định nhờ làm việc trên mặt đất. Đổi camera chỉ đổi file hiệu chuẩn, không đổi ngưỡng.

### Đọc trong repo
1. `BCKT` mục 1.2 (đọc kỹ bảng).
2. `kien_thuc/02_THI_GIAC_MAY_TINH.md` phần đo khoảng cách.
3. `APP/road_geometry.hpp` dòng 120–186.

### Thực hành
Viết `ngay05.py`:
```python
import math
f = 320 / math.tan(math.radians(35)); h = 1.35
for dv in (10, 15, 20, 31, 40, 62, 120):
    z = f*h/dv
    print(f'dv={dv:4d}px  z={z:6.1f} m   lệch 1px: ±{z*z/(f*h):5.2f} m   lệch 4px: ±{4*z*z/(f*h):5.1f} m')
```
So với bảng mục 4. Rồi đổi `f = 530` (camera thật), xem sai số ở 60 m giảm bao nhiêu phần trăm.

### Tự kiểm tra
- Suy ra `z = f·h/Δv` từ `v = f·Y/Z + c_y` mà không nhìn.
- Vì sao sai số tuyệt đối tăng theo z² chứ không phải z?
- Ba lý do LDW tự nhiên chính xác hơn FCW?

---

## Ngày 6 — Thang đo không quan sát được và hiệu chuẩn tự động

### Mục tiêu hôm nay
- Giải thích "một camera chỉ đo được tỷ lệ" và kể ba nguồn kích thước thật của dự án.
- Hiểu RANSAC, trung vị, và hồi quy bền đủ để đọc `auto_calibrator.hpp`.
- Hiểu vì sao tốc độ OBD là nguồn thang đo tốt nhất.

### Kiến thức cần đọc

**1. Thang đo (scale) không quan sát được.** Nhân *mọi* kích thước thật lên `k` lần (camera cao `k·h`, xe rộng `k·1,8 m`, khoảng cách `k·z`) thì ảnh **không đổi**. Nên từ ảnh không bao giờ suy ra được `k`. Phải có ít nhất **một kích thước thật từ bên ngoài**. Dự án có ba:

| Nguồn | Độ tin | Ở đâu |
|---|---|---|
| Xe con rộng 1,8 m (giả định) | ±10 % (xe thật 1,6–2,0 m) | `vehicleClassWidthM()`, hiệu chuẩn nguồn B |
| Làn rộng chuẩn 3,5–3,75 m | tốt trên cao tốc | `lane_width_ref_m` (tuỳ chọn) |
| **Tốc độ thật từ OBD** | tốt nhất, vì là đại lượng vật lý đo được | `CalibrationManager` giai đoạn B |

**2. Vì sao phải hiệu chuẩn tự động.** Mỗi lần gắn lại camera là `v_h` đổi; lệch 4 px đã hỏng tầm xa (bảng ngày 5); người dùng không thể tự đo tới 1 px. Nên app phải tự tìm `v_h` và `h` từ chính video.

**3. Nguồn A: điểm tụ của vạch làn.** Trên mask vạch (ngày 8), tìm một đường thẳng cho vạch trái và một cho vạch phải; giao điểm là một mẫu của chân trời. Thu hàng trăm mẫu rồi lấy **trung vị**.
- *Trung vị thay vì trung bình*: trung vị chịu được tới **50 %** mẫu hỏng (khúc cua, chuyển làn cho điểm tụ sai) mà không đổi; trung bình thì chỉ cần một mẫu hỏng cách xa là lệch.
- *Tìm đường thẳng bằng RANSAC* (RANdom SAmple Consensus): lặp N lần: chọn ngẫu nhiên 2 điểm trong mask, vẽ đường thẳng qua chúng, đếm số điểm cách đường ≤ ε (gọi là inlier); giữ đường có nhiều inlier nhất, cuối cùng khớp lại bằng các inlier đó. RANSAC tốt khi phần lớn điểm là rác (bóng, vết nứt) và ta *chưa biết* đường nằm đâu. Số lần lặp cần: `N = log(1−p) / log(1−w²)` với `p` xác suất thành công mong muốn, `w` tỷ lệ inlier; với `w = 0,3`, `p = 0,99` thì N ≈ 49.

**4. Nguồn B: các xe trên đường.** Xe rộng `W` ở cách `z`, hộp rộng `w_px = f·W/z`, đáy chạm đất ở `y_đáy = v_h + f·h/z`. Thế `f/z = w_px/W` vào:
```
y_đáy = v_h + (h / W) · w_px
```
Đây là **đường thẳng** theo `w_px`, và `f` **triệt tiêu**. Vẽ `(w_px, y_đáy)` của nhiều xe lên đồ thị, khớp đường thẳng: hệ số chặn là `v_h`, độ dốc là `h/W`. Biết `W = 1,8` thì ra `h`. Khớp phải *bền* (RANSAC hoặc trọng số Tukey, ngày 10), vì xe tải, xe máy làm lệch. Điểm hay: nguồn B chạy được cả khi **không có vạch** (đường làng, ban đêm).

**5. Giai đoạn B của `CalibrationManager`: dùng OBD để chốt thang đo.** Khi xe chạy ≥ 30 km/h, các vạch sơn trong ảnh BEV (ngày 9) phải trôi về phía xe đúng `tốc_độ × dt` mét mỗi khung. Đo độ trôi thật giữa hai ảnh BEV bằng **phase correlation**: biến đổi Fourier hai ảnh, tích chéo chuẩn hoá cho một đỉnh ở đúng vị trí dịch chuyển (nhanh và bền với nhiễu sáng). Tỷ số `trôi_đo / trôi_thật` chính là sai số của `f·h`, tức sai số của **mọi** khoảng cách. Đây là lời giải đúng về nguyên lý, vì thang đo lấy từ một đại lượng vật lý đo được.

**6. Điều kiện thu mẫu và giám sát.**
- Chỉ thu khi ≥ 30 km/h (chạy chậm thì hay rẽ, trong ngõ), đường thẳng (đường cong làm điểm tụ lệch), không chuyển làn (hai vạch không còn đối xứng). Mỗi điều kiện loại một nguồn thiên lệch. Đánh đổi: mất khoảng 3 phút chạy để có dữ liệu sạch.
- Nếu điểm tụ lệch quá **2,5 % chiều cao ảnh trong 60 s** chạy hợp lệ thì coi là camera bị va chạm hoặc gắn lại, hiệu chuẩn lại.

### Ứng dụng vào dự án
- `APP/auto_calibrator.hpp` (239 dòng): nguồn A và B.
- `APP/calibration_manager.hpp` (806 dòng): máy trạng thái hiệu chuẩn khi chạy, giai đoạn B với OBD, giám sát lệch.
- Dấu hiệu cụ thể của điểm mù thang đo: `test_chuan.mp4.calib.json` cho `camera_height` **0,951 m**, thấp bất thường với dashcam (thường 1,2–1,4 m). Với video không có OBD, `h` chỉ suy ra từ giả định xe rộng 1,8 m, nên mọi khoảng cách có thể lệch đồng loạt 10–30 % mà không gì phát hiện. Mọi video thử hiện chạy ở chế độ `geometry_only`.

### Đọc trong repo
1. `BCKT` mục 1.3 và 1.4.
2. `APP/README_VI.md` mục v3.3 "Tự hiệu chuẩn khi chạy trên 30 km/h".
3. `APP/auto_calibrator.hpp` toàn bộ; `calibration_manager.hpp` chỉ đọc chú thích đầu file và tên hàm.

### Thực hành
```bash
cd ~/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app
ls build-x86/ | grep test_          # xem test_calib có sẵn chưa; nếu chưa, xem README_VI.md mục "Build test C++"
./build-x86/test_calib ~/demo/yocto-adas/test_chuan.mp4 2>&1 | tail -20
cat ~/demo/yocto-adas/test_chuan.mp4.calib.json
```
Ghi lại `horizon_y_ratio` và `camera_height_m` thu được; so với mặc định 0,42 và 1,35.

### Tự kiểm tra
- Chứng minh trong 3 dòng rằng `f` triệt tiêu trong nguồn B.
- Vì sao trung vị tốt hơn trung bình cho điểm tụ? "Chịu được 50 %" nghĩa là gì?
- Nếu không có OBD, mọi khoảng cách trong app có thể sai kiểu gì mà không ai biết?

---

## Ngày 7 — Ôn tuần 1 và đọc trọn `road_geometry.hpp`

### Mục tiêu hôm nay
- Đọc hết `road_geometry.hpp` (186 dòng) và giải thích được từng hàm bằng một câu.
- Làm thí nghiệm đổi chiều cao camera và dự đoán trước kết quả.
- Viết trang A4 thứ nhất.

### Kiến thức cần ôn (tự viết lại, không nhìn)
1. Ba hệ quả của ngân sách tính toán.
2. Chuỗi camera → V4L2 → GStreamer → `cv::Mat`.
3. `f = (W/2)/tan(HFOV/2)`; `z = f·h/Δv`; `x = (u−c_x)·h/Δv`; sai số `|dz| = z²/(f·h)·|dΔv|`.
4. Ba nguồn thang đo; nguồn A, nguồn B, giai đoạn B OBD.

### Thực hành chính: thí nghiệm chiều cao camera
Trước khi chạy, dự đoán: nếu đổi `camera_height_m` từ 1,35 lên 1,6 (tăng 18,5 %), khoảng cách theo điểm chạm đất `z_g = f·h/Δv` sẽ tăng đúng **18,5 %**; khoảng cách theo bề rộng hộp `z_w = W·f/w_px` **không đổi** vì không chứa `h`. Khoảng cách hiển thị là trộn của hai phép đo (ngày 19), nên sẽ tăng *ít hơn* 18,5 %, và ở xa gần như không đổi (vì ở xa chủ yếu tin bề rộng).

```bash
cd ~/demo/yocto-adas
cp test_chuan.mp4.calib.json /home/hoang/claude_scratch/hoc/calib_backup.json
sed -i 's/"camera_height_m": *[0-9.]*/"camera_height_m": 1.6/' test_chuan.mp4.calib.json
./run_laptop.sh          # quan sát khoảng cách xe dẫn đầu ở ~15 m và ~40 m
cp /home/hoang/claude_scratch/hoc/calib_backup.json test_chuan.mp4.calib.json   # trả lại
```
Nếu file dùng `auto_calibrated: 1`, app có thể ghi đè lại khi chạy; khi đó so sánh số in ra lúc mới mở. Ghi kết quả vào trang A4.

### Trang A4 tuần 1
Viết tay hoặc gõ, một trang: "Một camera đo khoảng cách như thế nào, sai ở đâu, và dự án lấy thang đo từ đâu". Phải có một bảng sai số tự tính.

### Tự kiểm tra tổng tuần
- Vì sao một camera phải giả định đường phẳng mới đo được khoảng cách?
- Vì sao LDW chính xác hơn FCW một cách tự nhiên?
- Ba nguồn kích thước thật trong dự án là gì, nguồn nào tốt nhất và vì sao chưa dùng được trên video thử?

---

# TUẦN 2 — Vạch làn bằng thị giác cổ điển, khớp bền vững, Kalman và LDW

---

## Ngày 8 — Mask vạch làn: vì sao "đỉnh sáng tương đối"

### Mục tiêu hôm nay
- Giải thích vì sao dự án bỏ mạng nơ-ron cho vạch làn.
- Viết lại được điều kiện của bộ lọc đỉnh sáng và lý do của từng chi tiết.
- Tự tái tạo mask trên một khung bằng Python.

### Kiến thức cần đọc

**1. Vì sao không dùng mạng nơ-ron cho vạch làn.** Dự án đã thử YOLOPv2 rồi TwinLiteNet và bỏ cả hai (01/11/2026). Ba lý do:
- *Chi phí*: một mạng phân vùng làn chiếm trọn một nhân mà chỉ chạy 6–15 Hz. Mask cổ điển tốn khoảng **0,5 ms/khung** và chạy mọi khung.
- *Cách hỏng*: khi mask của mạng rỗng (sai tên đầu ra, sai ngưỡng), trạng thái kẹt ở NO_LANE mãi; mạng hỏng kiểu "tất cả hoặc không có gì", không có tín hiệu báo trước. Bộ lọc cổ điển hỏng dần và đo được.
- *Bản chất*: vạch sơn là mẫu hình rất đơn giản, một dải sáng hẹp bề rộng biết trước (~15 cm). Mạng mạnh ở mẫu hình *khó mô tả bằng công thức*; ở đây mô tả được nên dùng công thức rẻ và rõ hơn.
Phần cần "hiểu ngữ cảnh" (mất vạch hoàn toàn, đường đất, làn tạm) là giới hạn được chấp nhận: app giữ làn cũ (`held`) hoặc dùng hành lang cố định và **không cảnh báo**.

**2. Các cách tạo mask và chỗ hỏng của chúng.**

| Phương án | Hỏng ở đâu |
|---|---|
| Ngưỡng độ sáng tuyệt đối (`I > 180`) | Vạch trong bóng cây tối hơn mặt đường ngoài nắng → mất |
| Canny / gradient Sobel | Bắt mọi cạnh: bóng, vết nứt, mép xe, mép lan can. Lại cho **2 cạnh** mỗi vạch, phải ghép đôi |
| Màu HSV (vàng/trắng) | Phụ thuộc cân bằng trắng; ban đêm mất màu |
| **Đỉnh sáng tương đối** (dự án dùng) | Chỉ hỏng khi vạch không sáng hơn mặt đường quanh nó (vạch mòn hẳn) |

**3. Bộ lọc đỉnh sáng tương đối (ridge).** Với mỗi điểm `(u, v)` dưới chân trời và trên capô, lấy `d` = nửa bề rộng vạch tính bằng pixel *ở hàng đó*. Điểm thuộc vạch khi:
```
I(u) − max( I(u−d), I(u+d) ) ≥ max(14, 20 % · I(u))      (sáng hơn CẢ HAI bên)
| I(u−d) − I(u+d) | ≤ 35                                   (hai bên cùng một bề mặt)
```
Ba chi tiết làm nó bền:
- **So sánh tương đối với hai bên**, không so với số tuyệt đối. Bóng râm làm tối cả vạch lẫn mặt đường, tỷ lệ giữ nguyên.
- **Hai bên phải giống nhau** (≤ 35). Mép lan can, bó vỉa, thành xe có hai bên khác vật liệu nên bị loại. Đây là cách sửa lỗi thật "chân lan can bị nhận thành vạch" (README mục cùng tên).
- **`d` theo hàng**. Vạch 15 cm rộng 1 px ở xa và ~10 px ở gần. Theo ngày 5, bề rộng pixel của 15 cm ở hàng `v` là `0,15 · Δv / h`. Bộ lọc chỉ khớp dải đúng bề rộng, nên nó vừa dò vừa lọc kích thước: vết sơn to (mũi tên, chữ) không qua.

**4. Khử nhiễu trước khi lọc: trung vị dọc 3 điểm.** Thay `I(u, v)` bằng trung vị của `I(u, v−1), I(u, v), I(u, v+1)`. Vì sao dọc, không phải ô 3×3? Vạch gần như **dọc** trong ảnh; trung vị dọc giữ nguyên vạch kể cả vạch rộng 1 px ở xa, còn trung vị 3×3 sẽ xoá nó. Hạt nhiễu và ánh lấp lánh nhỏ theo cả hai chiều nên trung vị dọc vẫn xoá được.

**5. Kết quả đo khi nâng từ v3 lên v4** (trên video nhiễu tổng hợp, `README_VI.md` mục v4): RMSE độ lệch làn 0,37 → **0,08 m**; số khung cảnh báo LDW sai 222 → **0**.

### Ứng dụng vào dự án
- `APP/lane_detector.hpp` v4: hàm tạo mask ở phần đầu file. Vùng quan tâm (ROI) là từ `v_h` tới hàng capô.
- Mask này cũng nuôi nguồn A của hiệu chuẩn (ngày 6).

### Đọc trong repo
1. `BCKT` mục 2.1 và 2.2.
2. `APP/README_VI.md` mục v4 và "Sửa lỗi: nhận nhầm chân lan can thành vạch làn".
3. `APP/lane_detector.hpp`: tìm hàm tạo mask (tìm chữ `ridge` hoặc `mask`), đọc 60–80 dòng đó.

### Thực hành
`ngay08.py`: với ảnh xám 640 px của một khung `test_chuan.mp4`, cài bộ lọc mục 3 bằng numpy (lặp theo hàng, `d` tính theo `Δv`), lưu mask ra PNG. Sau đó thử bỏ điều kiện "hai bên giống nhau" và xem mép lan can/bó vỉa có lọt vào không.

### Tự kiểm tra
- Ba lý do không dùng mạng nơ-ron cho vạch? Lý do nào là về *cách hỏng*?
- Vì sao điều kiện "hai bên ≤ 35" loại được lan can nhưng không loại vạch?
- Vì sao trung vị dọc, không phải 3×3?

---

## Ngày 9 — Homography và ảnh nhìn từ trên xuống (BEV)

### Mục tiêu hôm nay
- Hiểu homography là gì và tại sao mặt đường ↔ ảnh là một homography.
- Giải thích vì sao tìm vạch trong BEV dễ hơn trong ảnh, và BEV hỏng ở đâu.

### Kiến thức cần đọc

**1. Homography.** Là ma trận 3×3 `H` ánh xạ điểm trên một mặt phẳng sang điểm trên mặt phẳng khác theo toạ độ thuần nhất:
```
[u', v', w']ᵀ = H · [u, v, 1]ᵀ,   rồi chia:  u'' = u'/w',  v'' = v'/w'
```
Nó có 8 bậc tự do (9 số trừ một hệ số tỷ lệ), nên **4 cặp điểm** xác định được nó (`cv::getPerspectiveTransform`). Phép chiếu từ mặt đường phẳng (toạ độ `x, z` mét) sang ảnh (`u, v`) đúng là một homography, vì ta chiếu một mặt phẳng lên một mặt phẳng. Ngược lại từ ảnh về mặt đường cũng là homography (ma trận nghịch đảo). Dùng công thức ngày 5 có thể tính 4 điểm: chọn 4 điểm `(x, z)` trên đường, chiếu ra `(u, v)`, lấy làm cặp.

**2. BEV (Bird's-Eye View) hay IPM (Inverse Perspective Mapping).** Dự án nắn vùng đường về lưới: `x` từ −6 đến +6 m, `z` từ 0 đến 40 m, mỗi ô **5 cm ngang × 10 cm dọc** → ảnh BEV 240 × 400 điểm. `cv::warpPerspective(mask, bev, H_inv, size)` làm việc này: với mỗi ô BEV, nó tìm pixel ảnh tương ứng và nội suy.

**3. Vì sao tìm vạch trong BEV thay vì trong ảnh.**
- *Cửa sổ trượt kích thước cố định theo mét.* Trong ảnh, cửa sổ phải co giãn theo hàng.
- *Kiểm tra hình dạng có nghĩa vật lý.* Chỉ trên mặt đất mới phát biểu được "vệt dài ≥ 0,8 m, dài gấp ≥ 2,5 lần bề ngang, rộng ≤ 0,45 m". Vết nứt ngang, vạch đi bộ, mũi tên đều bị loại bằng hình dạng này (dùng `connectedComponentsWithStats`, chỉ giữ thành phần dài, mảnh, dọc).
- *Mô hình vạch đơn giản.* Trên mặt đất, vạch là `x(z) = c0 + c1·z + c2·z²`: vị trí, hướng, độ cong. Đây là xấp xỉ bậc hai của đường **clothoid** mà kỹ sư thiết kế đường dùng. Trong ảnh, cùng vạch đó là đường cong phối cảnh khó mô tả.

**4. Cửa sổ trượt (sliding window).** Bắt đầu từ đáy BEV (gần xe), tìm cột có nhiều điểm sáng nhất ở hai bên tâm; mỗi bước lên 10 cm, dịch cửa sổ theo tâm các điểm vừa tìm; gom điểm trong cửa sổ cho bước khớp. Cách này đi theo vạch cong mà không cần biết trước độ cong.

**5. Hai điểm BEV hỏng và cách code chặn.**
- *Đường không phẳng* (dốc, đỉnh dốc): hai vạch trong BEV loe ra hoặc chụm lại. Code kiểm tra "bề rộng làn ở xa và ở gần chênh ≤ 0,9 m"; vượt quá thì coi là đo hỏng, không phải làn đổi bề rộng.
- *Nội suy ở xa*: hàng BEV ở 35–40 m ứng với chỉ 1–2 hàng pixel ảnh, nên nhiều hàng BEV liền nhau lấy từ **cùng vài pixel**. Chúng *không độc lập* về thống kê. Chi tiết này giải thích hệ số thổi phồng 16 ở ngày 12.

### Ứng dụng vào dự án
- `APP/bev_transformer.hpp` (110 dòng): dựng `H` từ `CameraCalibration`, kích thước lưới, hàm warp.
- `APP/lane_detector.hpp`: sliding window, lọc connected components, kiểm tra chênh bề rộng.
- Trong BEV, mọi ngưỡng là mét, nên không phải chỉnh theo camera.

### Đọc trong repo
1. `BCKT` mục 2.3.
2. `APP/bev_transformer.hpp` toàn bộ.
3. `APP/lane_detector.hpp`: phần sliding window và lọc hình dạng (2–3 hàm).

### Thực hành
`ngay09.py`: dùng `f, h, v_h` của `test_chuan.mp4.calib.json`, tính pixel của 4 điểm đất `(−3, 5), (3, 5), (−3, 30), (3, 30)` theo công thức ngày 5, `getPerspectiveTransform` sang lưới 240×400 (5×10 cm/ô), `warpPerspective` khung xám, lưu PNG. Hai vạch làn trong BEV phải gần song song và thẳng đứng. Nếu loe ra thì `v_h` sai: chỉnh thử ±5 px và xem.

### Tự kiểm tra
- Vì sao chỉ cần 4 cặp điểm để xác định homography?
- Ba lý do tìm vạch trong BEV dễ hơn trong ảnh?
- BEV hỏng khi nào, và code nhận ra bằng điều kiện gì?

---

## Ngày 10 — Khớp đường cong bền vững: Tukey IRLS, chọn mô hình, khớp chung song song

### Mục tiêu hôm nay
- Hiểu bình phương tối thiểu và vì sao nó nhạy với điểm sai.
- Cài IRLS với hàm Tukey bằng numpy trên dữ liệu có outlier.
- Giải thích điều kiện "độ cong có ý nghĩa" và lợi ích của khớp chung hai vạch.

### Kiến thức cần đọc

**1. Bình phương tối thiểu (least squares).** Mô hình `x = c0 + c1·z + c2·z²`. Với n điểm `(z_i, x_i)`, xếp ma trận thiết kế `A` có hàng `[1, z_i, z_i²]`, vector `b = [x_i]`. Tìm `c` cực tiểu `Σ r_i²` với `r_i = x_i − (A c)_i`. Lời giải: `c = (AᵀA)⁻¹ Aᵀ b` (phương trình chuẩn). Ưu điểm: một công thức đóng, nhanh, xác định.

**2. Vì sao nó nhạy với điểm sai.** Hàm mất mát `r²` cho điểm lệch 1 m ảnh hưởng gấp **100 lần** điểm lệch 0,1 m. Một vệt bóng cách vạch 1 m kéo đường khớp lệch nhiều hơn mười điểm đúng.

**3. M-estimator và hai hàm trọng số.** Thay `r²` bằng hàm `ρ(r)` tăng chậm hơn khi `r` lớn. Thực thi bằng **IRLS** (Iteratively Reweighted Least Squares): mỗi vòng, tính trọng số `w_i` từ phần dư vòng trước rồi giải bình phương tối thiểu có trọng số `c = (AᵀWA)⁻¹ AᵀW b`.
- *Huber*: `w = 1` nếu `|r| ≤ c`, ngược lại `w = c/|r|`. Điểm xa vẫn có ảnh hưởng (tuyến tính).
- *Tukey biweight*: `w = (1 − (r/c)²)²` nếu `|r| < c`, **0** nếu `|r| ≥ c`. Điểm quá xa bị **bỏ hẳn**. Dự án dùng Tukey vì bóng, vết nứt là sai hoàn toàn chứ không phải "hơi nhiễu".
- Ngưỡng `c` chọn theo độ phân tán của phần dư, thường `c = 4,685 · σ` với `σ = 1,4826 · MAD` (median absolute deviation), để không bị chính outlier làm phồng.
- Lặp 3–5 vòng là hội tụ.

**4. Vì sao không dùng RANSAC ở bước này.** RANSAC tốt khi phải tìm mô hình giữa đa số điểm sai và chưa biết nó nằm đâu (ngày 6). Khi cửa sổ trượt đã khoanh vùng, phần lớn điểm đúng. IRLS cho kết quả **mượt và xác định**: RANSAC ngẫu nhiên, hai lần chạy cho hai kết quả hơi khác, gây rung vạch.

**5. Mỗi hàng BEV một phiếu.** Ở gần vạch dày nhiều pixel, ở xa 1 pixel. Nếu mỗi pixel là một phiếu, đoạn gần quyết định mọi thứ và độ cong ở xa bị bỏ qua. Gán trọng số đều theo hàng (mỗi đoạn 10 cm đóng góp như nhau) đúng với vật lý.

**6. Chọn mô hình: khi nào thêm `c2`.** Thêm tham số luôn làm phần dư giảm, kể cả khi đường thẳng, vì `c2` khớp vào nhiễu. Đây là đánh đổi thiên lệch – phương sai. Dự án chỉ giữ `c2` khi **độ uốn trên đoạn khớp lớn hơn 3 lần phần dư**: `|c2| · L² > 3 · σ_r` với `L` chiều dài đoạn. Đây là kiểm định ý nghĩa đơn giản. Số 3 không ngẫu nhiên: với 1,5, một vệt phản chiếu kính chắn gió đã bẻ cong đường thẳng (chú thích `curv_sig` trong code).

**7. Khớp chung hai vạch song song.** Hai vạch của một làn *thật sự* song song, nên trái và phải dùng **chung** `c1, c2`, chỉ khác `c0`:
```
x_L(z) = c0_L + c1·z + c2·z²
x_R(z) = c0_R + c1·z + c2·z²
```
Ma trận thiết kế gộp: hàng của điểm trái `[1, 0, z, z²]`, điểm phải `[0, 1, z, z²]`, 4 tham số thay vì 6, dữ liệu hai bên cùng nuôi `c1, c2`. Hệ quả: vạch đứt (3 m sơn, 9 m trống) hay vạch mòn, không đủ điểm để tự xác định độ cong, **mượn** độ cong của vạch liền bên kia.

### Ứng dụng vào dự án
- `APP/lane_detector.hpp`: hàm khớp Tukey IRLS, kiểm định `curv_sig`, khớp chung. Tìm chữ `tukey`, `irls`, `curv`.
- Hiệp phương sai của phép khớp `Cov(c) = σ² (AᵀWA)⁻¹` được dùng làm nhiễu đo cho Kalman (ngày 12).

### Đọc trong repo
1. `BCKT` mục 2.4 và 2.5.
2. `APP/lane_detector.hpp`: 2–3 hàm khớp.

### Thực hành
`ngay10.py`: tạo 60 điểm `x = 1,7 + 0,02·z + 0,001·z² + nhiễu(σ=0,03)` với `z` từ 2 đến 40, thêm 8 outlier lệch 0,8–1,5 m. Khớp bằng (a) bình phương tối thiểu thường `np.linalg.lstsq`, (b) Tukey IRLS 5 vòng. In `c` và sai số so với giá trị thật. Rồi bỏ outlier đi, so sánh: khi dữ liệu sạch, hai cách phải cho kết quả gần nhau.

### Tự kiểm tra
- Vì sao `r²` làm một điểm sai "nặng" hơn mười điểm đúng?
- Tukey khác Huber ở chỗ nào, và vì sao dự án cần Tukey?
- Nếu bỏ ràng buộc song song, vạch đứt sẽ gặp vấn đề gì?

---

## Ngày 11 — Bộ lọc Kalman từ đầu

### Mục tiêu hôm nay
- Hiểu Kalman là "trung bình có trọng số theo độ tin" lặp theo thời gian.
- Viết Kalman 1D (vị trí + vận tốc) bằng Python và thấy nó hoạt động.
- Biết dự án có **ba** Kalman và chúng khác nhau ở trạng thái gì.

### Kiến thức cần đọc

**1. Bài toán.** Có một đại lượng thay đổi theo thời gian (vị trí vạch, khoảng cách xe) mà ta chỉ đo được *có nhiễu*, mỗi khung một lần. Muốn ước lượng tốt hơn từng phép đo riêng lẻ, và muốn *dự đoán* khi tạm không có phép đo.

**2. Ý tưởng cốt lõi: trộn theo nghịch đảo phương sai.** Có hai ước lượng độc lập `x1` (phương sai `σ1²`) và `x2` (`σ2²`) của cùng một đại lượng. Tổ hợp có phương sai nhỏ nhất là:
```
x = (x1/σ1² + x2/σ2²) / (1/σ1² + 1/σ2²),     1/σ² = 1/σ1² + 1/σ2²
```
Cái nào đáng tin hơn (phương sai nhỏ) được tin nhiều hơn. Kalman chính là công thức này áp dụng lặp: `x1` là *dự đoán* từ quá khứ, `x2` là *phép đo* mới. Công thức này còn xuất hiện nguyên vẹn ở ngày 19 (trộn hai phép đo khoảng cách).

**3. Mô hình.** Trạng thái `x` (vector), hiệp phương sai `P` (độ không chắc). Hai phương trình:
- Chuyển trạng thái: `x_k = F x_{k−1} + nhiễu quá trình (hiệp phương sai Q)`. `Q` nói "thế giới thay đổi bất ngờ bao nhiêu".
- Đo: `z_k = H x_k + nhiễu đo (hiệp phương sai R)`. `R` nói "cảm biến sai bao nhiêu".

**4. Hai bước mỗi khung.**
```
Dự đoán:   x⁻ = F x            P⁻ = F P Fᵀ + Q
Cập nhật:  K  = P⁻ Hᵀ (H P⁻ Hᵀ + R)⁻¹        (độ lợi Kalman)
           x  = x⁻ + K (z − H x⁻)            (sửa theo sai lệch đo − dự đoán)
           P  = (I − K H) P⁻
```
`K` gần 1 khi `R` nhỏ (tin đo), gần 0 khi `R` lớn (tin dự đoán). Không có phép đo thì chỉ chạy bước dự đoán và `P` lớn dần.

**5. Mô hình vận tốc hằng.** Trạng thái `[p, v]`, trong `dt` giây: `p' = p + v·dt`, `v' = v`. Nên
```
F = [[1, dt],
     [0,  1]]
```
Dùng **`dt` thật** (đo bằng đồng hồ) thay vì "1 khung", vì nhịp detector không đều (ngày 18).

**6. Ba Kalman trong dự án.**

| Ở đâu | Trạng thái | Đo | Ghi chú |
|---|---|---|---|
| Vạch làn (mỗi bên) | `[c0, tốc_độ_ngang, c1, c2]` | hệ số khớp | `R` lấy từ hiệp phương sai của khớp (ngày 12) |
| Xe (tracker SORT) | `[cx, cy, w, h, vx, vy, vw, vh]` | hộp detector | dt thật; dự đoán cả phình to (ngày 18) |
| Khoảng cách mỗi xe | `[z, ż]` | khoảng cách trộn | `σ_đo = 0,5 + 0,08·z` (ngày 19) |

### Ứng dụng vào dự án
Mục đích chung: lấp khoảng trống giữa các lần đo (detector chỉ 5 Hz nhưng HUD 30 Hz), làm mượt, và cho ra *đạo hàm* (tốc độ ngang, tốc độ tiến gần) mà phép đo trực tiếp không có.

### Đọc trong repo
1. `kien_thuc/02_THI_GIAC_MAY_TINH.md` phần Kalman.
2. Nguồn ngoài (30 phút): "Kalman and Bayesian Filters in Python" (rlabbe), chương 4 "One Dimensional Kalman Filters" và đầu chương 6. Chỉ cần tới công thức, không cần chứng minh.

### Thực hành
`ngay11.py`: mô phỏng xe tiến gần với `z` thật từ 40 m giảm 8 m/s, đo mỗi 0,2 s với nhiễu `σ = 0,08·z`. Cài Kalman `[z, ż]`, `F = [[1,dt],[0,1]]`, `H = [1, 0]`, `Q` nhỏ, `R = σ²`. Vẽ hoặc in: đo thô, ước lượng, `ż` ước lượng (phải tiến về −8). Thử `Q` lớn gấp 100 và quan sát ước lượng bám đo hơn nhưng rung hơn.

### Tự kiểm tra
- Viết lại 5 công thức dự đoán/cập nhật không nhìn.
- `Q` lớn và `R` lớn, mỗi cái làm bộ lọc hành xử thế nào?
- Vì sao Kalman cho được tốc độ dù ta chỉ đo vị trí?

---

## Ngày 12 — Kalman cho vạch làn, và vì sao có hai bộ làn

### Mục tiêu hôm nay
- Giải thích từng thành phần của trạng thái `[c0, rate, c1, c2]` và các hằng số `kf_rate_tau`, `kf_r_infl`.
- Hiểu vì sao nhiễu đo lấy từ hiệp phương sai của phép khớp.
- Giải thích tách "làn hiển thị" và "làn tính".

### Kiến thức cần đọc

**1. Trạng thái `[c0, rate, c1, c2]`.**
- `c0`: vị trí ngang của vạch ở `z = 0` (sát xe). `rate`: tốc độ thay đổi của `c0`, tức **tốc độ dạt ngang** của xe so với vạch, dùng ngay cho LDW. Mô hình vận tốc hằng cho `c0`.
- `c1, c2`: hướng và độ cong, mô hình hằng (không có đạo hàm) với **nhiễu quá trình nhỏ**, vì hướng và độ cong của đường đổi chậm. Nếu để `c2` biến thiên nhanh, mỗi khung nhiễu sẽ uốn cong vạch. Ngược lại, bản v2 từng để nhiễu `c2` *quá* nhỏ cộng khởi tạo đường thẳng, kết quả "làn lúc nào cũng thẳng". Hằng số này phải cân.

**2. `rate` tự tắt dần (`kf_rate_tau = 1,5 s`).** Khi mất phép đo, bước dự đoán nhân `rate` với `exp(−dt/τ)`. Nếu không, mất vạch vài giây là `c0` trôi vô hạn theo vận tốc cuối.

**3. Nhiễu đo `R` = hiệp phương sai đầy đủ của phép khớp.** Từ ngày 10, `Cov(c) = σ² (AᵀWA)⁻¹` với `σ² = Σ w r² / (n − p)`. Dùng ma trận này làm `R`:
- Khớp nhiều điểm, phần dư nhỏ → `R` nhỏ → Kalman tin đo, vạch khoá ngay.
- Khớp ít điểm, phần dư lớn → `R` lớn → vạch gần như không nhúc nhích.
- Bộ lọc **tự điều chỉnh mức tin theo chất lượng từng khung**, không cần ngưỡng "nhận/bỏ" cứng. Đây là điểm tinh tế nhất của bộ dò làn.
- Dùng *ma trận đầy đủ* (không chỉ đường chéo) giữ được tương quan giữa `c0` và `c1`: khi điểm chỉ phủ đoạn gần, nhiều cặp `(c0, c1)` giải thích dữ liệu như nhau; ma trận đầy đủ nói cho Kalman biết điều đó.

**4. Hệ số thổi phồng 16 (`kf_r_infl`).** Công thức hiệp phương sai bình phương tối thiểu giả định các điểm **độc lập**. Nhưng các hàng BEV liền nhau đến từ cùng vài pixel ảnh (ngày 9, mục 5). Số điểm "thật sự độc lập" ít hơn `n` nhiều, nên `Cov` tính ra quá nhỏ. Không thổi phồng thì bộ lọc tin đo quá mức và vạch rung. Số 16 (tức σ nhân 4) là đo thử.

**5. Hai bộ làn trong `LaneOutput`.**
- `left / right`: làm mượt thêm với hằng số thời gian 0,12–0,5 s, dùng để **vẽ** và cho **LDW**.
- `left_trk / right_trk`: phép đo mới nhất được chấp nhận, **không trễ**, dùng để xét "xe kia có trong làn mình không".
Lý do là đánh đổi cơ bản của mọi bộ lọc: **mượt thì trễ, nhanh thì rung.** Mắt người cần mượt. Phép xét xe trong làn cần đúng vị trí *lúc này*: trễ 0,3 s khi chuyển làn có thể gán nhầm xe dẫn đầu. Dùng một tín hiệu cho cả hai thì phải hy sinh một bên.

**6. Khi mất vạch.** Trạng thái `held`: giữ vạch cũ một thời gian ngắn, `rate` tắt dần, LDW không báo. Mất lâu hơn thì chuyển sang hành lang cố định (3,5 m quanh xe) chỉ để chọn lead, không để LDW.

### Ứng dụng vào dự án
- `APP/lane_detector.hpp`: struct trạng thái Kalman, hàm dự đoán/cập nhật, các hằng `kf_rate_tau`, `kf_r_infl`, struct `LaneOutput`.
- `APP/vehicle_tracker.hpp` dùng `left_trk / right_trk` để tính "trong làn".

### Đọc trong repo
1. `BCKT` mục 2.6 và 2.7.
2. `APP/lane_detector.hpp`: phần Kalman và `LaneOutput` (tìm `kf_`, `LaneOutput`, `_trk`).

### Thực hành
Trong code, tìm chỗ `R` được tạo từ hiệp phương sai khớp và chỗ nhân `kf_r_infl`. Viết ra bằng lời chuỗi: điểm mask → khớp → `Cov(c)` → `R` → `K` → vạch. Nếu còn thời gian: trong `ngay11.py`, thay `R` hằng bằng `R` thay đổi theo khung (lúc lớn lúc nhỏ) và quan sát bộ lọc "nhanh khi đo tốt, chậm khi đo xấu".

### Tự kiểm tra
- `rate` là gì về vật lý, dùng cho chức năng nào?
- Vì sao `R` lấy từ hiệp phương sai khớp thì hay hơn `R` hằng?
- Hệ số 16 bù cho giả định sai nào?
- Nếu chỉ có một bộ làn, chọn mượt hay nhanh, và mất gì?

---

## Ngày 13 — Cảnh báo lệch làn (LDW): từng luật và kiểu báo sai nó chặn

### Mục tiêu hôm nay
- Giải thích vì sao đo "khoảng hở bánh xe – vạch" chứ không phải "lệch tâm làn".
- Vẽ máy trạng thái cảnh báo và kể kiểu báo sai mà mỗi luật chặn.
- Giải thích vì sao TLC bị tắt.

### Kiến thức cần đọc

**1. Đại lượng cảnh báo.** `margin = khoảng cách từ tâm xe đến vạch − nửa bề rộng xe (0,92 m)`. Khi `margin ≤ 0`, bánh xe đã chạm vạch. Đây đúng định nghĩa của chuẩn **ISO 17361** (LDW): cảnh báo khi bánh xe chạm hoặc vượt vạch một khoảng (0,30 m). Vì sao không dùng "lệch tâm làn"? Lệch 0,5 m trên làn 3,75 m vẫn an toàn, trên làn 2,8 m đã chạm vạch. Làn mặc định 3,5 m, chấp nhận 2,8–4,3 m.

**2. Vấn đề mỏi cảnh báo (alarm fatigue).** Đo trên dữ liệu thật: tài xế chạy đè vạch đứt hàng phút. Nếu báo khi `margin ≤ 0`, app kêu **50–75 % thời gian** và tài xế sẽ tắt nó. Một hệ cảnh báo sai nhiều **tệ hơn không có**, vì nó dạy người dùng phớt lờ cả cảnh báo đúng. Vì vậy cảnh báo **theo sự kiện**, không theo trạng thái.

**3. Máy trạng thái có chốt.**
```
SẴN SÀNG ──(margin ≤ 0 đủ 0,25 s, xe đang trôi ra)──► BÁO (giữ 2,5 s) ──► CHỜ LÊN CÒ
CHỜ LÊN CÒ ──(bánh quay vào trong ≥ 0,30 m)──► SẴN SÀNG
CHỜ LÊN CÒ ──(ra xa thêm ≥ 0,40 m)──► BÁO lại
```
Báo một lần, rồi im cho tới khi tài xế hoặc quay về hoặc tiếp tục lệch ra rõ rệt.

**4. Các luật phụ, mỗi luật chặn một kiểu báo sai cụ thể.**

| Luật | Kiểu báo sai nó chặn |
|---|---|
| Đúng điều kiện **0,25 s** mới bật, hết điều kiện **0,40 s** mới tắt (debounce) | Nhiễu đo một hai khung |
| Vị trí nhảy ≥ 1,2 m thì im 2 s | Vừa chuyển làn: vạch "trái" mới chính là vạch "phải" cũ, `margin` nhảy đột ngột |
| Vừa báo trái thì không báo phải trong 5 s | Tài xế giật lái ngược lại sau cảnh báo |
| Bên vạch *tổng hợp* (không thấy thật, suy từ bên kia + bề rộng làn) không bao giờ báo | Không cảnh báo dựa trên điều mình chỉ đoán |
| Vạch ở trạng thái `held` không báo | Mất vạch thì im, không đoán |

**5. Vì sao tắt TLC.** TLC (Time to Line Crossing) `= margin / tốc_độ_ngang`, nghe hợp lý: báo sớm 1 s trước khi chạm. Nhưng tốc độ ngang là **đạo hàm** của vị trí, và đạo hàm khuếch đại nhiễu: nhiễu vị trí 4 mm/khung ở 30 Hz thành ±0,12 m/s. Xe lắc nhẹ trong làn (bình thường) cho TLC < 1 s rất thường xuyên. TLC chỉ hữu ích khi có tín hiệu lái (góc vô-lăng, xi-nhan) để phân biệt cố ý/vô ý; OBD của dự án chỉ đọc tốc độ. Nên code vẫn tính TLC nhưng `tlc_warn_s = 0,0` nghĩa là tắt.

### Ứng dụng vào dự án
- `APP/lane_detector.hpp`: phần LDW (tìm `depart_margin_m`, `tlc_warn_s`, debounce 0,25/0,40).
- Ngưỡng tất cả theo mét nhờ làm việc trên mặt đất (ngày 5).

### Đọc trong repo
1. `BCKT` mục 3 (3.1 → 3.3).
2. `kien_thuc/03_THUAT_TOAN_ADAS.md` phần LDW.
3. `APP/lane_detector.hpp` phần LDW.

### Thực hành
Chạy `./run_laptop.sh` với một video trong `videos_bien/` có đoạn xe đè vạch. Quan sát: cảnh báo bật sau bao lâu, giữ bao lâu, khi nào im dù vẫn đè vạch. Đối chiếu với máy trạng thái mục 3. Ghi 3 quan sát.

### Tự kiểm tra
- Vì sao "theo sự kiện" tốt hơn "theo trạng thái" cho cảnh báo?
- Kể 3 luật và kiểu báo sai mỗi luật chặn.
- Vì sao đạo hàm khuếch đại nhiễu? Con số 0,12 m/s tính ra sao?

---

## Ngày 14 — Ôn tuần 2: chạy `test_lane`, đổi một ngưỡng, viết trang A4

### Mục tiêu hôm nay
- Chạy công cụ test làn trên vài video, thấy BEV và vạch tìm được.
- Thay một ngưỡng và đo tác động.
- Viết trang A4 thứ hai.

### Kiến thức cần ôn
1. Bộ lọc đỉnh sáng: hai điều kiện, `d` theo hàng, trung vị dọc.
2. BEV: lưới 5×10 cm, lọc hình dạng, chênh bề rộng ≤ 0,9 m.
3. Tukey IRLS, `curv_sig = 3`, khớp chung song song.
4. Kalman `[c0, rate, c1, c2]`, `R` từ `Cov(c)` × 16, hai bộ làn.
5. Máy trạng thái LDW, TLC tắt.

### Thực hành
```bash
cd ~/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app
ls build-x86/test_lane || grep -n test_lane CMakeLists.txt     # xem target
./build-x86/test_lane ~/demo/yocto-adas/videos_bien/<một video>.mp4
```
(Nếu `test_lane` nhận tham số khác, xem đầu `tools/cpp_test/test_lane.cpp`.)
1. Ghi số khung có vạch / mất vạch.
2. Tìm ngưỡng tương phản 20 % trong `lane_detector.hpp`, đổi thành 10 %, build lại `test_lane`, chạy lại. Ghi lại: nhiều điểm mask hơn nhưng có thêm rác không, vạch có rung hơn không. Trả về 20 %.
3. So sánh `tools/cpp_test/lane_detector_v3.hpp` (bản cũ) với bản v4: liệt kê 3 thứ bản mới thêm.

### Trang A4 tuần 2
"Từ ảnh xám đến cảnh báo lệch làn: 6 bước, mỗi bước giải quyết nhiễu nào." Phải có sơ đồ máy trạng thái LDW tự vẽ.

### Tự kiểm tra tổng tuần
- Vì sao làm việc trên mặt đất (mét) thay vì ảnh (pixel)?
- Trạng thái Kalman của vạch gồm gì, vì sao `R` lấy từ hiệp phương sai khớp?
- Vì sao cảnh báo theo sự kiện, vì sao TLC tắt, vì sao có hai bộ làn?

---

# TUẦN 3 — Mạng nơ-ron trên Pi, theo vết, khoảng cách, FCW và biển báo

---

## Ngày 15 — Mạng tích chập và bài toán phát hiện vật thể

### Mục tiêu hôm nay
- Giải thích convolution, stride, feature map, backbone/neck/head bằng lời của mình.
- Tính IoU bằng tay, chạy NMS bằng tay trên 4 hộp.
- Hiểu vì sao thời gian chạy tỷ lệ với số pixel và FLOPs.

### Kiến thức cần đọc

**1. Mạng nơ-ron là gì (mức đủ dùng).** Một hàm rất lớn `y = F(x; θ)` với hàng trăm nghìn tới hàng triệu tham số `θ` (trọng số). **Huấn luyện** (training) là tìm `θ` sao cho trên tập dữ liệu có đáp án, đầu ra gần đáp án nhất, bằng lặp gradient descent trên GPU. **Suy luận** (inference) là chạy `F` với `θ` đã cố định. Trên Pi chỉ làm suy luận.

**2. Tích chập (convolution).** Một **kernel** 3×3 (9 trọng số) trượt khắp ảnh; tại mỗi vị trí, nhân từng phần tử với vùng 3×3 bên dưới rồi cộng lại, cho một số. Kết quả là một ảnh mới gọi là **feature map**. Một lớp conv có nhiều kernel → nhiều feature map (kênh). Vì sao hợp với ảnh: (a) *chia sẻ trọng số*, cùng 9 số dùng cho mọi vị trí, nên ít tham số; (b) *bất biến dịch*, xe ở góc trái hay phải đều kích hoạt cùng kernel.

**3. Stride và thang.** Conv với **stride 2** chỉ tính ở mỗi 2 pixel, feature map nhỏ còn một nửa. Sau vài lớp stride 2, ta có feature map ở độ phân giải 1/8, 1/16, 1/32 ảnh gốc, gọi là **stride 8, 16, 32**. Mỗi ô ở stride 32 "nhìn" một vùng lớn của ảnh (receptive field rộng) nên tốt cho vật to; stride 8 tốt cho vật nhỏ. Ảnh 320×320 cho lưới 40×40, 20×20, 10×10 (và 5×5 ở stride 64).

**4. Ba phần của detector.**
- **Backbone**: chuỗi conv trích đặc trưng (ShuffleNetV2 trong NanoDet, CSP trong YOLO).
- **Neck**: trộn đặc trưng giữa các thang (FPN/PAN) để ô ở stride 8 cũng biết ngữ cảnh rộng.
- **Head**: ở mỗi ô lưới của mỗi thang, dự đoán (a) điểm số từng lớp, (b) hộp bao.

**5. Hộp bao, điểm số, lớp.** Mỗi dự đoán là `(x1, y1, x2, y2, score, class)`. **Anchor-based** (YOLOv5 trở về trước): mỗi ô có vài hộp mẫu cố định và dự đoán độ lệch so với chúng. **Anchor-free** (NanoDet, YOLO11): mỗi ô dự đoán thẳng 4 khoảng cách từ tâm ô tới 4 cạnh. Đơn giản hơn và ít siêu tham số.

**6. IoU (Intersection over Union).** `IoU = diện_tích_giao / diện_tích_hợp`. Bằng 1 khi trùng khít, 0 khi rời nhau. Dùng để (a) đánh giá, (b) lọc trùng (NMS), (c) ghép hộp với track (ngày 18).

**7. NMS (Non-Maximum Suppression).** Mạng cho hàng nghìn hộp, nhiều hộp chỉ cùng một xe. Thuật toán: sắp theo score giảm dần; lấy hộp đầu, xoá mọi hộp còn lại có IoU với nó > ngưỡng (thường 0,5–0,6); lặp với hộp kế tiếp. NMS *theo lớp* chỉ so hộp cùng lớp; NMS *không phân lớp* so mọi hộp, dùng khi một vật chỉ được có một nhãn (biển báo, ngày 21).

**8. Đo chất lượng.** **AP50**: diện tích dưới đường precision–recall khi coi hộp đúng là IoU ≥ 0,5. **mAP50** là trung bình AP50 trên các lớp. NanoDet-Plus-m 320 trên tập đo nội bộ: AP50 **0,466**; tsr17 trên video giữ lại: mAP50 **0,63**, riêng biển tốc độ 0,90.

**9. FLOPs và pixel.** Chi phí một lớp conv ≈ `H·W·C_in·C_out·k²`. Vì `H·W` là số pixel của feature map, **gấp đôi độ phân giải cạnh thì gấp bốn chi phí**. NanoDet-Plus-m 320: ≈ 0,9 GFLOPs. YOLOv8n 640: ≈ 8,7 GFLOPs; ở 320: ≈ 2,2 GFLOPs nhưng giảm mạnh độ chính xác với vật nhỏ. Đo thật trên Pi với tsr (FP32, 4 luồng): 640×640 mất 1170 ms, 640×224 mất 424 ms, 320×320 mất 306 ms.

**10. Dữ liệu huấn luyện.** Nhãn dạng YOLO: mỗi ảnh một file txt, mỗi dòng `class cx cy w h` (tỷ lệ 0–1). **Tăng cường dữ liệu** (augmentation): xoay, đổi sáng, cắt, mosaic. **Dữ liệu tổng hợp** (synthetic): vẽ bằng máy rồi làm xấu, dùng khi dữ liệu thật hiếm (tsr21 có 3200 ảnh tổng hợp; bộ đọc số biển tốc độ học hoàn toàn bằng dữ liệu tổng hợp).

### Ứng dụng vào dự án
| Model | File | Kích thước | Nhiệm vụ |
|---|---|---|---|
| NanoDet-Plus-m 320 | `models/nanodet-plus-m_320_int8.onnx` (FP32 4,8 MB → INT8 1,7 MB) | 320×320 | xe, COCO 80 lớp → map về ô tô / xe máy / xe đạp / bus-tải |
| tsr17 (YOLO11n) | `models/tsr_640x224_int8.onnx` (10,6 → 3,2 MB) | 640×224 | 17 lớp biển báo Việt Nam |
| speed_value | `models/speed_value.onnx` (0,8 MB) | 32×32 xám | CNN 206 k tham số, 25 lớp, đọc số trên biển tốc độ |

### Đọc trong repo
1. `kien_thuc/01_AI_DEEP_LEARNING.md`.
2. `KT` mục 1.1, 1.2, 1.4.
3. Nguồn ngoài (45 phút): CS231n lecture về CNN (phần conv/stride/pooling) hoặc bài "A Comprehensive Guide to Convolutional Neural Networks" trên Medium; tài liệu Ultralytics mục "Datasets > Detection format".

### Thực hành
Trên giấy: hộp A (10,10,50,50), B (30,30,70,70), C (12,12,48,52), D (100,100,120,120) với score 0,9/0,8/0,85/0,7. Tính IoU(A,C), IoU(A,B). Chạy NMS ngưỡng 0,5: hộp nào còn? Kiểm lại bằng Python 10 dòng.

### Tự kiểm tra
- Vì sao conv hợp với ảnh hơn lớp kết nối đầy đủ?
- Stride 8 và stride 32, cái nào thấy vật nhỏ, cái nào thấy vật to?
- Vì sao 640×224 nhanh gần gấp 3 so với 640×640?

---

## Ngày 16 — NanoDet-Plus: giải mã đầu ra và ba lỗi "đúng mô hình, sai đầu vào"

### Mục tiêu hôm nay
- Mô tả tensor vào/ra của NanoDet và cách giải mã một hộp từ phân phối 8 bin.
- Kể ba lỗi đầu vào đã sửa và vì sao mỗi lỗi "hỏng lặng lẽ".
- Giải thích ô nhìn xa.

### Kiến thức cần đọc

**1. Vì sao NanoDet-Plus.** 0,9 GFLOPs, backbone ShuffleNetV2 (conv nhóm + tráo kênh, ít phép nhân, hợp NEON), anchor-free, huấn luyện sẵn trên COCO nên có ngay xe con, xe máy, xe đạp, bus, tải mà không cần gán nhãn.

**2. Tensor vào.** `(1, 3, 320, 320)` float32, thứ tự kênh **BGR**, chuẩn hoá `(pixel − mean) / std` với `mean = (103,53; 116,28; 123,675)`, `std = (57,375; 57,12; 58,395)`. Đây là thống kê ImageNet theo thứ tự BGR.

**3. Tensor ra.** `(1, 2125, 112)`. 2125 = 40² + 20² + 10² + 5² ô lưới của 4 thang stride 8/16/32/64. 112 = 80 điểm lớp + 4 cạnh × 8 bin.

**4. Giải mã một hộp (Generalized Focal Loss).** Thay vì dự đoán thẳng "cạnh trái cách tâm 13,2 px", NanoDet dự đoán một **phân phối** trên 8 bin `{0..7}` (`reg_max = 7`) cho mỗi cạnh; khoảng cách = kỳ vọng của phân phối × stride:
```
d_cạnh = ( Σ_{i=0..7} softmax(p_i) · i ) · stride
```
Cho biên chính xác hơn khi hộp nhỏ hoặc mờ, vì mạng được phép "lưỡng lự" giữa hai bin. Tâm ô lưới là `(x·stride, y·stride)`, **không** `(x + 0,5)·stride`; hộp = `(cx − d_L, cy − d_T, cx + d_R, cy + d_B)`. Điểm lớp qua sigmoid, lấy max; lọc theo ngưỡng; NMS.

**5. Ba lỗi đầu vào đã sửa** (chú thích đầu `nanodet_engine.hpp`). Chúng là bài học chung cho mọi mô hình triển khai:
1. *RGB thay vì BGR, hoặc sai mean/std.* Đảo kênh thì đèn hậu đỏ thành xanh, mạng thấy một thế giới khác. **Không có lỗi nào báo**, chỉ kém đi lặng lẽ. Loại lỗi nguy hiểm nhất.
2. *Tâm ô `(x + 0,5)·stride`.* Lệch nửa ô → mọi hộp lệch 4–32 px, đủ làm IoU với tracker tụt.
3. *Kéo giãn 640×360 thành 320×320.* Xe dẹt 1,8 lần theo chiều dọc, nằm ngoài phân phối huấn luyện. Phải **letterbox**: thu theo tỷ lệ về 320×180, đệm phần còn lại.

**6. Ô nhìn xa (far window): mua pixel ở 60 m với giá 0.** Xe 1,8 m ở 60 m rộng `457·1,8/60 ≈ 14 px` trên ảnh 640; qua letterbox về 320 còn **7 px**, sát ranh giới phát hiện (`min_box_px = 6`). Letterbox để lại khoảng **128 hàng đệm** phía dưới bỏ không. Code đặt vào đó một dải đường 320×128 quanh điểm tụ **ở tỷ lệ gốc 1:1** (gấp đôi ảnh chính). Xe 60 m trong ô này rộng 14 px trở lại. Đầu vào vẫn 320×320 nên **chi phí không đổi**.
Chi tiết đúng kỹ thuật: ô bắt đầu ở hàng chia hết cho 32 và cách ảnh chính ≥ 8 px, để các ô lưới stride lớn không trải qua ranh giới hai ảnh (tránh hộp "lai"); hộp trong ô xa phải nằm trọn trong ô mới được đổi toạ độ và gộp NMS với ảnh chính. Vì sao không chạy hai lần (toàn ảnh + vùng xa)? Gấp đôi thời gian cho cùng lợi ích.

**7. Ngưỡng ngày/đêm có trễ.** Đêm xe tối, ít chi tiết, mạng cho điểm thấp hơn → ngưỡng 0,20 thay vì 0,30. Chuyển sang đêm khi độ sáng trung bình mặt đường < 55, về ngày khi > 65. Khoảng 55–65 là vùng trễ để không bật/tắt liên tục khi qua bóng cầu vượt.

**8. Map lớp.** COCO: car(2), motorcycle(3), bicycle(1), bus(5), truck(7) → `VC_CAR, VC_MOTORBIKE, VC_BICYCLE, VC_BUS_TRUCK`; mỗi lớp có bề rộng thật riêng (1,8 / 0,75 / 0,60 / 2,45 m) dùng cho khoảng cách.

### Ứng dụng vào dự án
- `APP/nanodet_engine.hpp` (381 dòng): tiền xử lý, letterbox + ô xa, giải mã GFL, NMS, ngưỡng ngày/đêm.
- `APP/detection_filter.hpp` (65 dòng): lọc hộp theo kích thước, vị trí.

### Đọc trong repo
1. `BCKT` mục 4.1, 4.2, 4.3, 4.5.
2. `KT` mục 1.3.
3. `APP/nanodet_engine.hpp`: chú thích đầu file, hàm tiền xử lý, hàm giải mã.

### Thực hành
`ngay16.py` (cần `pip install onnxruntime` trong một venv, ví dụ `~/venvs/tsr`):
```python
import onnxruntime as ort, numpy as np, cv2
M='/home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app/models/nanodet-plus-m_320.onnx'
s = ort.InferenceSession(M, providers=['CPUExecutionProvider'])
for i in s.get_inputs():  print('in ', i.name, i.shape)
for o in s.get_outputs(): print('out', o.name, o.shape)
```
Kiểm tra `(1,3,320,320)` và `(1,2125,112)`. Nếu còn thời gian: letterbox một khung, chuẩn hoá BGR, chạy, in 5 ô có điểm lớp cao nhất và giải mã hộp của ô đầu theo mục 4.

### Tự kiểm tra
- 2125 và 112 đến từ đâu?
- Vì sao lỗi BGR/RGB nguy hiểm hơn lỗi làm app crash?
- Ô nhìn xa mua thêm pixel bằng cách nào mà không tốn thêm thời gian?

---

## Ngày 17 — ONNX Runtime và lượng tử hoá INT8

### Mục tiêu hôm nay
- Hiểu ONNX là gì, ONNX Runtime chạy nó thế nào, luồng intra-op là gì.
- Giải thích lượng tử hoá tĩnh theo kênh dạng QDQ và vì sao hiệu chỉnh phải dùng ảnh dashcam.
- Đo được FP32 và INT8 trên laptop.

### Kiến thức cần đọc

**1. ONNX.** Định dạng đồ thị tính toán: các **nút** là toán tử (Conv, Relu, Add, Resize...), các **cạnh** là tensor, trọng số nhúng trong file. **Opset** là phiên bản bộ toán tử; export opset 12 để ONNX Runtime 1.18 trên Pi chắc chắn hỗ trợ. Framework huấn luyện (PyTorch, Ultralytics) export ra ONNX; bộ chạy (ONNX Runtime, gọi tắt ORT) nạp và thực thi, không cần PyTorch.

**2. ONNX Runtime.** `Ort::Env` → `Ort::SessionOptions` (số luồng `SetIntraOpNumThreads`, provider CPU) → `Ort::Session(env, path, opts)` → `session.Run(...)` với tensor vào, nhận tensor ra. **Intra-op threads** là số luồng chia một toán tử (một conv lớn) ra chạy song song. Thêm luồng chỉ lợi khi toán tử đủ lớn và băng thông bộ nhớ còn dư (ngày 24 bàn về Amdahl).

**3. Lượng tử hoá: ý tưởng.** Thay số thực 32 bit bằng số nguyên 8 bit: `q = round(x / s) + z`, với `s` là **thang đo** (scale) và `z` **điểm không** (zero point). Giải ngược `x ≈ s·(q − z)`. Mất độ chính xác chút ít, đổi lại: trọng số nhỏ 4 lần, băng thông nhớ giảm 4 lần, và NEON nhân-cộng **16 phần tử INT8 mỗi lệnh** thay vì 4 phần tử FP32.

**4. Bốn lựa chọn và lý do.**

| Lựa chọn | Nghĩa | Vì sao dự án chọn |
|---|---|---|
| **Tĩnh** (static) | Thang đo activation cố định, tính trước bằng tập ảnh hiệu chỉnh | Lượng tử hoá *động* phải đo min/max activation mỗi lần chạy, tốn thời gian, mất lợi thế trên CPU yếu |
| **Theo kênh** (per-channel) | Mỗi bộ lọc conv một thang riêng | Các bộ lọc trong một lớp có biên độ rất khác nhau; một thang chung làm bộ lọc nhỏ mất hết độ phân giải |
| **QDQ** | Chèn nút Quantize/Dequantize quanh toán tử | ORT tự gộp thành phép INT8; file vẫn mở được bằng công cụ chuẩn |
| **Hiệu chỉnh trên ảnh dashcam 640×360 thật** | Chạy N ảnh, ghi phân bố activation để chọn `s, z` | Thang đo phụ thuộc phân phối ảnh. Hiệu chỉnh trên ảnh COCO (người, đồ trong nhà) cho thang sai với đường phố, nhất là ban đêm |

**5. Kết quả đo trên Pi.** NanoDet: 151 → **85 ms**. Biển báo: 641 → **324 ms**. Độ chính xác NanoDet AP50 0,466 → 0,465 (không đổi). Biển báo INT8 cho điểm thấp hơn FP32 khoảng 0,04, nên ngưỡng hạ 0,40 → 0,35: lượng tử hoá làm lệch **hiệu chỉnh xác suất**, không chỉ độ chính xác, nên ngưỡng phải chỉnh theo.

**6. Export từ Ultralytics.** `model.export(format='onnx', imgsz=(224, 640), opset=12)` cho tsr; đầu ra `(1, 4 + 17, 2940)` với 2940 = 28×80 + 14×40 + 7×20 ô của stride 8/16/32 trên 224×640.

### Ứng dụng vào dự án
- `APP/tools/quant_int8.py` (69 dòng): dùng `onnxruntime.quantization.quantize_static`, QDQ, per-channel, `CalibrationDataReader` đọc ảnh dashcam.
- App nạp `models/<tên>_int8.onnx` nếu có (`adas_is_int8()` trong `CameraWorker.h`); `ADAS_INT8=0` ép FP32.
- `recipes-ml/onnxruntime/onnxruntime_1.18.1.bb`: build ORT cho aarch64.

### Đọc trong repo
1. `BCKT` mục 4.4.
2. `APP/README_VI.md` mục "lượng tử hóa INT8".
3. `APP/tools/quant_int8.py` toàn bộ; `APP/nanodet_engine.hpp` phần tạo `Ort::Session`.

### Thực hành
```bash
source ~/venvs/tsr/bin/activate 2>/dev/null
cd ~/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app
python tools/quant_int8.py --help     # xem cách dùng; chạy lại cho nanodet nếu muốn
```
`ngay17.py`: nạp `nanodet-plus-m_320.onnx` và bản `_int8`, mỗi bản chạy 50 lần với `intra_op_num_threads` = 1 rồi 4, in ms trung bình. Ghi 4 con số. Hỏi: 4 luồng nhanh hơn 1 luồng bao nhiêu lần? Vì sao không phải 4?

### Tự kiểm tra
- `s` và `z` trong lượng tử hoá là gì? Vì sao per-channel tốt hơn per-tensor?
- Vì sao hiệu chỉnh phải dùng ảnh dashcam?
- Vì sao INT8 không chỉ nhanh hơn mà còn đòi chỉnh ngưỡng?

---

## Ngày 18 — Theo vết kiểu SORT và bù trễ bằng optical flow

### Mục tiêu hôm nay
- Giải thích tracker: Kalman 8D, ghép IoU tham lam, vòng đời theo lần chạy detector.
- Giải thích optical flow Lucas–Kanade và cách `box_flow` kéo hộp cũ về khung hiện tại.
- Kể các luật chọn xe dẫn đầu.

### Kiến thức cần đọc

**1. Bài toán theo vết.** Detector cho hộp rời rạc mỗi lần chạy, không nói hộp này là xe nào. Tracker gán **ID** ổn định qua thời gian, lọc nhiễu, và dự đoán giữa các lần chạy. **SORT** = Kalman + ghép bằng IoU. **DeepSORT** thêm một mạng trích đặc trưng ngoại hình để ghép lại xe bị che lâu. Dự án dùng kiểu SORT: camera đi cùng chiều, xe hiếm khi bị che lâu rồi xuất hiện lại; mạng thứ tư không có chỗ trong ngân sách CPU.

**2. Trạng thái 8 chiều `[cx, cy, w, h, vx, vy, vw, vh]`.** Có cả tốc độ thay đổi kích thước `vw, vh`: xe tới gần thì hộp phình ra, giữa hai lần detector hộp vẫn phình đúng nhịp. `F` là ma trận vận tốc hằng với **dt thật**, vì detector chạy 4–8 Hz không đều.

**3. Ghép hộp mới với track.** Tính IoU giữa mọi hộp và mọi track (đã dự đoán tới thời điểm hộp), cộng thêm khoảng cách tâm, chỉ xét **cùng lớp**. Ghép **tham lam** (greedy): cặp IoU cao nhất trước, loại hai bên ra, lặp. Thuật toán Hungarian tối ưu toàn cục nhưng với dưới 10 xe kết quả gần như giống nhau, nên không đáng.

**4. Vòng đời track.** `tentative` (mới thấy 1 lần) → `confirmed` (khớp lần **thứ 2**) → `lost` (không khớp) → xoá. **Đếm theo lần chạy detector, không theo giây.** Lỗi gốc: luật "3 lần khớp trong 0,5 s" không bao giờ thoả khi detector chỉ 4 Hz, nên không xe nào được xác nhận. Đếm theo lần chạy thì logic độc lập với tốc độ phần cứng. Giây chỉ làm cận trên: `max_coast_s = 1,5` (track mất quá 1,5 s thì xoá).

**5. Optical flow và Lucas–Kanade.** Giả định *độ sáng hằng*: điểm ảnh dịch `(u, v)` giữa hai khung mà giữ nguyên độ sáng → `I_x·u + I_y·v + I_t = 0` (một phương trình, hai ẩn). Lucas–Kanade giả định mọi pixel trong một **cửa sổ** nhỏ (ví dụ 21×21) dịch như nhau, cho nhiều phương trình, giải bình phương tối thiểu. Chỉ chính xác với dịch chuyển nhỏ (vài px), nên dùng **pyramid**: thu nhỏ ảnh nhiều mức, ước lượng ở mức thô rồi tinh dần. Điểm theo dõi phải là **góc** (Shi–Tomasi), vì cạnh thẳng không xác định dịch chuyển dọc theo cạnh.

**6. `box_flow`: kéo hộp trễ 0,2 s về hiện tại.** Kết quả detector thuộc về khung đã đưa vào 0,2 s trước; đưa thẳng vào tracker là đưa **phép đo sai thời điểm**, Kalman sẽ kéo trạng thái về quá khứ. Cách làm:
- `FrameHistory` giữ ảnh xám thu nhỏ của 0,5 s gần nhất.
- Lấy góc *bên trong* hộp (thụt vào, vì mép hộp chứa nền), theo dõi bằng LK pyramid từ khung cũ tới khung mới nhất.
- Dịch hộp theo **trung vị** độ dịch; co giãn theo **trung vị** thay đổi khoảng cách giữa các cặp điểm.
- Trung vị thay vì trung bình vì vài điểm rơi vào nền chuyển động khác xe; ảnh thu nhỏ vì LK trên 320 px chỉ 1–2 ms.
- Đã thử đưa flow vào Kalman mỗi khung: không tốt thêm (flow giữa khung liền nhau tương quan mạnh với dự đoán vận tốc, chỉ thêm nhiễu). Nên chỉ sửa hộp.
Kết quả: IoU trung bình tăng trên cả 6 clip (cao tốc 0,57 → 0,67–0,68).
**Giới hạn cố hữu**: flow chỉ mang được xe *đã biết*. Xe *mới* phải chờ lần detector kế (tới 0,25 s) + 0,2 s trễ + một lần khớp để xác nhận ≈ **0,4–0,6 s**. Đây là thành phần lớn nhất của độ trễ hệ thống.

**7. Xe dẫn đầu (lead) và "trong làn".**
- "Trong làn" = **bề rộng xe (mét) chồng lên hành lang làn** (dùng `left_trk/right_trk`), không phải "tâm hộp nằm giữa hai vạch trong ảnh", vì phối cảnh làm xe làn bên trông như lấn vào.
- Trễ **7/10 vào, 3/10 ra** trên bộ nhớ 10 khung: xe đi sát vạch không làm lead đổi liên tục.
- Ngoài 40 m, vạch **kéo thẳng** theo hướng tại 40 m, không dùng `c2·z²`: ngoại suy bậc hai ra 65 m từng đặt một xe tải vào làn mình dù nó ở ngoài 1 m.
- Lead = xe gần nhất trong làn; chỉ đổi khi xe khác gần hơn ≥ 3 m trong 0,3 s; giữ 0,4 s khi bị che.
- **Tạt đầu** (cut-in): tốc độ ngang hướng vào làn ≥ 0,7 m/s kéo dài 0,4 s → nhãn "[TẠT ĐẦU!]". Xe vừa vượt từ mép ảnh phải ở trọn trong ảnh 1 s mới được tin, vì hộp bị cắt ở mép cho tốc độ ngang giả.

### Ứng dụng vào dự án
- `APP/vehicle_tracker.hpp` (577 dòng): Kalman 8D, ghép, vòng đời, lead, cut-in, FCW.
- `APP/box_flow.hpp` (115 dòng): `FrameHistory`, LK, trung vị.
- `APP/fast_vehicle_detector.hpp` (233 dòng): detector xe thuần CV (bóng gầm + đối xứng) dùng khi `ADAS_CV_ONLY=1`.

### Đọc trong repo
1. `BCKT` mục 5 (5.1 → 5.5).
2. `APP/README_VI.md` mục v3.2 "Sửa thuật toán chọn xe phía trước".
3. `APP/box_flow.hpp` toàn bộ → `APP/vehicle_tracker.hpp` phần Kalman, ghép, vòng đời (bỏ qua FCW tới ngày 20).

### Thực hành
```bash
./build-x86/test_flow ~/demo/yocto-adas/test_chuan.mp4 2>&1 | tail
```
Xem IoU có/không bù trễ. Rồi chạy `./run_laptop.sh test_chuan.mp4 --cv` và bản thường trên cùng video, ghi 2 tình huống bản CV thuần hỏng (bóng gầm mất khi trời râm? xe màu tối?).

### Tự kiểm tra
- Vì sao vòng đời đếm theo lần chạy detector?
- Vì sao hộp detector 0,2 s tuổi là "phép đo sai thời điểm"? Flow sửa thế nào?
- Xe mới mất 0,4–0,6 s mới được cảnh báo: ba thành phần của con số đó?

---

## Ngày 19 — Đo khoảng cách: hai phép đo, trộn theo phương sai, lọc `[z, ż]`

### Mục tiêu hôm nay
- Viết hai công thức khoảng cách và phương sai của chúng, giải thích vì sao cái này tốt ở gần, cái kia tốt ở xa.
- Chứng minh công thức trộn nghịch đảo phương sai trong 5 dòng.
- Giải thích bộ lọc `[z, ż]` và điều kiện "đang áp sát".

### Kiến thức cần đọc

**1. Hai phép đo độc lập** (`RoadGeometry::estimateRange`):
```
z_w = W · f / w_px             theo bề rộng hộp;  W = 1,8 m (xe con)
z_g = h · f / (y_đáy − v_h)    theo điểm chạm đất (công thức ngày 5)
```
Phương sai tương đối (ước lượng trong code): `var_w ≈ (1,5 / w_px)² + 0,01` (mép hộp ±1,5 px, cộng 10 % cho bề rộng xe thật khác 1,8 m); `var_g ≈ (4 / Δv)²` (chồng chềnh ±4 px).

| | Theo bề rộng | Theo điểm chạm đất |
|---|---|---|
| Phụ thuộc | xe rộng đúng 1,8 m (±10 %) | đường phẳng, chân trời đúng, thấy đáy xe |
| Ở 20 m | w = 41 px, nhiễu ±4 % | Δv = 31 px, nhiễu ±13 % |
| Ở 60 m | w = 14 px, nhiễu ±11 % | Δv = 10 px, nhiễu ±39 % |

Chúng hỏng ở những chỗ khác nhau nên bổ sung cho nhau.

**2. Trộn theo nghịch đảo phương sai.** Tìm `a` sao cho `z = a·z_w + (1−a)·z_g` có phương sai nhỏ nhất: `Var = a²·v_w + (1−a)²·v_g`; đạo hàm theo `a` bằng 0 → `a = v_g / (v_w + v_g)`. Viết lại:
```
z = (z_w / v_w + z_g / v_g) / (1 / v_w + 1 / v_g)
```
Đúng công thức bước cập nhật Kalman (ngày 11). Nó tự động: ở gần dùng cả hai, ở xa gần như chỉ dùng bề rộng (bảng trên).

**3. Trường hợp đặc biệt, mỗi cái có lý do vật lý.**
- Hộp chạm mép trái/phải ảnh: bề rộng thấy được nhỏ hơn thật, `z_w` cho quá gần (lỗi cũ "LEAD 2,8 m" với xe làn bên). Chỉ dùng `z_g`.
- Đáy xe bị capô che (ngày 5, mục 6): không thấy điểm chạm đất. Chỉ dùng `z_w`, nhưng không gần hơn đường capô.
- Kết quả kẹp trong 2–120 m.

**4. Bộ lọc `[z, ż]` cho từng xe.**
- Nhiễu đo **tỷ lệ theo khoảng cách**: `σ = 0,5 + 0,08·z` (8 %). Đúng bản chất "sai số tương đối hằng" của phép đo theo bề rộng. Nhiễu hằng sẽ quá tin ở xa, quá nghi ở gần.
- **Cổng ngoại lai 4σ**: phép đo lệch quá 4σ so với dự đoán bị bỏ (hộp nhảy sang xe khác). Nhưng **3 lần bị loại liên tiếp** thì chính bộ lọc sai (tracker vừa đổi xe) → khởi tạo lại.
- `ż` không lấy từ Kalman mà từ **hồi quy tuyến tính trên cửa sổ 1,5 s**, kèm **sai số chuẩn của độ dốc**. "Đang áp sát" chỉ được tin khi độ dốc vượt sai số của chính nó và track đủ 0,8 s tuổi. Lấy đạo hàm tín hiệu nhiễu cần đủ thời gian để nhiễu trung bình bớt; vì vậy `ż` tốt ở gần, kém ở xa.

### Ứng dụng vào dự án
- `APP/road_geometry.hpp`: `estimateRange()`.
- `APP/vehicle_tracker.hpp`: bộ lọc khoảng cách mỗi track, hồi quy `ż`, cờ "đang áp sát".
- Số 4 px trong `var_g` là ±0,5° chồng chềnh (ngày 5). Số 0,08 là 8 % tương đối.

### Đọc trong repo
1. `BCKT` mục 6 (6.1, 6.2).
2. `APP/road_geometry.hpp` hàm `estimateRange`; `APP/vehicle_tracker.hpp` phần khoảng cách.

### Thực hành
`ngay19.py`: với `z` thật 10 → 70 m, mô phỏng `w_px = 1,8·457/z + nhiễu(1,5 px)` và `Δv = 617/z + nhiễu(4 px)`, tính `z_w`, `z_g`, trộn theo mục 2. In sai số tuyệt đối của ba cái ở 10, 20, 40, 60 m. Nhận xét ở xa cái trộn gần cái nào.

### Tự kiểm tra
- Suy ra `a = v_g/(v_w+v_g)` không nhìn.
- Hai trường hợp đặc biệt và lý do vật lý?
- Vì sao `ż` tốt ở gần, kém ở xa? Điều này ảnh hưởng gì đến FCW (ngày mai)?

---

## Ngày 20 — FCW: logic hiện tại, giới hạn vật lý, và TTC từ tốc độ phình to của hộp

### Mục tiêu hôm nay
- Kể logic FCW hai mức và điều kiện "đang chạy".
- Tính quãng đường dừng và chỉ ra ngưỡng 18 m đủ ở tốc độ nào.
- Suy ra `TTC = s/ṡ` và giải thích vì sao nó triệt tiêu ba nguồn sai số lớn nhất.

### Kiến thức cần đọc

**1. Logic hiện tại** (`vehicle_tracker.hpp`, chú thích "no TTC: not needed in this product"):

| Mức | Điều kiện |
|---|---|
| 2 – "NGUY HIỂM: PHANH GẤP!" | đang chạy và lead ≤ 10 m; hoặc đang áp sát và < 3,5 m |
| 1 – cảnh báo | đang chạy và ≤ 18 m; hoặc **headway < 0,8 s** (khi có tốc độ OBD); hoặc đang áp sát và < 6 m |

"Đang chạy" = tốc độ > 2 m/s, hoặc chưa biết tốc độ nhưng khoảng cách đang giảm (để không kêu khi kẹt xe bò 5 km/h). Tăng mức ngay, giảm mức sau 0,5 s. **Headway** = `z / v_xe` là "bao nhiêu giây nữa tới chỗ xe trước đang đứng", quy tắc 2 giây quen thuộc.

**2. Vì sao không dùng TTC từ khoảng cách.** `TTC = z / (−ż)`; `ż` là đạo hàm của khoảng cách đã nhiễu (ngày 19). Ở 40 m, `z` nhiễu ±7 % nên `ż` cần hơn 1 s hồi quy mới ổn, tức TTC đến muộn hơn 1 s. Code gọi là "muộn và nhiễu". Quyết định đúng.

**3. Ngưỡng cố định là cảnh báo "gần quá", không phải cảnh báo va chạm.** Quãng đường dừng trước vật **đứng yên**, với phản xạ 1 s và phanh 7 m/s²: `d = v·1 + v²/(2·7) = v + v²/14`.

| Tốc độ | 18 m tương đương | Cần để dừng |
|---|---|---|
| 30 km/h (8,3 m/s) | 2,2 s | 13 m → 18 m đủ |
| 50 km/h (13,9 m/s) | 1,3 s | 28 m |
| 72 km/h (20 m/s) | 0,9 s | 49 m |
| 100 km/h (27,8 m/s) | 0,65 s | 83 m |

Trong phố và kẹt xe, thiết kế hợp lý. Trên cao tốc gặp xe đứng yên (tình huống FCW quan trọng nhất), cảnh báo ở 18 m đến khi không còn tránh được. Headway < 0,8 s cứu trường hợp **bám đuôi** xe đang chạy, nhưng không cứu trường hợp **xe trước đứng yên**.

**4. Trần vật lý của cấu hình.** Xe được phát hiện tin cậy tới ~60 m (nhờ ô nhìn xa). Tốc độ lớn nhất còn dừng kịp trước vật đứng yên thấy ở 60 m: giải `v + v²/14 = 60` → `v ≈ 22,8 m/s ≈ 82 km/h`. Trừ độ trễ hệ thống ~0,5 s (ngày 18) còn **~75 km/h**. Đây là trần của *cảm biến*, không tối ưu code nào vượt được; muốn cao hơn phải tăng độ phân giải / ống kính hẹp hơn, hoặc thêm radar.

**5. Hướng đúng: TTC từ tốc độ phình to.** Vật kích thước thật `S` ở khoảng cách `z` có kích thước ảnh `s = S·f/z`. Đạo hàm theo thời gian: `ṡ = −S·f·ż/z²`. Chia cho `s`:
```
ṡ / s = −ż / z     →     TTC = z / (−ż) = s / ṡ
```
TTC tính thẳng từ **tỷ lệ phình to của hộp**, không cần `f`, `h`, chân trời hay bề rộng xe giả định. Ba nguồn sai số lớn nhất của tuần 1 **triệt tiêu**. Các hệ thống một camera thương mại tính TTC theo cách này. Và `box_flow.hpp` **đã đo sẵn** đúng đại lượng cần: trung vị thay đổi khoảng cách giữa các điểm đặc trưng (chính xác hơn bề rộng hộp nhiều, vì dùng hàng chục điểm thay vì hai mép). Tích luỹ theo thời gian với bộ lọc trên `log s` (vì `d(log s)/dt = ṡ/s`) cho TTC sạch. Khi đó thêm luật TTC ≈ 2–2,7 s (mức Euro NCAP) dùng được ở mọi tốc độ trong trần; giữ ngưỡng 10/18 m cho kẹt xe. Đây là bài tập lớn số 1 của ngày 30.

### Ứng dụng vào dự án
- `APP/vehicle_tracker.hpp`: hàm tính `threatLevel`, headway, cờ `approaching`, hysteresis 0,5 s.
- `CameraWorker.h`: `setEgoSpeedKph()` nhận tốc độ từ OBD; `egoMps()` trả −1 với video thử (không biết tốc độ → điều kiện "đang chạy" dùng khoảng cách giảm).
- `PerceptionOutput.threatLevel` → `HudState.threat` → HUD.

### Đọc trong repo
1. `BCKT` mục 7 (7.1 → 7.4), đặc biệt 7.3 và 7.4.
2. `kien_thuc/03_THUAT_TOAN_ADAS.md` phần FCW.
3. `APP/vehicle_tracker.hpp` phần FCW.

### Thực hành
- Tính headway và quãng dừng cho xe của bạn ở 60 km/h cách lead 25 m. Có cảnh báo mức 1 không (theo bảng)? Có kịp dừng nếu lead đứng yên không?
- Trong `vehicle_tracker.hpp`, lần theo biến mức đe doạ từ lúc tính tới lúc ghi vào `PerceptionOutput`. Viết chuỗi tên hàm.
- Trong `box_flow.hpp`, chỉ ra dòng tính tỷ lệ co giãn (scale). Đó là `ṡ/s` sẵn có.

### Tự kiểm tra
- Vì sao điều kiện "đang chạy" cần thiết?
- 75 km/h đến từ đâu? Nó là giới hạn của code hay của cảm biến?
- Suy ra `TTC = s/ṡ` và nói ba thứ nó không cần.

---

## Ngày 21 — Biển báo: dải 640×224, hai mạng, bỏ phiếu theo track, bám bằng so khớp mẫu

### Mục tiêu hôm nay
- Giải thích vì sao TSR là bài toán "thiếu pixel" và mọi cơ chế đều để vắt thông tin từ 0,7–1,2 s.
- Kể lý do tách detector và bộ đọc số; cách bỏ phiếu; cách bám biển.
- Biết tsr21 đang thay tsr17 và sẽ phải sửa `kSignTable`.

### Kiến thức cần đọc

**1. Bản chất: thiếu pixel.** Biển P.127 đường kính 0,7 m, với `f = 457`:

| Khoảng cách | Biển rộng | Ý nghĩa |
|---|---|---|
| 13 m | 24 px | đọc số chắc chắn |
| 27 m | 12 px | ngưỡng tối thiểu để bỏ phiếu |
| ~33 m | 9–10 px | detector bắt đầu thấy |

Biển đặt lệch 5 m sang lề ra khỏi khung khi còn cách ~7 m. Cửa sổ đọc được là 27 → 7 m: **1,2 s ở 60 km/h, 0,7 s ở 100 km/h**. Mọi cơ chế dưới đây là để dùng tốt khoảng thời gian ngắn ấy.

**2. Dải 640×224 ở độ phân giải gốc.** Thời gian tỷ lệ với số pixel (640×640: 1170 ms; 640×224: 424 ms, FP32 trên Pi). Biển trên cột 2–5 m nên trong ảnh nằm **quanh và trên chân trời**; dải đặt sao cho 65 % ở trên chân trời. **Không thu nhỏ**: biển đã nhỏ, thu thêm là mất.

**3. Detector tsr17 (YOLO11n).** Anchor-free, đầu ra `(1, 4+17, 2940)`: 4 toạ độ hộp + 17 điểm lớp cho mỗi ô. Giải mã: lọc theo điểm lớp cao nhất > ngưỡng (0,35 với INT8), **NMS không phân lớp** (một biển chỉ có một nhãn). 17 lớp: Giới hạn tốc độ, Hết hạn chế tốc độ, Hết mọi lệnh cấm, Khu đông dân cư / Hết, Đường cao tốc / Hết, Cấm đi ngược chiều, Dừng lại, các biển nguy hiểm (giao đường ưu tiên/không ưu tiên, người đi bộ, trẻ em, đường sắt, chỗ ngoặt, gờ giảm tốc), và "Biển báo" (khác). Huấn luyện trên VR-TSD-2 + VNTS + ảnh render; mAP50 0,63 trên 13 lớp có mặt trong video giữ lại, biển tốc độ 0,90.

**4. Vì sao tách hai mạng** (detector + bộ đọc số) thay vì "mỗi giá trị tốc độ một lớp":
1. *Thiếu dữ liệu*: mỗi giá trị cần hàng trăm ảnh thật; biển 5, 15, 25 km/h hầu như không có ở Việt Nam.
2. *Hai bài toán khác bản chất*: "ở đâu có biển tròn viền đỏ" cần ngữ cảnh rộng; "số trong vòng tròn là gì" cần chi tiết hẹp.
3. *Phân lớp học được hoàn toàn bằng dữ liệu tổng hợp*: chữ số theo mẫu QCVN 41:2019 nên vẽ được chính xác; `speed_sign_synth.py` vẽ với 10 font rồi làm xấu như camera thấy (12–64 px, mờ, nghiêng, nén JPEG, tối, chói). Detector thì không, vì nền thật quá đa dạng.

**5. Bộ đọc số `speed_value.onnx`.** CNN nhỏ (206 k tham số), vào crop **xám 32×32** (màu không mang thông tin về chữ số; bỏ màu giảm 3 lần dữ liệu và tăng bất biến), ra 25 lớp: lớp `i < 24` → `(i+1)×5` km/h (5 → 120), lớp 24 = **không phải biển tốc độ**. Lớp cuối là tầng kiểm tra thứ hai: detector từng gọi nhầm biển hạn chế chiều cao P.117 ("3,5m") là biển tốc độ; mẫu âm huấn luyện gồm P.115–P.118 và các biển đỏ khác.

**6. Bỏ phiếu theo track.** Một crop 14 px đọc đúng ~60–70 %. Nhiều lần nhìn cộng lại đáng tin hơn nhiều (xấp xỉ suy luận Bayes với nhiều quan sát).

| Luật | Vì sao |
|---|---|
| Trọng số tăng theo kích thước crop; < 12 px không bỏ phiếu | Crop nhỏ ít thông tin; số 4 px dưới cầu vượt từng đọc ra "70" với độ tin 0,83 |
| Thắng khi ≥ 0,9 phiếu **và** gấp 2 lần phiếu thứ nhì | Ngưỡng tuyệt đối chặn quyết định quá sớm; ngưỡng tương đối chặn khi hai giá trị ngang ngửa (60 và 80) |
| Biển đôi gộp phiếu | Hai biển 100 cạnh nhau, một cái đọc đều ra 110; gộp thì cái đúng thắng |
| Biển tốc độ chỉ hiện khi đã đọc ra số | Thà không hiện còn hơn hiện biển không số (thực chất là biển chiều cao) |
| Phiếu tính theo **thời gian** (0,5 phiếu / 0,1 s), không theo khung | Khung liền nhau ở 30 Hz không độc lập (cùng độ mờ, góc nhìn); cộng mỗi khung là đếm một bằng chứng nhiều lần. Đó là cách biển 120 bị chốt thành "10" trong 0,4 s (sửa 08/11) |
| Phiếu cũ mờ dần, hằng số thời gian 1 s | Biển to dần, lần đọc mới luôn rõ hơn lần cũ |

**7. Bám biển giữa hai lần detector** (0,6–1 s/lần, chỉ kịp nhìn 1–2 lần):
- **So khớp mẫu** `TM_CCOEFF_NORMED`: tương quan chuẩn hoá giữa mẫu `T` và vùng ảnh `I`, bằng `Σ(T−T̄)(I−Ī) / √(Σ(T−T̄)²·Σ(I−Ī)²)`, bất biến với độ sáng và độ tương phản. Thử 3 tỷ lệ vì biển to dần.
- Luôn dùng **crop gốc của detector** làm mẫu, không cắt lại từ khung vừa bám: cắt lại mỗi khung cộng dồn lệch nhỏ và trượt khỏi biển.
- Kiểm tra độ tương phản (độ lệch chuẩn ≥ 15): mẫu nhỏ khớp cao với trời trơn.
- `snapToRing`: bắt hộp vào **vòng đỏ** của biển, mốc tuyệt đối để kéo hộp về khi so khớp mẫu trôi.
- Chạy lại trên **các khung đã lưu**: kết quả detector về muộn, nên bám tiếp qua các khung từ lúc đó tới hiện tại.

**8. Đòn bẩy lớn nhất không nằm ở thuật toán.** Camera đang chụp 640×480; C270 hỗ trợ 1280×720. Giữ 640 px cho làn và xe, nhưng **cắt biển từ ảnh 720p** để đọc số: khoảng cách đọc được gấp đôi (24 px ở ~26 m), cửa sổ đọc dài gấp đôi, model không đổi. Chi phí: giải mã JPEG 720p mỗi khung (có thể dùng `v4l2jpegdec` phần cứng). Cần đo trên Pi.

**9. tsr21 đang thay tsr17.** 21 lớp = 16 lớp cũ + `no_overtake`, `signal_junction`, `slow`, `roundabout`, và `other` (index 20). Dữ liệu `~/claude_scratch/datasets/tsr21s` (thật + 3200 tổng hợp), script `~/tsr_train/train21.py`. Khi xong: export ONNX `imgsz=(224,640)` opset 12 → `tools/quant_int8.py` → cập nhật `kSignTable` trong `traffic_sign_engine.hpp` và icon HUD.

### Ứng dụng vào dự án
- `APP/traffic_sign_engine.hpp` (683 dòng): dải, giải mã YOLO, NMS, `SpeedValueReader`, bỏ phiếu, so khớp mẫu, `snapToRing`, `kSignTable`.
- `APP/tools/speed_sign_synth.py`, `train_speed_value.py`, `eval_speed_value.py`.
- Nhân: TSR chạy 2 luồng trên nhân 0+3 (`ADAS_TSR_CORES=0,3`).

### Đọc trong repo
1. `BCKT` mục 8 (8.1 → 8.5).
2. `APP/README_VI.md` mục "Nhận diện biển báo (TSR)", "đọc số trên biển giới hạn tốc độ", "biển giới hạn chiều cao bị đọc thành biển tốc độ", phần biển báo của "Cập nhật 08/11/2026".
3. `APP/traffic_sign_engine.hpp`: chú thích đầu file, `kSignTable`, hàm bỏ phiếu, hàm bám.

### Thực hành
Chạy `./run_laptop.sh ~/demo/yocto-adas/videos_bien/<video có biển tốc độ>.mp4`. Quan sát: biển hiện sau bao lâu từ khi mắt bạn thấy nó; số hiện cùng lúc hay sau; có lúc nào số đổi không. Đối chiếu với luật bỏ phiếu. Mở `kSignTable`, đếm 17 dòng và ghi ra 4 dòng sẽ phải thêm cho tsr21.

### Tự kiểm tra
- Vì sao TSR là bài toán "thiếu pixel"? Hai con số 1,2 s và 0,7 s tính ra sao?
- Ba lý do tách hai mạng?
- Vì sao phiếu phải tính theo thời gian, không theo khung?
- Đòn bẩy lớn nhất để đọc biển xa hơn là gì và tốn gì?

---

# TUẦN 4 — OBD, C++ đa luồng, Qt, web, Linux nhúng, Yocto và tổng hợp

---

## Ngày 22 — Chuyển động của chính xe (ego-motion) và OBD-II / ELM327

### Mục tiêu hôm nay
- Giải thích cách tách quay khỏi tịnh tiến trong optical flow mà không cần độ sâu.
- Đọc hiểu chuỗi lệnh AT và phản hồi `41 0D 3C` của ELM327.
- Chạy app với ELM327 giả lập.

### Kiến thức cần đọc

**A. Ego-motion (`ego_motion.hpp`)**

**1. Vấn đề.** Phần cứng không có IMU (con quay). Nhưng app cần biết xe mình đang quay (yaw) bao nhiêu °/s để vẽ quỹ đạo dự kiến khi không có vạch, và biết độ chúc (pitch) vì nó làm hỏng chân trời.

**2. Ý tưởng then chốt.** Dòng quang học (optical flow) của một điểm **tĩnh** trong cảnh = phần do **quay** camera + phần do **tịnh tiến**. Phần quay *không phụ thuộc độ sâu* của điểm. Phần tịnh tiến luôn hướng ra xa **tâm giãn nở** (FOE, Focus of Expansion: điểm trong ảnh mà xe đang lao tới) và có độ lớn tỷ lệ với `tốc_độ / độ_sâu`, một đại lượng *chưa biết*. Vậy thành phần flow **vuông góc với tia từ FOE tới điểm** không chứa tịnh tiến, dù điểm xa hay gần. Thành phần đó tuyến tính theo `(ω_x, ω_y, ω_z)`, nên giải được bằng bình phương tối thiểu có trọng số Tukey (ngày 10): điểm trên xe khác đang chuyển động sẽ có phần dư lớn → trọng số 0. FOE và phép quay giải xen kẽ 3 lần.

**3. Ứng dụng.**
- *Quỹ đạo dự kiến*: độ cong `k = ω / v`. Khi không có vạch, hành lang "xe mình sẽ đi" uốn theo khúc cua, nên xe phía trước trên khúc cua vẫn là lead.
- *Trạng thái rẽ có trễ*: vào khi > 6 °/s giữ 0,3 s, ra khi < 3 °/s. Chuyển làn đỉnh 2–5 °/s, cua cao tốc ~3 °/s, rẽ ở ngã tư 15–40 °/s. Ngưỡng 6 phân biệt được "rẽ ở ngã tư" với hai trường hợp kia.
- *Tốc độ từ ảnh*: điểm trên mặt đường có `z = h/y`, nên `tốc_độ = trung_vị(Δz)/dt`. Thang đo của nó là thang hiệu chỉnh, nên gắn nhãn "visual" và **không** thay được OBD cho giai đoạn hiệu chỉnh B (ngày 6).

**B. OBD-II và ELM327 (`obd_reader.hpp`)**

**4. OBD-II.** Chuẩn chẩn đoán bắt buộc trên xe; cổng 16 chân; trên xe hiện đại giao tiếp qua bus **CAN** (ISO 15765, 500 kbit/s). Yêu cầu dữ liệu có dạng `Mode PID`: Mode `01` = dữ liệu hiện tại; PID `0D` = tốc độ xe. Gửi `010D`, xe trả `41 0D 3C`: `41` = 0x40 + mode, `0D` = PID lặp lại, `3C` = 60 → **60 km/h** (một byte, 0–255 km/h).

**5. ELM327.** Chip phiên dịch: nhận chuỗi chữ qua serial, nói CAN với xe, trả chữ về. Lệnh cấu hình bắt đầu bằng `AT`. Chuỗi app dùng và ý nghĩa:

| Lệnh | Ý nghĩa | Vì sao |
|---|---|---|
| `ATZ` | reset, trả "ELM327 v1.5" | dùng để **dò cổng**: thiết bị nào trả lời có chữ "ELM" là ELM327 (tránh nhận nhầm GPS) |
| `ATE0` | tắt echo | không nhận lại lệnh mình gửi |
| `ATL0` | tắt linefeed | phản hồi gọn |
| `ATS0` | bỏ khoảng trắng giữa các byte | parse nhanh hơn |
| `ATH0` | bỏ header CAN | chỉ cần dữ liệu |
| `ATAT1` | adaptive timing | ELM tự chỉnh thời gian chờ ECU |
| `ATSP0` | protocol tự động | xe nào cũng chạy |
| `0100` | hỏi PID được hỗ trợ | kích hoạt tìm protocol, tới ~10 s; trả "UNABLE TO CONNECT" khi **xe tắt máy** → thử lại mỗi 3 s |
| `ATDPN` | tên protocol vừa dò | ghi log ("6" = CAN 11 bit 500 k) |
| `010D` / `010D1` | tốc độ; hậu tố `1` = dừng sau ECU đầu tiên trả lời (ELM ≥ 1.3) | tiết kiệm ~50 ms mỗi lần hỏi trên CAN |
| `ATRV` | điện áp ắc quy | chẩn đoán |

Baud thử lần lượt 38400 / 9600 / 115200. Chu kỳ hỏi `ADAS_OBD_PERIOD_MS=100` (10 lần/s).

**6. Bluetooth.** ELM327 Bluetooth dùng profile **SPP** (Serial Port Profile). Trên Linux: `bluetoothctl` → `pair`, `trust`; `rfcomm bind 0 <MAC>` tạo `/dev/rfcomm0`, từ đó giống cổng serial thường. Script `adas-obd-pair.sh` + `adas-obd-pair.service` làm việc này khi boot. Khi adapter vắng mặt (xe tắt / ở xa), app thử lại 15 s trong 2 phút đầu rồi 45 s (`ADAS_OBD_BT_RETRY_S`), vì Wi-Fi "pi4" và Bluetooth **dùng chung một chip sóng**: thử dày hơn làm Wi-Fi không nhận kết nối.

**7. Tốc độ dùng ở đâu.** FCW (headway, "đang chạy"), HUD, và hiệu chỉnh thang đo (giai đoạn B). Trạng thái: `NO_ADAPTER`, `NO_CAR`, `OK`... hiện trên dashboard.

### Ứng dụng vào dự án
- `APP/ego_motion.hpp` (370 dòng), `APP/obd_reader.hpp` (409 dòng), `APP/tools/fake_elm.py` (39 dòng).
- `pi_obd_pair.sh`, `files/adas-obd-pair.sh`, `adas-obd-pair.service`.
- `CameraWorker::setEgoSpeedKph()` nhận tốc độ; `PerceptionOutput.yawRate`, `egoTurn`, `pathCurv`.

### Đọc trong repo
1. `BCKT` mục 9.
2. `APP/README_VI.md` mục "tốc độ xe từ ELM327" và "ELM327 Bluetooth".
3. `APP/obd_reader.hpp` chú thích đầu file (dòng 1–30) và hàm khởi tạo (quanh dòng 240–320); `APP/ego_motion.hpp` chú thích đầu file.

### Thực hành
```bash
cd ~/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app
python3 tools/fake_elm.py &          # xem đầu file để biết nó tạo cổng giả nào (thường là một pty)
ADAS_OBD_DEV=<cổng pty in ra> ~/demo/yocto-adas/run_laptop.sh
```
Tốc độ phải hiện trên HUD và headway bắt đầu tham gia FCW. Rồi tự parse bằng tay: `41 0D 1E` là bao nhiêu km/h? `41 0D 64`?

### Tự kiểm tra
- Vì sao thành phần flow vuông góc với tia FOE không chứa tịnh tiến?
- `010D1` khác `010D` ở đâu và tiết kiệm gì?
- Vì sao Bluetooth không được thử lại quá dày?

---

## Ngày 23 — C++17 và đa luồng đủ để đọc `CameraWorker.h`

### Mục tiêu hôm nay
- Dùng được `std::thread`, `mutex`, `atomic`, `condition_variable` và hiểu hàng đợi 2 ô.
- Giải thích ghim nhân (affinity) và lỗi "kế thừa affinity" đã gặp.
- Viết chương trình producer/consumer nhỏ.

### Kiến thức cần đọc

**1. C++17 trong dự án.** Hầu hết logic là **header-only** (`.hpp` có cả khai báo và định nghĩa, `inline`). Dùng: `struct`/`class`, `std::vector`, `std::array`, `std::optional` (có hoặc không có giá trị), `std::unique_ptr` (sở hữu duy nhất, tự huỷ; ví dụ `Ort::Session`), **RAII** (tài nguyên gắn với vòng đời đối tượng: `lock_guard` tự mở khoá khi ra khỏi khối), `std::clamp`, `std::chrono::steady_clock` (đồng hồ đơn điệu để đo `dt`, không bị chỉnh giờ ảnh hưởng).

**2. Luồng và tranh chấp dữ liệu.** `std::thread t(hàm)` chạy `hàm` song song. Hai luồng cùng đọc/ghi một biến không bảo vệ là **data race**: hành vi không xác định, lỗi hiếm và không tái hiện được. Ba công cụ:
- `std::mutex` + `std::lock_guard<std::mutex> lk(m)`: chỉ một luồng vào vùng tới hạn. Dùng cho cấu trúc nhiều trường (một `struct`, một `cv::Mat`).
- `std::atomic<T>`: đọc/ghi một giá trị đơn không bị xé. `load(std::memory_order_relaxed)` khi chỉ cần "giá trị mới nhất, không cần thứ tự với biến khác": ví dụ `m_egoSpeedMps`, `m_lastLoopNs`.
- `std::condition_variable`: luồng chờ ngủ cho tới khi có tín hiệu, với `wait(lk, [&]{ return có_dữ_liệu; })` (luôn kèm điều kiện vì có thể bị đánh thức giả).

**3. Hàng đợi 2 ô `OnnxFrameQueue<T, CAP=2>`.** Fast path `push` khung mỗi 33 ms; detector `pop` mỗi ~200 ms. Nếu hàng đợi dài vô hạn, detector sẽ xử lý khung cũ dần và trễ tích luỹ. Hàng đợi **2 ô, ghi đè cái cũ nhất khi đầy** đảm bảo detector luôn lấy khung *gần mới nhất* → độ trễ bị chặn. `pop(out, timeout_ms=300)` dùng `condition_variable` để không quay vòng tốn CPU; `set_done()` để thoát sạch khi dừng.

**4. Tránh cấp phát heap trong vòng lặp.** `new`/`malloc` 30 lần/s × nhiều đối tượng gây phân mảnh và thời gian không đoán được. Dự án `reserve` vector trước, tái dùng `cv::Mat` bộ đệm, truyền tham chiếu. (README mục "Heap trong vòng lặp".)

**5. Ghim luồng vào nhân (CPU affinity).**
```cpp
cpu_set_t set; CPU_ZERO(&set); CPU_SET(2, &set);
pthread_setaffinity_np(pthread_self(), sizeof(set), &set);   // hoặc sched_setaffinity(0, ...)
```
Vì sao ghim: (a) độ trễ của fast path phải ổn định, nếu bộ lập lịch đặt NanoDet lên nhân 1 trong 85 ms, fast path lỡ 2–3 khung; (b) cache L1 riêng mỗi nhân, luồng nhảy nhân mất L1 nóng; (c) đo thật: hai mô hình AI chung nhân 3 làm nhân đó bận 98 % và cả hai cùng chậm, vì chuyển ngữ cảnh và phá cache tệ hơn tổng thời gian riêng.
**Lỗi kế thừa affinity**: luồng con *thừa hưởng* affinity của luồng tạo ra nó. Luồng giải mã của GStreamer, tạo từ fast path, bị ép lên nhân 1 → cả vòng lặp còn ~5 FPS. Luồng phụ của ONNX Runtime trong TSR cũng từng kế thừa nhân 1. Sửa: mở pipeline video trong phạm vi tạm cho phép nhân 0+1; nạp model TSR *sau khi* luồng TSR đã ghim nhân. Lỗi này không thấy được nếu không đo từng nhân (`top -H`, `pi_cpu_profile.sh`).

**6. Vì sao NanoDet 1 luồng, TSR 2 luồng (định luật Amdahl).** Tăng tốc tối đa khi song song hoá = `1 / (phần_tuần_tự + phần_song_song/N)`. Trong một mô hình nhỏ, phần tuần tự (nạp tensor, các lớp nhỏ) và băng thông bộ nhớ (~4 GB/s) giới hạn nên thêm luồng lợi ít mà lấy mất một nhân. TSR lớn hơn, chạy thưa, 2 luồng rút độ trễ một lần nhìn, quan trọng vì cửa sổ nhìn biển ngắn (ngày 21).

### Ứng dụng vào dự án
- `APP/CameraWorker.h`: `adas_pin_to_cores()` (dòng ~48), `adas_pin_to_core()`, `OnnxFrameQueue` (dòng ~182), `isHealthy()` (dòng ~278: vòng lặp phải chạy trong 2 s gần nhất), các `std::atomic` tốc độ, xi-nhan.
- `files/adas.env`: `ADAS_AI_CORES=2`, `ADAS_DET_THREADS=1`, `ADAS_TSR_CORES=0,3`, `ADAS_TSR_THREADS=2`.

### Đọc trong repo
1. `kien_thuc/04_CPP_VA_QT.md` phần C++.
2. `BCKT` mục 10.1.
3. `APP/CameraWorker.h` dòng 1–240 (helper, struct, `OnnxFrameQueue`, `HudState`).
4. Nguồn ngoài (45 phút): *C++ Concurrency in Action*, chương 2 và 3 (chỉ phần `thread`, `mutex`, `condition_variable`).

### Thực hành
`~/claude_scratch/hoc/ngay23.cpp`: một luồng producer đẩy số 1..100 mỗi 10 ms vào hàng đợi 2 ô ghi đè; một consumer pop mỗi 70 ms và in. Kiểm tra consumer in số *gần mới nhất* (bỏ qua số cũ) thay vì chạy tụt hậu. Build: `g++ -std=c++17 -O2 -pthread ngay23.cpp -o ngay23`. Thêm `pthread_setaffinity_np` ghim consumer vào nhân 1 và kiểm bằng `taskset -p <pid>` hoặc `ps -o psr`.

### Tự kiểm tra
- Khi nào dùng `atomic`, khi nào dùng `mutex`?
- Hàng đợi 2 ô ghi đè giải quyết vấn đề gì mà hàng đợi dài không giải quyết?
- Kể lại lỗi kế thừa affinity và cách sửa.

---

## Ngày 24 — Kiến trúc nhiều nhịp: đọc `CameraWorker.h` theo luồng dữ liệu

### Mục tiêu hôm nay
- Vẽ sơ đồ: mỗi luồng ở nhân nào, chu kỳ bao nhiêu ms, trao đổi qua cấu trúc nào.
- Trả lời: "khung hiện tại dùng kết quả detector của 0,2 s trước bằng cách nào mà hộp vẫn khớp xe".
- Hiểu CMake đủ để build lại một target test.

### Kiến thức cần đọc

**1. Tuần tự vs nhiều nhịp.** Pipeline *tuần tự* (mỗi khung chờ NanoDet) cho 85 ms/khung = 12 FPS và mọi thứ trễ thêm 85 ms. Pipeline *nhiều nhịp* (multi-rate, "Decoupled Multi-rate", README v5): làn và FCW chạy 30 Hz với hộp xe đã được mang về hiện tại; độ trễ fast path ~10 ms. Đánh đổi: thông tin xe *mới* đến chậm hơn (0,4–0,6 s), thông tin xe *đã biết* luôn tươi. Mẫu hình này có trong mọi hệ thống nhận thức xe tự lái: tách tần số của bộ nhận dạng (chậm, đắt) khỏi bộ theo vết và điều khiển (nhanh, rẻ).

**2. Bốn luồng và nhịp.**

| Luồng | Nhân | Chu kỳ | Việc | Trao đổi |
|---|---|---|---|---|
| Qt main + GStreamer | 0 | 30 Hz / 20 Hz vẽ | nhận khung, vẽ HUD, MJPEG | `HudState` qua signal |
| Fast path (`CameraWorker::run`) | 1 | 33 ms | resize 640; mask → BEV → khớp → Kalman → LDW; tracker dự đoán; kéo hộp AI mới nhất bằng box flow; FCW; đóng gói `PerceptionOutput` → `HudState` | `OnnxFrameQueue` (đẩy khung cho detector), mutex cho kết quả AI |
| NanoDet | 2 | ~200 ms | pop khung → tiền xử lý → `Run` → giải mã → NMS → hộp gắn `frameId` | ghi kết quả + `frameId` vào vùng chung |
| TSR | 0+3 (2 luồng ORT) | ~600 ms | dải 640×224 → YOLO → bỏ phiếu | kết quả biển vào `PerceptionOutput` |

**3. Luồng dữ liệu qua một khung** (đây là thứ phải đọc được trong `CameraWorker::run`):
1. Lấy khung từ `VideoCapture`; nếu rộng hơn 640, resize. Ghi `frameId`, thời điểm `t`.
2. `push` bản sao vào `OnnxFrameQueue` (detector tự lấy khi rảnh). `FrameHistory` lưu bản xám nhỏ (cho box flow).
3. Nếu có kết quả detector mới (của `frameId_cũ`): box flow kéo từng hộp từ khung `frameId_cũ` tới khung hiện tại, rồi `tracker.update(hộp, dt_thật)`. Nếu không: `tracker.predict(dt)`.
4. Lane detector trên khung hiện tại → `LaneOutput` (hai bộ làn).
5. Với mỗi track: `estimateRange` → bộ lọc `[z, ż]`; "trong làn" dùng `left_trk/right_trk`; chọn lead; cut-in; `threatLevel`.
6. LDW từ `left/right` + `rate`.
7. Ego-motion, hiệu chỉnh (nếu đủ điều kiện), TSR (lấy kết quả mới nhất).
8. Gói mọi thứ vào `PerceptionOutput` → chuyển thành `HudState` → `emit` một lần → vẽ overlay cho MJPEG.
9. Ghi `m_lastLoopNs` (nuôi watchdog, ngày 26).

**4. Nhịp phát video thử (sửa 08/11).** Đọc fps thật của file; video ≤ 30 fps phát theo fps của nó; > 30 fps vẫn xử lý 30 khung/s nhưng **bỏ qua** khung dư bằng `grab()` (không giải mã ra BGR). Quan trọng vì mọi đại lượng theo thời gian (`ż`, tốc độ ngang, debounce) sẽ sai cùng tỷ lệ nếu video chạy sai tốc độ.

**5. CMake.** `CMakeLists.txt` khai báo target: `adas_pi4` (app chính), các `test_*` (`test_pipeline`, `test_dual_engine`, `test_calib`, `test_flow`, `test_noise`, `test_lane`...). `find_package(OpenCV)`, `find_package(Qt5 COMPONENTS Core Quick ...)`, link ONNX Runtime qua `ONNXRUNTIME_DIR`. Build x86 trong `build-x86/`:
```bash
cd APP/build-x86 && cmake --build . --target test_lane -j4
```
Trên Pi, Yocto gọi CMake với toolchain chéo và thêm `-march=armv8-a+simd -mtune=cortex-a72 -O3 -ffast-math` (ngày 28 bàn tác dụng phụ).

### Ứng dụng vào dự án
- `APP/adas_types.hpp` (13 dòng) → `APP/adas_pipeline.hpp` (383: pipeline thuần C++ không Qt, dùng cho test) → `APP/dual_engine_pipeline.hpp` (308: hai engine AI) → `APP/CameraWorker.h` (2073: trung tâm điều phối, có Qt) → `APP/app/adas_main.cpp`, `app/main_qt.cpp`.
- `APP/tests/test_adas_pipeline.cpp`, `tools/cpp_test/test_pipeline.cpp`, `test_barrier.cpp`.

### Đọc trong repo
1. `BCKT` mục 10.2, 10.3.
2. `APP/README_VI.md` mục v5 ("Luồng dữ liệu", "Số đo", "Nối vào CameraWorker.h"), "chế độ lai 30 FPS", "video 50/60 fps phát đúng tốc độ".
3. `APP/CameraWorker.h` từ `run()` (dòng ~313) theo đúng 9 bước mục 3. Đọc 2 giờ, đánh dấu từng bước bằng số.

### Thực hành
- Vẽ sơ đồ 4 luồng (nhân, chu kỳ, cấu trúc trao đổi) trên một trang. Đối chiếu bảng mục 2.
- Chạy app, mở `top -H -p $(pgrep adas_pi4)` xem từng luồng ăn bao nhiêu CPU và cột `P` (nhân) nếu bật.
- Thêm bộ đếm thời gian quanh lane detector trong `run()` bằng `steady_clock`, in ms mỗi 30 khung, build `adas_pi4` x86, chạy, rồi gỡ đi.

### Tự kiểm tra
- Nếu detector chậm gấp đôi, fast path có chậm theo không? Vì sao?
- Khung hiện tại dùng hộp của 0,2 s trước bằng cách nào mà vẫn khớp?
- Vì sao video 60 fps phải bỏ khung thay vì xử lý hết?

---

## Ngày 25 — HUD Qt/QML trên framebuffer

### Mục tiêu hôm nay
- Hiểu QObject, signal/slot, `Q_PROPERTY` và vì sao chỉ luồng chính được sửa giao diện.
- Giải thích `HudState` một lần mỗi khung thay cho 14 `invokeMethod`.
- Sửa được một chi tiết trong `Main.qml`.

### Kiến thức cần đọc

**1. Vòng lặp sự kiện Qt.** Luồng chính chạy `QGuiApplication::exec()`: lấy sự kiện (chuột, timer, signal xếp hàng) từ hàng đợi và xử lý. **Mọi thao tác lên giao diện phải ở luồng chính.** Luồng khác muốn cập nhật phải gửi sự kiện vào hàng đợi (queued connection, `QMetaObject::invokeMethod` với `Qt::QueuedConnection`).

**2. QObject, signal/slot.** `QObject` là lớp gốc có meta-object (phản chiếu). **Signal** là thông báo "có việc xảy ra"; **slot** là hàm nhận. `connect(a, &A::sig, b, &B::slot)`. Khi `a` và `b` ở hai luồng, Qt tự xếp hàng → an toàn luồng.

**3. `Q_PROPERTY` và binding QML.**
```cpp
Q_PROPERTY(int threat READ threat NOTIFY threatChanged)
```
QML viết `color: ctrl.threat == 2 ? "red" : "white"`; khi C++ `emit threatChanged()`, QML tự tính lại. Đây là cầu nối duy nhất giữa C++ và QML trong dự án (`AdasController.h`).

**4. QML.** Ngôn ngữ khai báo: `Item`, `Rectangle`, `Text`, `Image`, `Canvas` (vẽ 2D bằng JS), `anchors` để bố trí, binding `width: parent.width * 0,3`, component tái dùng là file `.qml` riêng (`Telltale.qml`, `SevenSegmentDigit.qml`, `SignIcon.qml`, `PixRect.qml`). `QThread` + `FrameProvider` cấp ảnh overlay.

**5. Vì sao `HudState` một struct mỗi khung.** Qt chỉ cho sửa UI từ luồng chính; mỗi `invokeMethod` từ luồng khác là một sự kiện xếp hàng có cấp phát bộ nhớ. 14 lần gọi riêng lẻ mỗi khung từng tốn CPU và **xé trạng thái**: HUD vẽ tốc độ của khung mới với cảnh báo của khung cũ. Một struct `HudState` (fps, speed, laneStatus, threat, warning, leadDist, sign, speedValue, calibProgress, roadBend...) gửi một lần → nhất quán và rẻ.

**6. Vẽ bằng phần mềm vào framebuffer.** `adas.env`: `QT_QPA_PLATFORM=linuxfb:fb=/dev/fb-lcd:size=480x320`, `QT_QUICK_BACKEND=software`, `QSG_RENDER_LOOP=basic`. Plugin **linuxfb** ghi pixel thẳng vào `/dev/fb-lcd`; backend **software** rasterize QML bằng CPU, không cần OpenGL ES. Lý do ở ngày 2: màn SPI không nối GPU. Không X11/Wayland: một app toàn màn hình không cần trình quản lý cửa sổ, bỏ chúng thì boot nhanh và image nhỏ. Cảm ứng: `QT_QPA_GENERIC_PLUGINS=evdevtouch:/dev/input/touch-lcd`. Cache bytecode QML ở `/var/lib/adas/cache` để boot sau không biên dịch lại (service không có `HOME`, nên phải đặt `XDG_CACHE_HOME`).

**7. `sd_notify`.** `main_qt.cpp` gọi `sd_notify(0, "READY=1")` khi HUD lên và `"WATCHDOG=1"` mỗi giây **khi pipeline khoẻ** (ngày 26).

### Ứng dụng vào dự án
- `APP/app/main_qt.cpp` (209 dòng), `APP/AdasController.h` (297), `APP/FrameProvider.h` (63), `APP/qml/Main.qml` (748) và các component.
- `recipes-core/adas-base-config/files/99-adas-grayscale.conf`: fontconfig cho chữ trên LCD.

### Đọc trong repo
1. `kien_thuc/04_CPP_VA_QT.md` phần Qt.
2. `BCKT` mục 11.1, 11.2.
3. `APP/README_VI.md` mục "HUD không quầng viền".
4. `main_qt.cpp` → `AdasController.h` → `FrameProvider.h` → `Main.qml` (đọc cấu trúc, không cần từng dòng) → `Telltale.qml`.
5. Nguồn ngoài (30 phút): QML Book (qmlbook.github.io), chương "Quick Starter" và "Qt and C++" phần `Q_PROPERTY`.

### Thực hành
Trong `Main.qml`, đổi màu hoặc vị trí một telltale (ví dụ cảnh báo LDW), build `adas_pi4` x86, chạy `run_laptop.sh`, thấy thay đổi, rồi `git diff` để nhớ sửa gì và hoàn lại nếu không muốn giữ. Sau đó liệt kê các trường của `HudState` (dòng ~228 `CameraWorker.h`) và ghi bên cạnh: ai ghi (hàm nào), ai đọc (phần tử QML nào).

### Tự kiểm tra
- Vì sao chỉ luồng chính được sửa UI? Qt bảo vệ bằng cơ chế gì?
- "Xé trạng thái" là gì? `HudState` giải quyết thế nào?
- Nếu cắm màn HDMI thay SPI, biến môi trường nào phải đổi?

---

## Ngày 26 — Web MJPEG và ba lớp an toàn khi chạy

### Mục tiêu hôm nay
- Giải thích MJPEG qua HTTP ở mức socket và vì sao chọn nó thay WebRTC/HLS.
- Kể ba lớp an toàn, mỗi lớp bắt kiểu treo nào, và điểm tinh tế "chỉ nuôi khi pipeline khoẻ".

### Kiến thức cần đọc

**1. TCP socket và HTTP tối giản.** Server: `socket()` → `bind(port 8080)` → `listen()` → vòng lặp `accept()` mỗi client → đọc dòng `GET /stream HTTP/1.1` → ghi phản hồi. HTTP là văn bản: dòng trạng thái, header, dòng trống, thân.

**2. MJPEG = `multipart/x-mixed-replace`.** Phản hồi có header `Content-Type: multipart/x-mixed-replace; boundary=frame`, rồi lặp mãi:
```
--frame
Content-Type: image/jpeg
Content-Length: <n>

<n byte JPEG>
```
Trình duyệt thay ảnh mỗi khi nhận một phần mới → thành video. Mỗi khung mã hoá bằng `cv::imencode(".jpg")`. Mọi trình duyệt xem được bằng thẻ `<img src="/stream">`, không cần JavaScript.

**3. Vì sao không WebRTC/HLS.** HLS trễ vài giây (cắt thành đoạn .ts). WebRTC cần thư viện lớn và mã hoá H.264 (Pi 4 có bộ mã hoá cứng nhưng tích hợp phức tạp). MJPEG: không thư viện, mỗi khung độc lập nên mất gói không hỏng khung sau. Đánh đổi: tốn băng thông 5–10 lần H.264; Wi-Fi nội bộ của Pi dư sức. `MjpegServer.hpp` (1470 dòng) còn nhúng trang dashboard HTML "ADAS AI Studio" trả về ở `/`.

**4. Ba lớp an toàn.**

| Lớp | Cơ chế | Bắt lỗi gì |
|---|---|---|
| systemd watchdog | `Type=notify`, `WatchdogSec=10`: app phải gửi `WATCHDOG=1` trong mỗi 10 s, không thì SIGABRT + restart | App còn sống nhưng **vòng xử lý treo** |
| Restart | `Restart=always`, `RestartSec=2`; `StartLimitBurst=5` trong `StartLimitIntervalSec=120` → `StartLimitAction=reboot` | App chết liên tục: có thể driver/thiết bị hỏng → khởi động lại cả máy thay vì để HUD tối tới lần nổ máy sau |
| Watchdog phần cứng | `10-watchdog.conf`: `RuntimeWatchdogSec=15`, `RebootWatchdogSec=30`; systemd nuôi chip watchdog BCM2835 | **Cả kernel treo** |

Điểm tinh tế: `WATCHDOG=1` chỉ gửi khi **pipeline khoẻ** (`CameraWorker::isHealthy()`: vòng lặp chạy trong 2 s gần nhất và AI còn trả kết quả), không phải khi tiến trình còn chạy. Một luồng UI sống trong khi luồng xử lý chết là kiểu treo phổ biến nhất mà kiểm tra tiến trình không thấy.

**5. Các chi tiết khác trong `adas.service`.** `DefaultDependencies=no` + `After=systemd-udev-trigger.service`: chạy ngay sau udev, không chờ mạng. `Conflicts=getty@tty1.service`: tắt console để không vẽ đè lên LCD. `Nice=-5`: ưu tiên hơn tác vụ nền. `RuntimeDirectory`, `StateDirectory`: thư mục tạm và bền. `adas-splash.service`: hiện ảnh `splash.rgb565` khi boot.

### Ứng dụng vào dự án
- `APP/MjpegServer.hpp`: phần accept, phần ghép khung, phần dashboard.
- `files/adas.service`, `recipes-core/adas-base-config/files/10-watchdog.conf`.
- `main_qt.cpp`: `sd_notify`.

### Đọc trong repo
1. `BCKT` mục 11.3, 11.4.
2. `kien_thuc/07_MANG_VA_TRIEN_KHAI.md` phần web; `KT` mục 5.4, 5.7.
3. `files/adas.service` toàn bộ (có chú thích rất rõ); `MjpegServer.hpp` 150 dòng đầu và hàm ghi khung.

### Thực hành
```bash
# app đang chạy trên laptop
curl -s -N http://localhost:8080/stream | head -c 2000 | strings | head     # thấy boundary và Content-Type
curl -s http://localhost:8080/ | head -30                                   # dashboard HTML
```
Nếu có Pi: `ssh root@192.168.4.1 'systemctl status adas; journalctl -u adas -n 30'`. Rồi trả lời: nếu `kill -STOP` tiến trình app (đóng băng) thì bao lâu sau systemd restart? Lớp nào bắt?

### Tự kiểm tra
- Vì sao MJPEG hợp ở đây dù tốn băng thông?
- Ba lớp an toàn và kiểu treo của mỗi lớp?
- Vì sao nuôi watchdog theo "pipeline khoẻ" thay vì "tiến trình sống"?

---

## Ngày 27 — Embedded Linux trên Pi: boot, systemd, udev, kernel, mạng

### Mục tiêu hôm nay
- Kể chuỗi boot của Pi 4 từ bật nguồn tới `adas.service`.
- Đọc được một luật udev, một unit systemd, một file `.network`, một fragment kernel `.cfg`.

### Kiến thức cần đọc

**1. Chuỗi boot Pi 4.**
```
Bật nguồn → bootloader trong EEPROM → start4.elf (firmware GPU) đọc config.txt
→ nạp kernel8.img + device tree (.dtb) + overlays (dtoverlay=...) + cmdline.txt
→ kernel khởi động, mount rootfs → PID 1 = systemd → targets → adas.service
```
`config.txt` cấu hình phần cứng (overlay màn SPI, SPI bật, camera). `cmdline.txt` là tham số kernel (console, root). Dự án có `rpi-cmdline.bbappend` để chỉnh và `README_VI.md` mục "giảm thời gian boot" + "bootloader EEPROM" (một bước làm tay).

**2. Device tree và overlay.** Device tree mô tả phần cứng không tự dò được (SPI, GPIO, màn). **Overlay** là mảnh cộng thêm: `dtoverlay=piscreen,speed=32000000,rotate=90` nói với kernel có màn ILI9486 trên SPI0 với tốc độ 32 MHz. Không có overlay thì không có `/dev/fb1`.

**3. Kernel config fragment.** Yocto cho phép thêm file `.cfg` chứa các dòng `CONFIG_X=y/m` gộp vào cấu hình kernel. `adas-display.cfg`: `CONFIG_FB_TFT=y`, `CONFIG_FB_TFT_ILI9486=y` (driver staging), `CONFIG_TOUCHSCREEN_ADS7846=y`, `CONFIG_USB_VIDEO_CLASS=y` (camera UVC), `CONFIG_CAN*=m` (dự phòng cho CAN trực tiếp), console framebuffer xoay.

**4. systemd.** Unit `.service` có `[Unit]` (phụ thuộc: `After`, `Wants`, `Conflicts`), `[Service]` (`Type`, `ExecStart`, `Restart`, môi trường), `[Install]` (`WantedBy=multi-user.target` để bật khi boot). Lệnh: `systemctl status/start/stop/restart adas`, `journalctl -u adas -f`, `systemd-analyze blame` (xem cái gì làm boot chậm). Target là nhóm unit: `multi-user.target` ≈ "hệ thống đã lên, không có đồ hoạ".

**5. udev.** Luật trong `/etc/udev/rules.d/90-adas.rules`, dạng:
```
SUBSYSTEM=="graphics", ATTR{name}=="fb_ili9486", SYMLINK+="fb-lcd"
SUBSYSTEM=="video4linux", ATTRS{idVendor}=="046d", ATTRS{idProduct}=="0825", SYMLINK+="adas-cam"
```
Toán tử `==` là so khớp, `+=` là thêm. `udevadm info -a /dev/video0` liệt kê thuộc tính để viết luật; `udevadm trigger` chạy lại luật.

**6. Mạng.** `systemd-networkd` với file `.network`: `20-eth0.network` → `DHCP=yes` (Ethernet nhận IP từ router); `25-wlan0.network` → `Address=192.168.4.1/24`, `DHCPServer=yes`, `PoolOffset=10`, `PoolSize=20` (Pi phát IP cho 20 máy). `hostapd.conf`: SSID **"pi4"**, 2,4 GHz kênh 7. Điện thoại nối Wi-Fi "pi4" rồi mở `http://192.168.4.1:8080`. SSH: `ssh root@192.168.4.1` (bản dev có `debug-tweaks`, root không mật khẩu, phải bỏ ở bản phát hành).

**7. Script trên Pi.** `pi_diag.sh` (chẩn đoán tổng), `pi_net.sh`, `pi_set_mode.sh`, `pi_cpu_profile.sh` (CPU từng luồng), `pi_check_deploy.sh`.

### Ứng dụng vào dự án
- `recipes-kernel/linux/linux-raspberrypi_%.bbappend` + `files/adas-display.cfg`.
- `recipes-bsp/bootfiles/rpi-cmdline.bbappend`.
- `recipes-core/adas-base-config/files/`: `90-adas.rules`, `20-eth0.network`, `25-wlan0.network`, `hostapd.conf`, `10-watchdog.conf`.

### Đọc trong repo
1. `kien_thuc/05_YOCTO_EMBEDDED_LINUX.md` phần Linux; `kien_thuc/07_MANG_VA_TRIEN_KHAI.md`.
2. `KT` mục 5.4 → 5.7, 7.
3. `APP/README_VI.md` mục "giảm thời gian boot" và "Bước làm tay một lần trên Pi".
4. Toàn bộ `recipes-core/adas-base-config/files/` (đều ngắn).
5. `man systemd.service` phần `Type=`, `Restart=`, `WatchdogSec=` (15 phút).

### Thực hành
Trên laptop: `udevadm info -a /dev/video0 | grep -E 'idVendor|idProduct|name' | head`; `systemctl status` một dịch vụ bất kỳ và chỉ ra `[Unit]`/`[Service]` tương ứng. Nếu có Pi: chạy `pi_diag.sh`, `systemd-analyze blame | head`, `ls -l /dev/fb-lcd /dev/adas-cam /dev/input/touch-lcd`.

### Tự kiểm tra
- Chuỗi boot 6 bước?
- Không có `dtoverlay=piscreen` thì mất gì?
- Điện thoại nhận IP từ ai, trong dải nào?

---

## Ngày 28 — Yocto: layer, recipe, image, deploy

### Mục tiêu hôm nay
- Giải thích layer, recipe, `.bbappend`, image, `local.conf`, sstate.
- Đọc `adas-app_1.0.bb` từng dòng và `adas-image.bb` liệt kê gói.
- Hiểu lỗi tiềm ẩn của `-ffast-math`.

### Kiến thức cần đọc

**1. Yocto là gì.** Bộ công cụ **build cả hệ điều hành từ nguồn** cho thiết bị nhúng: bootloader, kernel, thư viện, app, đóng thành một image ghi thẻ SD. **Poky** là bản phân phối tham chiếu; **BitBake** là công cụ thực thi; **OpenEmbedded** là bộ recipe. Mọi thứ được ghim phiên bản nên build lại ra đúng image (`layers.lock` ghim commit của từng layer; `clone_layers.sh` clone chúng).

**2. Vì sao Yocto, không dùng Raspberry Pi OS.**

| Tiêu chí | Raspberry Pi OS | Yocto |
|---|---|---|
| Tái tạo y hệt | gói cập nhật theo thời gian | mọi layer ghim commit |
| Kích thước, dịch vụ nền | desktop, hàng trăm gói | chỉ những gì khai báo trong `adas-image.bb` |
| Boot | chờ mạng, X, nhiều dịch vụ | `adas.service` ngay sau udev |
| Tối ưu biên dịch | gói chung ARMv8 | `-mtune=cortex-a72 -O3` cho cả OpenCV, ONNX Runtime |

Đánh đổi: build lần đầu mất hàng giờ; thêm một gói là viết một recipe.

**3. Layer.** Thư mục `meta-*` chứa recipe, có `conf/layer.conf`. `build/conf/bblayers.conf` liệt kê layer dùng: `poky/meta`, `meta-openembedded`, `meta-raspberrypi` (BSP cho Pi), `meta-qt5`, và **`meta-adas`** (của dự án).

**4. `local.conf`.** `MACHINE = "raspberrypi4-64"` (chọn BSP, kernel, toolchain aarch64), `DEFAULTTUNE = "cortexa72"`, `INIT_MANAGER = "systemd"`, `DISTRO_FEATURES:append = " wifi bluetooth"`, `DISTRO_FEATURES:remove = "x11 wayland vulkan"` (không đồ hoạ cửa sổ), `EXTRA_IMAGE_FEATURES += "debug-tweaks"` (dev).

**5. Recipe `.bb`** — đọc `adas-app_1.0.bb`:
- `SRC_URI = "file://adas-app file://adas.service ..."`: nguồn lấy từ `files/`.
- `S = "${WORKDIR}/adas-app"`: thư mục nguồn sau unpack.
- `inherit cmake_qt5 systemd pkgconfig`: kế thừa lớp (class) biết build CMake với Qt5, cài service.
- `DEPENDS` (cần lúc **build**: qtbase, qtdeclarative, opencv, onnxruntime, gstreamer) vs `RDEPENDS:${PN}` (cần lúc **chạy** trên Pi: adas-base-config, v4l-utils, bluez5, các plugin Qt).
- `TARGET_CXXFLAGS:append = " -march=armv8-a+simd -mtune=cortex-a72 -O3 -ffast-math"`.
- `EXTRA_OECMAKE`: tham số cho CMake (`-DONNXRUNTIME_DIR=...`).
- `do_install:append()`: chép `models/`, `calib/`, `qml/` vào `/opt/adas/`, binary vào `/usr/bin/adas_pi4`, script vào `/usr/libexec/adas/`.
- `SYSTEMD_SERVICE:${PN} = "adas.service adas-splash.service adas-obd-pair.service"` để bật khi boot.
Các **task** của một recipe chạy theo thứ tự: `do_fetch → do_unpack → do_patch → do_configure → do_compile → do_install → do_package`. `bitbake adas-app -c compile -f` ép chạy lại một task.

**6. `.bbappend`.** Sửa recipe của layer khác mà không chép nó: `linux-raspberrypi_%.bbappend` (`%` khớp mọi phiên bản) thêm `SRC_URI += "file://adas-display.cfg"` và `FILESEXTRAPATHS:prepend := "${THISDIR}/files:"`. Tương tự `rpi-cmdline.bbappend`.

**7. Image recipe.** `adas-image.bb`: `IMAGE_INSTALL += "adas-app ..."` liệt kê gói vào rootfs; `IMAGE_FSTYPES` → `.wic.bz2`. `bitbake adas-image` tạo `adas-image-raspberrypi4-64.rootfs.wic.bz2`; `flash_sd.sh` ghi thẻ.

**8. sstate-cache.** Kết quả từng task được băm và cache; build lại chỉ chạy task có đầu vào đổi. Vì vậy build lần 2 nhanh hơn nhiều, và thư mục `sstate-cache/` rất lớn nhưng không nên xoá.

**9. Deploy nhanh.** Không cần build image mỗi lần sửa app: `deploy_to_pi.sh` dừng service → `scp` binary lên `root@192.168.4.1:/usr/bin/adas_pi4` → chép script/splash → bật lại; `deploy_fast.sh` làm nhanh và báo số lần restart. Chỉ dùng khi thư viện (OpenCV, ORT) không đổi.

**10. Lỗi tiềm ẩn của `-ffast-math`.** Cờ này gồm `-ffinite-math-only`: trình dịch được giả định **không bao giờ có NaN/Inf**, và có thể biến `std::isfinite(x)` thành `true`. `lane_detector.hpp` có 2 kiểm tra `std::isfinite` để bắt khớp hỏng (quanh dòng 1038 và 1094). Trên bản Pi, chúng có thể đã bị tối ưu mất; bản laptop không dùng cờ này nên thử trên laptop không phát hiện. Sửa an toàn: thêm `-fno-finite-math-only` sau `-ffast-math` (giữ phần lớn lợi ích tốc độ). Đây là bài tập lớn số 2 của ngày 30.

### Ứng dụng vào dự án
Toàn bộ `sources/meta-adas/` theo thứ tự: `conf/layer.conf` → `recipes-core/images/adas-image.bb` → `recipes-apps/adas-app/adas-app_1.0.bb` → `recipes-ml/onnxruntime/onnxruntime_1.18.1.bb` → `recipes-kernel/linux/` → `recipes-bsp/bootfiles/` → `recipes-core/adas-base-config/`. Script: `setup_laptop_build.sh`, `clone_layers.sh`, `layers.lock`, `flash_sd.sh`, `deploy_to_pi.sh`, `deploy_fast.sh`.

### Đọc trong repo
1. `kien_thuc/05_YOCTO_EMBEDDED_LINUX.md` phần Yocto; `kien_thuc/08_CONG_CU.md`.
2. `BCKT` mục 12.
3. `KT` mục 5.1 → 5.3.
4. Các file ở mục "Ứng dụng" (đều ngắn trừ onnxruntime).
5. Nguồn ngoài (30 phút): Yocto Project Overview and Concepts Manual, mục "Layers", "Recipes", "Shared State Cache".

### Thực hành
- Đọc `adas-image.bb`, lập bảng: gói → phục vụ chức năng nào (ví dụ `bluez5` → OBD Bluetooth; `v4l-utils` → chẩn đoán camera).
- Nếu có Pi: sửa một chuỗi trong app (ví dụ nhãn cảnh báo), build x86 để chắc không lỗi, rồi build aarch64 (`bitbake adas-app`) và `deploy_fast.sh`. Ghi thời gian từng bước.
- Không có Pi: `bitbake -e adas-app | grep ^TARGET_CXXFLAGS=` để thấy cờ cuối cùng (nếu môi trường build đã `source`).

### Tự kiểm tra
- `DEPENDS` khác `RDEPENDS` ở đâu? Cho ví dụ từ recipe.
- `.bbappend` dùng khi nào? `%` nghĩa là gì?
- `-ffast-math` có thể làm hỏng kiểm tra nào, ở đâu, và sửa một dòng ra sao?

---

## Ngày 29 — Tổng hợp: truy ngược mọi con số trên HUD về pixel

### Mục tiêu hôm nay
- Với mỗi thứ hiện trên HUD, kể chuỗi hàm tạo ra nó từ pixel.
- Thuộc bản đồ giới hạn: giới hạn nào do vật lý, do cấu hình, do ngân sách CPU, do lựa chọn thiết kế.
- Trình bày toàn hệ thống 15 phút với một sơ đồ tự vẽ.

### Kiến thức cần đọc: bảng truy ngược

| Trên HUD | Chuỗi tạo ra (ngày học) |
|---|---|
| Hai vạch làn, độ cong đường | ảnh xám → trung vị dọc → mask đỉnh sáng (8) → BEV (9) → sliding window → Tukey IRLS + khớp chung (10) → Kalman `[c0,rate,c1,c2]` (12) → `left/right` làm mượt → vẽ |
| Cảnh báo lệch làn | `c0` hai bên → `margin = |c0| − 0,92` → máy trạng thái sự kiện, debounce 0,25/0,40 (13) |
| Hộp xe + ID | khung → letterbox + ô xa → NanoDet INT8 (16, 17) → giải mã GFL + NMS → box flow kéo 0,2 s (18) → Kalman 8D, ghép IoU → ID |
| Khoảng cách lead | `w_px`, `y_đáy` của track → `z_w`, `z_g` → trộn nghịch đảo phương sai (19) → lọc `[z, ż]` → kẹp 2–120 m |
| LEAD / [TẠT ĐẦU!] | bề rộng xe chồng hành lang (`left_trk/right_trk`), trễ 7/10–3/10, kéo thẳng ngoài 40 m, đổi lead ≥ 3 m/0,3 s; `vx` ≥ 0,7 m/s trong 0,4 s (18) |
| Mức đe doạ 1/2 | `z`, `ż`, "đang chạy", headway (OBD) → bảng ngưỡng 18/10 m, 0,8 s, 6/3,5 m (20) |
| Tốc độ xe | `010D` → `41 0D xx` → km/h (22); hoặc "visual" từ ego-motion |
| Biển + số | dải 640×224 → YOLO11n INT8 → NMS không phân lớp → crop xám 32×32 → `speed_value` → bỏ phiếu theo thời gian, mờ dần (21) → chỉ hiện khi có số |
| Chân trời, tiến độ hiệu chuẩn | điểm tụ RANSAC + trung vị; `y_đáy = v_h + (h/W)·w_px`; giai đoạn B với OBD (6) |
| FPS, "AI healthy" | `m_lastLoopNs`, `onnxAge` (23, 26) |

### Bản đồ giới hạn (phải thuộc)

| Giới hạn | Nguồn gốc | Loại |
|---|---|---|
| Khoảng cách xa nhiễu ±10–40 % | một camera + chồng chềnh ±0,5° | vật lý cảm biến |
| Thang đo phụ thuộc giả định 1,8 m | thang đo không quan sát được | vật lý; sửa bằng hiệu chỉnh OBD (có, chưa chạy thật) |
| FCW chỉ đủ dưới ~75 km/h với vật đứng yên | tầm 60 m + trễ 0,5 s | vật lý của cấu hình |
| Biển đọc được trong 0,7–1,2 s | 640 px chụp biển 0,7 m | cấu hình camera (720p sửa được) |
| Xe mới cần 0,4–0,6 s | detector 4–5 Hz + trễ 0,2 s + xác nhận 2 lần | ngân sách CPU |
| Làn hỏng ở dốc, mất vạch | giả định đường phẳng; không dùng học máy cho làn | lựa chọn thiết kế, chấp nhận |

### Đọc trong repo
1. `BCKT` mục 0 và 13 đọc lại từ đầu. Lần này mọi câu phải thấy quen.
2. Báo cáo khoa học: Google Doc tab "Báo cáo khoa học" hoặc bản LaTeX Overleaf (dự án `datn`), hoặc `~/claude_scratch/report/bao_cao_adas.html`. Đọc chương kết quả và đối chiếu với bảng giới hạn.
3. `pi_bench_models.log`, `pi_bench_models.sh`, `pi_bench_hybrid.sh`: nguồn của các con số ms.

### Thực hành
1. Vẽ **một** sơ đồ toàn hệ thống trên một trang (khối, nhịp, nhân, cấu trúc trao đổi, cảm biến vào, HUD/web ra).
2. Trình bày 15 phút chỉ dùng sơ đồ đó, ghi âm, nghe lại. Chỗ nào ấp úng là chỗ chưa hiểu: quay lại đúng ngày đó.
3. Đi dọc bảng truy ngược, với mỗi hàng mở đúng file và chỉ vào hàm.

### Tự kiểm tra (chọn ngẫu nhiên 5 câu, trả lời không nhìn)
- Vì sao làm việc trên mặt đất thay vì ảnh?
- Vì sao `R` của Kalman làn lấy từ hiệp phương sai khớp, nhân 16?
- Vì sao TLC tắt? Vì sao FCW không dùng TTC từ khoảng cách nhưng nên dùng TTC từ phình to hộp?
- Ô nhìn xa, letterbox, dải 640×224, INT8: mỗi cái mua gì bằng gì?
- Vì sao ghim nhân? Lỗi kế thừa affinity là gì?
- Ba lớp an toàn? Vì sao Yocto?

---

## Ngày 30 — Bài tập lớn và kiểm tra cuối

### Mục tiêu hôm nay
- Làm **một** thay đổi thật vào dự án, kiểm chứng được, theo đúng "Thứ tự đề xuất" ở `BCKT` 13.2.
- Qua bài kiểm tra 20 câu.

### Chọn một bài tập lớn (xếp theo độ khó tăng dần)

**Bài 1 (≈1 giờ): `-fno-finite-math-only`.** Thêm vào `TARGET_CXXFLAGS:append` trong `adas-app_1.0.bb` sau `-ffast-math`. Kiểm chứng: viết một hàm nhỏ trả `std::isfinite(x)` với `x = 0.0/0.0`, biên dịch bằng `aarch64-poky-linux-g++` (hoặc `g++` trên laptop) với `-O3 -ffast-math` rồi với `-O3 -ffast-math -fno-finite-math-only`, so sánh kết quả. Nếu có Pi: `bitbake adas-app` + `deploy_fast.sh`, đo FPS không giảm.

**Bài 2 (≈3 giờ): TTC từ tốc độ phình to của hộp** (ngày 20, mục 5). Trong `box_flow.hpp` lấy tỷ lệ co giãn `s_k/s_{k−1}` mỗi lần kéo hộp; trong `vehicle_tracker.hpp` tích luỹ `log s` bằng bộ lọc `[log s, d(log s)/dt]` tương tự `[z, ż]`; `TTC = 1 / (d log s / dt)` khi dương; thêm luật mức 1 khi `TTC < 2,7 s` và mức 2 khi `TTC < 1,5 s`, chỉ khi track đủ 0,8 s. In TTC ra dashboard, chạy trên `test_chuan.mp4` và một clip cao tốc, kiểm tra TTC giảm đều khi lead tiến gần và không nhảy loạn khi lead ổn định. Giữ nguyên ngưỡng 10/18 m.

**Bài 3 (≈3 giờ, nếu tsr21 đã train xong): cập nhật `kSignTable`.** Export ONNX `imgsz=(224,640)` opset 12 → `tools/quant_int8.py` → đặt `models/tsr_640x224_int8.onnx` → thêm 4 lớp mới + `other` vào `kSignTable` trong `traffic_sign_engine.hpp` theo đúng chỉ số của `train21.py` → icon trong `SignIcon.qml` → chạy `videos_bien/`, so với tsr17 bằng `pi_test_tsr.sh` hoặc đếm tay. Chỉ deploy lên Pi khi đã so xong.

**Bài 4 (≈4 giờ, cần Pi + camera): chụp 720p, cắt biển từ ảnh gốc** (ngày 21, mục 8). Đổi pipeline GStreamer sang 1280×720 MJPEG, giữ nhánh 640 cho làn/xe, cắt dải biển từ 720p. Đo trên Pi: thời gian giải mã JPEG mỗi khung, FPS fast path, khoảng cách bắt đầu đọc được số (bằng `pi_sign_demo.sh`).

Dù chọn bài nào: trước khi sửa, ghi dự đoán kết quả; sau khi sửa, ghi kết quả đo; viết 10 dòng vào `TONG_KET_CONG_VIEC.md`.

### Kiểm tra cuối: 20 câu (trả lời bằng lời, không mở tài liệu)
1. Ba hệ quả của ngân sách tính toán và một quyết định đi theo mỗi hệ quả.
2. Suy ra `z = f·h/Δv` và `|dz| = z²/(f·h)·|dΔv|`.
3. Vì sao thang đo không quan sát được; ba nguồn; nguồn nào tốt nhất.
4. Vì sao `f` triệt tiêu trong hiệu chuẩn nguồn B.
5. Hai điều kiện của mask đỉnh sáng và lỗi lan can.
6. Vì sao BEV; BEV hỏng ở đâu.
7. Tukey vs Huber vs RANSAC: dùng cái nào khi nào trong dự án.
8. Trạng thái Kalman làn, `R` từ đâu, vì sao ×16, vì sao hai bộ làn.
9. Máy trạng thái LDW và ba luật chặn báo sai.
10. Vì sao TLC tắt.
11. NanoDet: tensor vào/ra, ba lỗi đầu vào.
12. Ô nhìn xa mua gì bằng gì.
13. INT8 tĩnh, theo kênh, QDQ, hiệu chỉnh dashcam: mỗi cái vì sao.
14. Vòng đời track đếm theo gì, vì sao; box flow sửa gì.
15. Hai phép đo khoảng cách, trộn thế nào, hai trường hợp đặc biệt.
16. 75 km/h đến từ đâu; `TTC = s/ṡ` và ba thứ nó không cần.
17. Vì sao hai mạng cho biển; phiếu theo thời gian; đòn bẩy 720p.
18. Chuỗi AT của ELM327 và parse `41 0D 3C`.
19. Bốn luồng, nhân, chu kỳ; lỗi kế thừa affinity; hàng đợi 2 ô.
20. Ba lớp an toàn; vì sao Yocto; `-ffast-math` hỏng gì.

**Dấu hiệu đã hiểu hết dự án**: trả lời được "vì sao làm thế này mà không làm thế kia" cho mọi quyết định trong `BCKT` mà không mở tài liệu; nêu được giới hạn vật lý của từng chức năng và nguồn gốc của nó; sửa được một thuật toán, build, deploy và đo lại được tác động.

---

## Phụ lục A — Nguồn học nền ngoài repo (chỉ phần được chỉ)

| Chủ đề | Nguồn | Ngày dùng |
|---|---|---|
| Hình học camera | Hartley & Zisserman, *Multiple View Geometry*, chương "Camera models"; hoặc CS231A Stanford phần pinhole | 4–5 |
| OpenCV | docs.opencv.org Python tutorials: image gradients, perspective transform, optical flow, template matching | 3, 9, 18, 21 |
| Ước lượng bền vững | Wikipedia "Robust regression", "Iteratively reweighted least squares", "RANSAC" | 6, 10 |
| Kalman | rlabbe, *Kalman and Bayesian Filters in Python* (GitHub), chương 4–6, 8 | 11–12 |
| CNN, detection | CS231n lecture CNN và detection; bài báo NanoDet-Plus, GFL; tài liệu Ultralytics | 15–16 |
| ONNX Runtime | onnxruntime.ai: C++ API, Quantization | 17 |
| C++ đa luồng | Anthony Williams, *C++ Concurrency in Action*, chương 2–4 | 23 |
| Qt/QML | QML Book (qmlbook.github.io): Quick Starter, Qt and C++ | 25 |
| systemd, udev | `man systemd.service`, `man systemd.unit`, `man udev` | 26–27 |
| Yocto | Yocto Project Overview and Concepts Manual; README của meta-raspberrypi | 28 |
| OBD-II / ELM327 | Datasheet ELM327 (Elm Electronics) mục AT commands; Wikipedia "OBD-II PIDs" | 22 |

## Phụ lục B — Thư mục bài thực hành

Mọi script Python/C++ của lộ trình đặt ở `~/claude_scratch/hoc/` (tên `ngayNN.py`). Không đặt trong `/tmp` vì mất khi reboot. Trang A4 mỗi tuần đặt cùng chỗ (`tuan1.md` … `tuan4.md`).

## Phụ lục C — Nếu chậm tiến độ

- Thiếu 1–2 ngày: bỏ phần "Nguồn ngoài", chỉ đọc "Kiến thức cần đọc" trong file này.
- Thiếu một tuần: gộp ngày 25 + 26 (Qt + web) và 27 + 28 (Linux + Yocto) thành hai ngày, bỏ bài tập lớn 3–4.
- Không có Pi: mọi thực hành đều có bản laptop trừ ngày 27–28 phần deploy; thay bằng đọc script `pi_*.sh` và `deploy_*.sh` để hiểu từng lệnh.
