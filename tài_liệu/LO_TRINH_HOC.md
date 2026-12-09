# Lộ trình học để hiểu hết dự án ADAS

Cập nhật 27/11/2026. Lộ trình này sắp theo **thứ tự phụ thuộc kiến thức**: giai đoạn sau dùng khái niệm của giai đoạn trước. Mỗi giai đoạn gồm bốn phần:

1. **Kiến thức nền** cần học (nguồn ngoài, chỉ mức đủ dùng).
2. **Đọc trong repo**: trang `kien_thuc/` (cái gì) → mục trong `BAN_CHAT_KY_THUAT.md` (vì sao) → file mã nguồn (làm thế nào).
3. **Thực hành**: chạy hoặc sửa một thứ nhỏ để kiểm chứng.
4. **Tự kiểm tra**: trả lời được bằng lời của mình thì mới qua giai đoạn tiếp.

Đường dẫn viết tắt: `APP/` = `sources/meta-adas/recipes-apps/adas-app/files/adas-app/`.

**Thời lượng**: khoảng 11–13 tuần nếu học 1,5–2 giờ mỗi ngày. Người đã biết C++ và Python có thể rút giai đoạn 6 còn vài ngày.

| Giai đoạn | Chủ đề | Thời gian | Kết quả |
|---|---|---|---|
| 0 | Tổng quan và phần cứng | 2–3 ngày | Vẽ lại được sơ đồ hệ thống, chạy app trên laptop |
| 1 | Hình học một camera | 1 tuần | Tính tay khoảng cách từ pixel, hiểu vì sao sai số tăng theo z² |
| 2 | Thị giác cổ điển và vạch làn, LDW | 2 tuần | Đọc hiểu `lane_detector.hpp`, giải thích logic cảnh báo lệch làn |
| 3 | Mạng nơ-ron suy luận trên Pi | 2 tuần | Chạy ONNX bằng Python, lượng tử hoá INT8, hiểu letterbox |
| 4 | Theo vết, khoảng cách, FCW | 1 tuần | Giải thích Kalman 8 chiều, trộn hai phép đo, TTC |
| 5 | Hiệu chuẩn, ego-motion, OBD | 1 tuần | Hiểu thang đo lấy từ đâu, đọc được giao thức ELM327 |
| 6 | C++ thời gian thực đa luồng | 1–2 tuần | Đọc hiểu `CameraWorker.h`, giải thích kiến trúc nhiều nhịp |
| 7 | HUD Qt/QML và web | 1 tuần | Sửa được giao diện, hiểu MJPEG |
| 8 | Embedded Linux và Yocto | 1–2 tuần | Build lại image, deploy lên Pi, hiểu từng recipe |
| 9 | Tổng hợp và đánh giá | 1 tuần | Trình bày toàn hệ thống trong 15 phút không nhìn tài liệu |

---

## Cách học áp dụng cho mọi giai đoạn

- Đọc trang `kien_thuc/` trước, rồi mục tương ứng trong `BAN_CHAT_KY_THUAT.md`, cuối cùng mới mở code. Mở code trước sẽ chìm trong chi tiết.
- Khi đọc code, mở `KIEN_THUC_ADAS.md` ở cửa sổ bên cạnh để đối chiếu con số.
- Mỗi giai đoạn viết **một trang A4** bằng lời của mình, không chép. Không viết ra được là chưa hiểu.
- Đừng học hết lý thuyết của một lĩnh vực. Chỉ học đúng phần dự án dùng. Ví dụ Kalman chỉ cần hiểu dự đoán và cập nhật, không cần chứng minh tối ưu.
- Gặp từ lạ: tra "Từ điển siêu ngắn" cuối `kien_thuc/00_MUC_LUC.md`.

---

## Giai đoạn 0 — Tổng quan và phần cứng (2–3 ngày)

**Kiến thức nền**
- ADAS là gì, ba chức năng LDW, FCW, TSR.
- Raspberry Pi 4: CPU 4 nhân Cortex-A72, không NPU, các cổng USB, SPI, Bluetooth.
- Camera USB, màn LCD SPI 3.5 inch, bộ đọc OBD-II ELM327 là gì.

**Đọc trong repo**
- `kien_thuc/00_MUC_LUC.md` và `kien_thuc/06_PHAN_CUNG.md`.
- Phần "Bản đồ tổng quan" đầu `KIEN_THUC_ADAS.md` (sơ đồ mermaid).
- `BAN_CHAT_KY_THUAT.md` mục 0 "Ràng buộc gốc". Đây là mục quan trọng nhất của cả tài liệu, đọc kỹ.
- `TONG_KET_CONG_VIEC.md` để biết lịch sử dự án.
- Lưu ý: `ADAS_PROJECT_SUMMARY.md` và `BAO_CAO_DU_AN.md` là bản cũ, còn nói về YOLOPv2. App hiện tại **không dùng** YOLOPv2. Đọc để biết lịch sử, không lấy làm chuẩn.

**Thực hành**
- Chạy `run_laptop.sh` với `test_chuan.mp4` để thấy HUD và cảnh báo trên laptop.
- Mở `http://localhost:8080` xem dashboard web.

**Tự kiểm tra**
- Vẽ lại sơ đồ: camera → đâu → đâu → HUD và web, không nhìn tài liệu.
- Vì sao Pi 4 không thể chạy mọi thứ ở mọi khung hình? Ba hệ quả của việc đó là gì?

---

## Giai đoạn 1 — Hình học một camera (1 tuần)

Nền móng của mọi con số "mét" trong dự án. Không hiểu phần này thì LDW, FCW, hiệu chuẩn đều mơ hồ.

**Kiến thức nền**
- Mô hình lỗ kim (pinhole): tiêu cự `f` tính bằng pixel, tâm ảnh `c_x`, `c_y`.
- Góc nhìn ngang (FOV) và công thức `f = (W/2) / tan(FOV/2)`.
- Đường chân trời, điểm tụ (vanishing point), độ chúc (pitch).
- Giả định mặt đường phẳng: `z = f·h / (v − v_h)`.
- Đạo hàm cơ bản để hiểu lan truyền sai số.

**Đọc trong repo**
- `kien_thuc/02_THI_GIAC_MAY_TINH.md` phần đo khoảng cách.
- `BAN_CHAT_KY_THUAT.md` mục 1 (1.1 → 1.3), đặc biệt bảng sai số và mục 1.3 "thang đo không quan sát được".
- `APP/road_geometry.hpp` (186 dòng, đọc hết).
- `APP/calib/video_default.json`, `APP/calib/picam.json`, `test_chuan.mp4.calib.json`: xem các tham số hiệu chuẩn là gì.

**Thực hành**
- Lấy `f·h = 617`, tính tay khoảng cách cho Δv = 10, 20, 40, 60 px rồi so với bảng trong mục 1.2.
- Đổi `camera_height` trong file calib lên 1,6 m, chạy lại app, quan sát khoảng cách xe phía trước thay đổi bao nhiêu phần trăm. Giải thích vì sao.

**Tự kiểm tra**
- Vì sao một camera phải giả định đường phẳng mới đo được khoảng cách?
- Vì sao LDW chính xác hơn FCW một cách tự nhiên?
- Ba nguồn cho "kích thước thật" trong dự án là gì?

---

## Giai đoạn 2 — Thị giác cổ điển, vạch làn và LDW (2 tuần)

**Kiến thức nền**
- Ảnh số: ma trận pixel, ảnh xám, ROI.
- Gradient, Sobel, ngưỡng hoá, phép toán hình thái học (morphology).
- Biến đổi phối cảnh (homography) và ảnh nhìn từ trên xuống (BEV / IPM).
- Khớp đường cong: bình phương tối thiểu, RANSAC, đa thức bậc 2.
- Bộ lọc Kalman mức cơ bản: trạng thái, dự đoán, cập nhật, nhiễu đo.
- OpenCV: `cv::Mat`, `warpPerspective`, `Sobel`, `threshold`, `fitLine`.

**Đọc trong repo**
- `kien_thuc/02_THI_GIAC_MAY_TINH.md` và `kien_thuc/03_THUAT_TOAN_ADAS.md` phần LDW.
- `BAN_CHAT_KY_THUAT.md` mục 2 (2.1 → 2.7) và mục 3 (3.1 → 3.3).
- `APP/README_VI.md`: các mục v3.1, v4, "Sửa lỗi nhận nhầm chân lan can", "tinh chỉnh theo video WEBVISION S8".
- Code theo thứ tự: `APP/bev_transformer.hpp` (110 dòng) → `APP/lane_detector.hpp` (1137 dòng, đọc theo hàm, mỗi ngày 2–3 hàm) → `APP/tools/cpp_test/test_lane.cpp`.
- `APP/tools/cpp_test/lane_detector_v3.hpp` là bản cũ, dùng để so sánh xem bản mới sửa gì.

**Thực hành**
- Build và chạy `test_lane` trên laptop với vài video trong `videos_bien/`, xem ảnh BEV và vạch tìm được.
- Thay ngưỡng gradient trong `lane_detector.hpp`, chạy lại, ghi lại tác động lên số khung mất vạch.
- Lấy một khung, dùng Python + OpenCV tự tái tạo BEV bằng 4 điểm nguồn và đích.

**Tự kiểm tra**
- Vì sao làm việc trên mặt đất (mét) thay vì trên ảnh (pixel)?
- Trạng thái Kalman của vạch làn gồm gì, vì sao nhiễu đo lấy từ hiệp phương sai của phép khớp?
- Vì sao cảnh báo lệch làn theo sự kiện, không theo trạng thái? Vì sao TLC bị tắt?
- Tách "làn để hiển thị" và "làn để tính" nhằm giải quyết gì?

---

## Giai đoạn 3 — Mạng nơ-ron suy luận trên Pi (2 tuần)

**Kiến thức nền**
- Mạng tích chập (CNN): convolution, stride, feature map, backbone và head.
- Phát hiện vật thể: bounding box, score, lớp, NMS, IoU.
- Anchor-free detector: NanoDet-Plus (dựa trên GFL) và YOLO11. Chỉ cần hiểu đầu ra có dạng gì và decode thế nào.
- Tiền xử lý: BGR/RGB, mean/std, letterbox so với kéo giãn.
- ONNX là gì, ONNX Runtime API trong C++ và Python (`Ort::Session`, `Run`).
- Lượng tử hoá INT8 tĩnh: QDQ, theo kênh, tập ảnh hiệu chuẩn. Vì sao INT8 nhanh trên Cortex-A72.
- Training cơ bản với Ultralytics (chỉ để hiểu quy trình tạo `tsr_640x224.onnx`), dataset YOLO format, tăng cường dữ liệu và dữ liệu tổng hợp.

**Đọc trong repo**
- `kien_thuc/01_AI_DEEP_LEARNING.md`.
- `KIEN_THUC_ADAS.md` mục 1 (bảng model, chi tiết nanodet_engine, bảng đo trên Pi).
- `BAN_CHAT_KY_THUAT.md` mục 4 (4.1 → 4.5) và mục 8 (8.1 → 8.5).
- `APP/README_VI.md`: mục "Nhận diện biển báo (TSR)", "lượng tử hoá INT8", "đọc số trên biển giới hạn tốc độ", "biển giới hạn chiều cao bị đọc thành biển tốc độ".
- Code: `APP/nanodet_engine.hpp` (381) → `APP/traffic_sign_engine.hpp` (683) → `APP/tools/quant_int8.py` (69) → `APP/tools/speed_sign_synth.py`, `APP/tools/train_speed_value.py`, `APP/tools/eval_speed_value.py`.
- Ghi chú tsr21 đang huấn luyện: `~/tsr_train/train21.py`, dữ liệu `~/claude_scratch/datasets/tsr21s`.

**Thực hành**
- Dùng Python `onnxruntime` nạp `nanodet-plus-m_320.onnx`, in tên và kích thước tensor vào/ra, chạy một khung, tự viết decode + NMS, so kết quả với app.
- Chạy `quant_int8.py` trên model FP32, đo thời gian FP32 và INT8 trên laptop với 1 và 4 luồng.
- Cố ý đổi BGR thành RGB trước khi đưa vào NanoDet, xem detector nhầm gì. Đây là một trong ba lỗi "đúng mô hình, sai đầu vào" trong mục 4.2.

**Tự kiểm tra**
- Vì sao chọn NanoDet-Plus mà không chọn YOLO lớn hơn? Vì sao bỏ YOLOPv2 và TwinLiteNet?
- Ô nhìn xa đặt vào vùng đệm letterbox mua thêm pixel ở 60 m bằng cách nào?
- Vì sao biển báo dùng dải 640×224 ở độ phân giải gốc, và vì sao phải tách detector với bộ đọc số?
- Bỏ phiếu theo track giải quyết gì? "Bản chất thật là thiếu pixel" nghĩa là gì?

---

## Giai đoạn 4 — Theo vết, khoảng cách và FCW (1 tuần)

**Kiến thức nền**
- Bộ lọc Kalman đầy đủ hơn: trạng thái 8 chiều, ma trận chuyển trạng thái theo dt, nhiễu quá trình và nhiễu đo.
- Ghép detection với track: IoU, bài toán gán (greedy hoặc Hungarian), vòng đời track (tentative, confirmed, lost).
- SORT và vì sao không dùng DeepSORT.
- Optical flow Lucas-Kanade (`cv::calcOpticalFlowPyrLK`) để bù trễ.
- Trộn hai ước lượng theo nghịch đảo phương sai.
- TTC: định nghĩa, hồi quy tuyến tính trên chuỗi khoảng cách, TTC từ tốc độ phình to của hộp.

**Đọc trong repo**
- `kien_thuc/03_THUAT_TOAN_ADAS.md` phần FCW.
- `BAN_CHAT_KY_THUAT.md` mục 5 (5.1 → 5.5), 6 (6.1, 6.2), 7 (7.1 → 7.4). Mục 7.3 và 7.4 nói về trần vật lý và hướng sửa, rất đáng đọc.
- `APP/README_VI.md` mục v3.2 "Sửa thuật toán chọn xe phía trước".
- Code: `APP/detection_filter.hpp` (65) → `APP/box_flow.hpp` (115) → `APP/vehicle_tracker.hpp` (577) → `APP/fast_vehicle_detector.hpp` (233, bản thuần CV khi `ADAS_CV_ONLY=1`) → `APP/tools/cpp_test/test_flow.cpp`.

**Thực hành**
- Chạy app với `ADAS_CV_ONLY=1` và so với bản NanoDet trên cùng video. Ghi lại khi nào bản CV thuần hỏng.
- Tắt bù trễ optical flow (tìm cờ trong `vehicle_tracker.hpp` hoặc `adas_pipeline.hpp`), quan sát hộp trễ bao nhiêu khung so với xe.
- Tự tính TTC từ hai khoảng cách đo cách nhau 0,5 s và so với giá trị app in ra.

**Tự kiểm tra**
- Vì sao vòng đời track đếm theo lần chạy detector, không theo giây?
- Hai phép đo khoảng cách độc lập là gì, trộn thế nào, phép nào đáng tin ở xa?
- Vì sao ngưỡng khoảng cách cố định chỉ là cảnh báo "gần quá", không phải cảnh báo va chạm?

---

## Giai đoạn 5 — Hiệu chuẩn, ego-motion và OBD (1 tuần)

**Kiến thức nền**
- Thang đo (scale) và vì sao camera đơn không quan sát được nó (ôn mục 1.3).
- Ước lượng đường chân trời tự động từ điểm tụ của vạch làn.
- Ego-motion: ước lượng chuyển động của chính xe từ optical flow trên mặt đường.
- OBD-II: PID, khung CAN, bộ chuyển ELM327, tập lệnh AT, PID `010D` (tốc độ xe).
- Bluetooth serial trên Linux: `rfcomm`, `bluetoothctl`, pairing.

**Đọc trong repo**
- `BAN_CHAT_KY_THUAT.md` mục 1.3 (ôn lại) và mục 9.
- `APP/README_VI.md` mục v3.3 "Tự hiệu chuẩn khi chạy trên 30 km/h", "tốc độ xe từ ELM327", "ELM327 Bluetooth".
- Code: `APP/auto_calibrator.hpp` (239) → `APP/calibration_manager.hpp` (806) → `APP/ego_motion.hpp` (370) → `APP/obd_reader.hpp` (409) → `APP/tools/fake_elm.py` (39).
- Script Pi: `pi_obd_pair.sh`, `pi_fix_videocalib.sh`, và `APP/../adas-obd-pair.sh`, `adas-obd-pair.service`.

**Thực hành**
- Chạy `fake_elm.py` giả lập ELM327, nối app vào, xem tốc độ hiện trên HUD.
- Chạy `test_calib` và `test_ego` trong `APP/tools/cpp_test/`, đọc file `auto_calib.json` sinh ra.
- Theo dõi một chuỗi lệnh AT và phản hồi thật trong code `obd_reader.hpp`, viết ra ý nghĩa từng dòng.

**Tự kiểm tra**
- Tốc độ từ OBD được dùng để hiệu chỉnh cái gì trong hình học? Vì sao chỉ hiệu chuẩn trên 30 km/h?
- Nếu không có OBD, app lấy thang đo từ đâu và độ tin bao nhiêu?

---

## Giai đoạn 6 — C++ thời gian thực đa luồng (1–2 tuần)

Đây là phần "chất keo" nối mọi khối. Khó nhất về mã nguồn, dễ nhất về lý thuyết.

**Kiến thức nền**
- C++17: class, template cơ bản, `std::vector`, `std::optional`, RAII, `std::chrono`.
- Đa luồng: `std::thread`, `std::mutex`, `std::atomic`, `condition_variable`, hàng đợi một ô (single-slot), tránh cấp phát heap trong vòng lặp.
- Ghim luồng vào nhân (`sched_setaffinity`, `pthread_setaffinity_np`) và vì sao.
- Kiến trúc nhiều nhịp (multi-rate): fast path mỗi khung, detector thưa, kết quả trễ được kéo về khung hiện tại.
- CMake: target, `find_package(OpenCV)`, link ONNX Runtime và Qt.
- Cờ biên dịch `-O3 -ffast-math` và tác dụng phụ với `std::isfinite` (xem mục 12.2).

**Đọc trong repo**
- `kien_thuc/04_CPP_VA_QT.md` phần C++.
- `BAN_CHAT_KY_THUAT.md` mục 10 (10.1 → 10.3).
- `APP/README_VI.md` mục v5 "Decoupled Multi-rate Pipeline", "Luồng dữ liệu", "Heap trong vòng lặp", "chế độ lai 30 FPS", "video 50/60 fps phát đúng tốc độ".
- Code: `APP/adas_types.hpp` (13) → `APP/adas_pipeline.hpp` (383) → `APP/dual_engine_pipeline.hpp` (308) → `APP/CameraWorker.h` (2073, trung tâm điều phối, đọc theo luồng dữ liệu: nhận khung → fast path → gửi detector → nhận kết quả → đóng gói HudState) → `APP/CMakeLists.txt` → `APP/app/adas_main.cpp`.
- `APP/tests/test_adas_pipeline.cpp`, `APP/tools/cpp_test/test_pipeline.cpp`, `test_barrier.cpp`.

**Thực hành**
- Vẽ sơ đồ luồng: mỗi thread chạy trên nhân nào, trao đổi dữ liệu qua cấu trúc nào, chu kỳ bao nhiêu ms. Đối chiếu với bảng trong `KIEN_THUC_ADAS.md`.
- Chạy `pi_cpu_profile.sh` trên Pi (hoặc `top -H` trên laptop) để thấy từng luồng ăn bao nhiêu CPU.
- Thêm một bộ đếm thời gian cho một khối (ví dụ lane detector), in ra ms mỗi khung, rồi gỡ đi.

**Tự kiểm tra**
- Vì sao ghim nhân thay vì để hệ điều hành tự chia?
- Khung hiện tại dùng kết quả detector của 0,2 s trước bằng cách nào mà hộp vẫn khớp xe?
- Nếu detector bị chậm gấp đôi, fast path có bị chậm theo không? Vì sao?

---

## Giai đoạn 7 — HUD Qt/QML và web (1 tuần)

**Kiến thức nền**
- Qt: `QObject`, signals/slots, `Q_PROPERTY`, mô hình luồng của Qt (worker thread gửi tín hiệu về luồng GUI).
- QML: Item, Rectangle, binding, Canvas, component tái dùng.
- Framebuffer Linux (`/dev/fb*`), plugin `linuxfb`, vì sao không dùng GPU cho màn SPI.
- HTTP cơ bản, `multipart/x-mixed-replace` (MJPEG), socket TCP.

**Đọc trong repo**
- `kien_thuc/04_CPP_VA_QT.md` phần Qt và `kien_thuc/07_MANG_VA_TRIEN_KHAI.md` phần web.
- `BAN_CHAT_KY_THUAT.md` mục 11 (11.1 → 11.4).
- `APP/README_VI.md` mục "HUD không quầng viền", "dashboard mới".
- Code: `APP/app/main_qt.cpp` (209) → `APP/AdasController.h` (297) → `APP/FrameProvider.h` (63) → `APP/qml/Main.qml` (748) và các component `Telltale.qml`, `SignIcon.qml`, `SevenSegmentDigit.qml`, `SegmentDisplay.qml`, `PixRect.qml` → `APP/MjpegServer.hpp` (1470, đọc phần nhận kết nối, phần ghép khung JPEG, phần dashboard HTML) → `APP/tools/adas_lab.py`.
- Cấu hình liên quan: `recipes-core/adas-base-config/files/99-adas-grayscale.conf`, `pi_web_smooth.sh`.

**Thực hành**
- Đổi màu hoặc vị trí một telltale trong `Main.qml`, chạy lại trên laptop.
- Dùng `curl` tải một khung từ cổng 8080 và mở bằng trình xem ảnh.
- Giải thích `HudState` chứa những trường gì và ai ghi, ai đọc.

**Tự kiểm tra**
- Vì sao gửi `HudState` một lần mỗi khung thay vì nhiều tín hiệu nhỏ?
- Vì sao dùng MJPEG tự viết thay cho WebRTC hay HLS?
- Ba lớp an toàn khi chạy là gì?

---

## Giai đoạn 8 — Embedded Linux và Yocto (1–2 tuần)

**Kiến thức nền**
- Quá trình khởi động Pi: bootloader EEPROM → `config.txt`, `cmdline.txt` → kernel + device tree → systemd.
- systemd: unit, `WantedBy`, `Restart=`, watchdog. udev rules.
- Kernel: config fragment (`.cfg`), device tree overlay cho màn SPI, V4L2 cho camera USB.
- Mạng: `systemd-networkd`, `hostapd` phát Wi-Fi, SSH.
- Yocto: layer, recipe `.bb`, `.bbappend`, `conf/layer.conf`, `local.conf`, image recipe, `sstate-cache`, `wic`, `bitbake`.
- Flash thẻ SD, `rsync` deploy nhanh.

**Đọc trong repo**
- `kien_thuc/05_YOCTO_EMBEDDED_LINUX.md`, `kien_thuc/07_MANG_VA_TRIEN_KHAI.md`, `kien_thuc/08_CONG_CU.md`.
- `BAN_CHAT_KY_THUAT.md` mục 12 (12.1, 12.2).
- `APP/README_VI.md` mục "giảm thời gian boot", "Bước làm tay một lần trên Pi (bootloader EEPROM)".
- Toàn bộ layer `sources/meta-adas/` (đều là file ngắn), theo thứ tự: `conf/layer.conf` → `recipes-core/images/adas-image.bb` → `recipes-apps/adas-app/adas-app_1.0.bb` và `files/adas.service`, `adas-launch.sh`, `adas.env`, `adas-splash.service` → `recipes-ml/onnxruntime/onnxruntime_1.18.1.bb` → `recipes-kernel/linux/linux-raspberrypi_%.bbappend` + `files/adas-display.cfg` → `recipes-bsp/bootfiles/rpi-cmdline.bbappend` → `recipes-core/adas-base-config/` (network, hostapd, watchdog, udev, grayscale).
- Script: `setup_laptop_build.sh`, `clone_layers.sh`, `layers.lock`, `flash_sd.sh`, `deploy_to_pi.sh`, `deploy_fast.sh`, các `pi_*.sh`.

**Thực hành**
- Đọc `adas-image.bb` và liệt kê từng gói được cài, mỗi gói phục vụ chức năng nào.
- Chạy `deploy_fast.sh` để đẩy một bản app sửa nhỏ lên Pi, không build lại image.
- Nếu còn thời gian: `bitbake adas-image` một lần với sstate sẵn, rồi `flash_sd.sh`.
- Trên Pi: `systemctl status adas`, `journalctl -u adas`, `pi_diag.sh`.

**Tự kiểm tra**
- Vì sao dùng Yocto thay cho Raspberry Pi OS?
- Khi app crash, cái gì khởi động lại nó? Khi cả hệ treo, cái gì khởi động lại Pi?
- `-ffast-math` trong recipe có thể làm hỏng kiểm tra `std::isfinite` ở đâu?

---

## Giai đoạn 9 — Tổng hợp và đánh giá (1 tuần)

**Đọc trong repo**
- `BAN_CHAT_KY_THUAT.md` mục 0 và 13 đọc lại từ đầu. Lần này mọi câu phải thấy quen.
- Báo cáo khoa học (Google Doc tab "Báo cáo khoa học", bản LaTeX trên Overleaf) và `~/claude_scratch/report/bao_cao_adas.html`.
- Log đo: `pi_bench_models.log`, script `pi_bench_models.sh`, `pi_bench_hybrid.sh`.

**Thực hành**
- Trình bày toàn hệ thống trong 15 phút, chỉ dùng một sơ đồ tự vẽ. Ghi âm lại và nghe.
- Với mỗi con số hiện trên HUD (khoảng cách, tốc độ, biển, cảnh báo), truy ngược được đến pixel và hàm tạo ra nó.
- Chọn một việc trong "Thứ tự đề xuất" ở mục 13.2 làm bài tập lớn:
  - TTC từ tốc độ phình to của hộp (dùng `box_flow.hpp` sẵn có).
  - Thêm `-fno-finite-math-only` vào `adas-app_1.0.bb` và kiểm chứng.
  - Đánh giá PicoDet-S 416 trên Pi so với NanoDet.
  - Hoàn tất tsr21 và cập nhật `kSignTable` trong `traffic_sign_engine.hpp`.
  - Hiệu chuẩn thang đo OBD trên đường thật.

**Dấu hiệu đã hiểu hết dự án**
- Trả lời được "vì sao làm thế này mà không làm thế kia" cho mọi quyết định trong `BAN_CHAT_KY_THUAT.md` mà không mở tài liệu.
- Nêu được giới hạn vật lý của từng chức năng và nguồn gốc giới hạn đó.
- Sửa được một thuật toán, build, deploy lên Pi và đo lại được tác động.

---

## Nguồn học nền gợi ý (ngoài repo)

| Chủ đề | Nguồn |
|---|---|
| Hình học camera | Chương "Camera models" trong *Multiple View Geometry* (Hartley & Zisserman) hoặc bài giảng CS231A Stanford phần pinhole |
| OpenCV, thị giác cổ điển | OpenCV Python Tutorials (docs.opencv.org), chọn các mục: image gradients, Hough lines, perspective transform, optical flow |
| Kalman filter | "Kalman and Bayesian Filters in Python" (rlabbe, GitHub), chương 4–8 |
| CNN, object detection | Khoá CS231n Stanford (lecture về CNN và detection); bài báo NanoDet-Plus và GFL; tài liệu Ultralytics |
| ONNX Runtime | Tài liệu chính thức onnxruntime.ai, mục C++ API và Quantization |
| C++ đa luồng | *C++ Concurrency in Action* (Anthony Williams), chương 2–5 |
| Qt/QML | Tài liệu Qt "QML Book" (qmlbook.github.io) chương cơ bản và chương về tích hợp C++ |
| Yocto | *Yocto Project Mega-Manual*, phần Overview và Concepts; tài liệu `meta-raspberrypi` trên GitHub |
| Linux systemd | `man systemd.service`, `man systemd.unit` |
| OBD-II / ELM327 | Datasheet ELM327 (Elm Electronics), mục AT commands và OBD PIDs trên Wikipedia |
