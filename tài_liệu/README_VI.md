# ADAS perception v3 — pipeline làn đường + xe (xây lại)

## Vì sao bản cũ hỏng (đã kiểm chứng)

| Lỗi | Hậu quả | Sửa |
|---|---|---|
| Làn **chỉ** lấy từ mask TwinLiteNet; tên output `da`/`ll`/`images` bị cố định trong code. Nếu ONNX của bạn đặt tên khác thì `Run()` throw → không có mask | `NO_LANE` vĩnh viễn trên đường có vạch rõ | Engine tự đọc tên I/O + kích thước input từ model, tự phát hiện output bị đảo (da↔ll), hỗ trợ output int64/sigmoid. **Thêm bộ trích vạch kinh điển** (0.15 ms/frame) nên làn chạy được cả khi không có model |
| LaneTracker gán điểm trái/phải theo dự đoán + cổng Mahalanobis | Khởi tạo sai một lần → bám sai mãi; làn "luôn thẳng" | **LaneDetector mới**: ảnh bird's-eye (mét), histogram + 10 cửa sổ trượt, fit x(z), kiểm tra bề rộng/song song, trượt mượt khi hiển thị |
| `vehicle_tracker.hpp`: `tr.confirmed` (sai, phải là `tr.view.confirmed`) | **Không biên dịch được** | Đã sửa (phát hiện khi build thử) |
| Hai nguồn horizon (HorizonGate + AutoCalibrator) giằng co | Horizon trễ/nhảy → khoảng cách sai | Một nguồn duy nhất: calibration (AutoCalibrator cập nhật) |
| Box "car" phủ capo xe mình, box dẹt, box sai kích thước | Lead giả, khoảng cách 2.8 m | `detection_filter.hpp`: loại box trên horizon, trong capo, sai tỉ lệ, sai bề rộng so với mặt đường |
| Thân xe bên cạnh bị coi là vạch | Lệch làn giả | Box xe (cả detection thô lẫn track) được xoá khỏi mask làn |

## Kết quả kiểm tra (trên máy build, OpenCV 4.10 + ORT 1.19 thật)
- NanoDet-Plus C++ = Python: cùng 6 box, cùng score (0.66 … 0.32), 37 ms/lần (x86, 2 luồng).
- Bộ lọc: `[117 262 511 360]` → *in hood*, `[456 178 638 220]` → *aspect*, `[179 162 207 182]` → *size 3.67 m*.
- Làn trên 90 frame (lắc ngang + 4 frame tối): luôn có làn, bước nhảy tối đa giữa 2 frame **0.04 m**, bề rộng 2.8–3.3 m.
- Chi phí trên x86: mask 0.15 ms + detector 0.8 ms/frame (Pi 4 ước ~5× → ~5 ms).
- C++ và bản Python (`tools/adas_lab.py`) cho kết quả trùng nhau.

## File
- `lane_detector.hpp` *(mới, thay lane_tracker.hpp)*: `laneMarkingMask()` + `LaneDetector` (cùng API predict/update/output, `using LaneTracker = LaneDetector`).
- `detection_filter.hpp` *(mới)*.
- `nanodet_engine.hpp`: `setConfThreshold()`, log ORT mức ERROR.
- `dual_engine_pipeline.hpp`: horizon = calibration; ngưỡng NanoDet ban đêm 0.20 (ngày 0.30).
- `vehicle_tracker.hpp`: sửa lỗi biên dịch; include lane_detector.
- `CameraWorker.h`: làn = mask vạch kinh điển (không còn mạng AI cho làn); lọc detection; debug view trên web.
- `tools/adas_lab.py`: chạy toàn bộ pipeline trên laptop, kiểm tra model.

## Cách kiểm tra trên laptop (làm trước khi flash Pi)
```bash
pip install onnxruntime opencv-python numpy
# 1. Xem I/O của model NanoDet
python3 tools/adas_lab.py info --nanodet nanodet.onnx
# 2. Chạy pipeline -> video có chú thích + gợi ý horizon
python3 tools/adas_lab.py run --video test.mp4 --nanodet nanodet.onnx \
        --out out.mp4 --write-calib
```
Video ra: mask vạch (xanh lá), làn trái/phải (đỏ/xanh dương), horizon (vàng), capo (cam), ô BEV + cửa sổ tìm kiếm ở góc phải.

## Biến môi trường mới (Pi)
| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `ADAS_DEBUG_VIEW` | 1 | Vẽ mask + BEV + box thô lên stream web (0 = tắt, tiết kiệm ~1–2 ms) |
| `ADAS_DET_LOG` | — | Đặt bất kỳ giá trị: in lý do giữ/loại từng box mỗi 2 s |

Telemetry thêm: `lanePts` [trái, phải], `laneSrc` (CV), `detFilter` [vào, giữ].

## Build test C++ trên desktop (tuỳ chọn)
```bash
cd tools/cpp_test
g++ -std=c++17 -O2 -I. -I../.. $(pkg-config --cflags opencv4) test_lane.cpp \
    $(pkg-config --libs opencv4) -o test_lane      # đọc frames/000.png..., boxes.txt (có thể rỗng)
g++ -std=c++17 -O2 -I. -I../.. -I$ORT/include $(pkg-config --cflags opencv4) test_engine.cpp \
    -L$ORT/lib -lonnxruntime $(pkg-config --libs opencv4) -o test_engine
./test_engine nanodet.onnx frame.png
```

## v3.1 — Chỉ làn xe đang chạy, bỏ qua làn bên cạnh và rào chắn
Bốn lớp lọc, từ pixel tới hình học:
1. **Mask vạch** (`laneMarkingMask`): pixel chỉ được coi là sơn nếu **cả hai bên** đều giống mặt đường nhựa.
   Mặt đường được đo từng hàng ngay trước xe (±0.8 m, bỏ vùng có xe). Mép rào chắn, lan can, bó vỉa, thân xe
   có cỏ/bê tông/bóng tối ở một bên nên bị loại. Thêm điều kiện vạch phải mảnh (≤ 45 cm trên mặt đường).
2. **Ảnh nhìn từ trên (BEV)**: vật đứng thẳng (rào, cột, thân xe) bị kéo dài và loe rộng; cửa sổ nào có
   độ dày > 0.45 m bị bỏ.
3. *(Đã bỏ 01/11/2026)* Cổng vùng đường đi được (drivable area) của TwinLiteNet không còn; hai lớp lọc 1–2
   và hình học làn bên dưới đủ để loại rào chắn, vỉa hè, tường.
4. **Hình học làn của mình**: chỉ tìm vạch đầu tiên trong 0.3–3.2 m mỗi bên (đỉnh gần xe nhất), bề rộng làn
   2.6–4.4 m, hai vạch song song và khớp bề rộng đã học. Vạch làn bên cạnh (~5 m) không bao giờ được chọn.

Kiểm tra: thêm lan can (x = −2.9 m) và rào bê tông (x = +3.2 m) giả lập vào ảnh của bạn → mask cũ kéo vạch
phải ra 2.00 m, mask mới giữ đúng 1.68 m (C++ và Python trùng nhau). Chuỗi 90 frame: vạch phải đo được ở gần
như mọi frame (trước đó hay mất), bước nhảy tối đa 0.10 m.

Lưu ý: ô màu xanh lá trong debug view là **mọi ứng viên** sau lọc, không phải kết quả; kết quả là hai đường
đỏ/xanh dương của làn mình.

## v3.2 — Sửa thuật toán chọn xe phía trước (lead)
Lỗi cũ và cách sửa (`vehicle_tracker.hpp`, `road_geometry.hpp`, `lane_detector.hpp`):

| Lỗi | Ví dụ | Sửa |
|---|---|---|
| "Trong làn" = 35 % bề rộng xe chồng lên làn | Xe làn bên lấn 0.6 m → thành LEAD | **Tâm xe phải nằm trong làn** (cách vạch ≥ 0.15 m) tại đúng khoảng cách của xe, theo làn cong x(z) |
| Vị trí ngang lấy tâm box | Box xe chéo chứa cả hông xe → tâm bị kéo vào làn mình | Lấy **mặt đuôi xe**: bề rộng đuôi = bề rộng lớp × f / z, neo ở mép ngoài của box; box bị mép ảnh cắt thì neo ở mép trong |
| Box bị mép ảnh cắt → khoảng cách theo bề rộng bị quá gần | "LEAD #34 2.8 m" là xe bên phải | Chỉ dùng điểm chạm đất; đáy bị capo che → đặt tại vạch capo |
| Xe có đáy khuất dưới capo vẫn được chọn | Xe đang chạy song song | Xe như vậy là **bên cạnh**, không được làm lead / cắt đầu (trừ khi ở ngay giữa) |
| Vận tốc ngang tính trong hệ camera | Mình đánh lái → mọi xe "trôi ngang" → CUT_IN giả | Vận tốc ngang **so với tâm làn**, lọc 0.5 s; cắt đầu cần ≥ 6 lần phát hiện, hở ≤ 0.5 m, ≥ 0.5 m/s |
| Làn hiển thị (đã làm mượt) dùng để so với box | Trễ → xe trượt ra/vào làn | Dùng làn đo mới nhất (`left_trk/right_trk`), không trễ |
| Hai track trên cùng một xe | ID nhảy #6 → #10 | Gộp track trùng (IoU > 0.5), giữ track cũ |

Kiểm tra (C++, NanoDet thật, 90 frame có đánh lái mạnh ±11°/s): lead luôn là xe trong làn mình (#3, 12.6–15.6 m),
các xe làn phải luôn RIGHT_LANE, xe đen sát bên phải không bao giờ là lead, 0 lần CUT_IN giả.
Chạy lại: `tools/cpp_test/test_full.cpp` (NANODET=đường dẫn model, đọc frames/000.png…).

## v3.3 — Tự hiệu chuẩn khi chạy trên 30 km/h (`calibration_manager.hpp`)
Chỉ thu dữ liệu khi: tốc độ thật ≥ 30 km/h (CAN/OBD/GPS qua `setEgoSpeedKph`), không bật xi-nhan,
thấy cả hai vạch, đường thẳng, không chuyển làn.

| Giai đoạn | Đo cái gì | Cách đo |
|---|---|---|
| A (~1.5 phút) | Đường chân trời (pitch), cột điểm tụ (yaw), vạch capo | Điểm tụ của 2 vạch (RANSAC trong ảnh, không phụ thuộc hiệu chuẩn cũ), trung vị; capo = các hàng ảnh **không đổi** khi xe chạy |
| B (~1.5 phút) | Thang khoảng cách f·h, chiều cao camera, lệch ngang camera | Vạch đứt trong ảnh BEV phải trôi đúng `tốc độ × dt` (phase correlation) → sửa f·h, tức là sửa **mọi khoảng cách**; chiều cao từ xe phía trước hoặc bề rộng làn chuẩn (`ADAS_LANE_WIDTH_REF=3.5`); lệch ngang = trung vị tâm làn (tài xế giữ xe giữa làn) |

Xong → lưu nguyên tử vào `/var/lib/adas/calib/picam_auto.json` (lần khởi động sau dùng luôn).
Sau đó giám sát: nếu điểm tụ lệch > 2.5 % chiều cao ảnh suốt 60 s (camera bị va/chỉnh lại) → tự hiệu chuẩn lại
(chỉ đo lại góc, giữ f·h).

Kiểm tra (C++, video đường mô phỏng với camera đã biết, bắt đầu từ hiệu chuẩn SAI: hfov 90°, h 1.35 m, chân trời 0.40, capo 0.75):

| | Thật | Kết quả |
|---|---|---|
| Chân trời | 0.430 | 0.430 |
| Cột điểm tụ | 0.530 | 0.530 |
| Capo | 0.820 | 0.823 |
| f·h (thang khoảng cách) | 306.9 | 314.4 (+2.4 %) |
| Lệch ngang camera | +0.30 m | +0.28 m |
| Chiều cao (với `ADAS_LANE_WIDTH_REF=3.5`) | 1.25 m | 1.25 m |
| Điểm thật cách 20 m | — | 20.55 m (trước: 16.5 m) |

Va camera (chân trời 0.43 → 0.46) ở giây 200: phát hiện sau ~70 s, hiệu chuẩn lại đúng 0.460.

Biến môi trường:
| Biến | Mặc định | |
|---|---|---|
| `ADAS_CALIB_MIN_KPH` | 30 | Tốc độ tối thiểu |
| `ADAS_CALIB_SECONDS` | 180 | Thời gian chạy hợp lệ cần có |
| `ADAS_LANE_WIDTH_REF` | 0 (tắt) | Bề rộng làn chuẩn của đoạn đường hiệu chuẩn → chiều cao camera |
| `ADAS_CALIB_SAVE` | `/var/lib/adas/calib/picam_auto.json` | Nơi lưu (phân vùng ghi được!) |
| `ADAS_CALIB_RESET` | 0 | 1 = bỏ kết quả cũ, hiệu chuẩn lại |
| `ADAS_CALIB_LATERAL` | 1 | 0 = không ước lượng lệch ngang |
| `ADAS_CALIB_NO_SPEED` | 0 | 1 = thu khi không có tốc độ (không ước lượng f·h) |
| `ADAS_CALIB_ASSUME_KPH` | — | Chỉ để thử với video: tốc độ giả định |

Telemetry: `"calib": {text, progress, phase, validS, vp, flow, hood, gate}`; `PerceptionOutput.calibText /
calibProgress / calibrated` để HUD hiện "CALIB 45%".
Yocto: rootfs chỉ đọc thì `/var/lib/adas` phải nằm trên phân vùng ghi được (overlay hoặc data partition).

## v4 — Nâng cấp `lane_detector.hpp`: khử nhiễu
Đo trên đoạn đường mô phỏng 40 s **có đáp án** (xe lượn ±0.45 m, đường cong nhẹ) với nhiễu: bóng cây, vết nứt,
mảng sáng/lóa, nhiễu muối, vạch qua đường, mũi tên, sơn mòn 25 %, nhiễu cảm biến σ = 7:

| | v3 | **v4** |
|---|---|---|
| Sai số lệch làn (RMSE) | 0.37 m | **0.08 m** |
| Sai số lớn nhất | 0.88 m | **0.22 m** |
| Rung giữa 2 frame | 18 mm | **4 mm** |
| Số frame cảnh báo lệch làn SAI | 222 | **0** |
| Đường sạch (không nhiễu): RMSE / rung | 0.084 m / 5.8 mm | 0.068 m / 2.3 mm |
| Thời gian (x86) | 0.56 ms | 0.87 ms (Pi 4 ước ~4 ms) |

Năm lớp khử nhiễu:
1. **Mask**: lọc trung vị dọc 3 điểm (xóa nhiễu muối/lóa, giữ vạch mảnh 1 px ở xa); độ tương phản **tương đối**
   (vạch nằm trong bóng cây vẫn bắt được); hai bên vạch phải **cùng một mặt** (thay cho mức nhựa đường tuyệt đối).
2. **BEV – lọc thành phần liên thông**: chỉ giữ vệt dài ≥ 0.8 m và dài ≥ 2.5 lần bề ngang theo chiều đường
   → vạch qua đường, vạch dừng, đốm lóa, vết nứt ngang, hạt nhiễu bị bỏ.
3. **Fit bền vững**: mỗi hàng BEV có trọng số như nhau, Tukey IRLS (điểm lạc có trọng số 0), độ cong chỉ giữ khi
   độ uốn lớn hơn rõ so với nhiễu.
4. **Fit chung hai vạch song song**: hai bên dùng chung hướng + độ cong → vạch đứt/mòn "mượn" hình dạng vạch liền.
5. **Kalman từng bên** [c0, tốc độ ngang, c1, c2], nhiễu đo = ma trận hiệp phương sai thật của phép fit: fit kém hầu
   như không kéo được vạch, fit tốt khóa vạch ngay. Tốc độ ngang (dùng cho TLC) lấy từ bộ lọc.

Kèm theo: hiệu chuẩn f·h (giai đoạn B) giờ đo dòng chuyển động của **ảnh xám** mặt đường trong BEV, bỏ phần
không đổi dọc đường (vạch liền) — kết quả mô phỏng: f·h 307.6 so với thật 306.9, hfov 105.3° (thật 105°),
điểm 20 m → 19.74 m.

Kiểm tra lại: `tools/cpp_test/test_noise.cpp` (so sánh v3 ↔ v4, `./test_noise 0` sạch, `./test_noise 1` nhiễu).
Lưu ý: `tools/adas_lab.py` vẫn mô phỏng logic làn v3; bản C++ v4 là chuẩn.

## v5 — Tái cấu trúc theo spec "Decoupled Multi-rate Pipeline" (C++17, CMake)

```
app/adas_main.cpp        CLI: video/camera -> AdasPipeline -> AVI có HUD + log console
adas_pipeline.hpp        LỚP ĐIỀU PHỐI: fast loop (30 Hz, core 0-1) + AI thread (4-8 Hz, core 2-3)
bev_transformer.hpp      BEV 40 m x 12 m (5 x 10 cm), bảng remap fixed-point cache (cv::remap, NEON)
lane_detector.hpp        sliding window + Tukey IRLS + joint fit + Kalman [c0, c0', c1, c2], TLC, debounce
vehicle_tracker.hpp      SORT 8D [x,y,w,h,ẋ,ẏ,ẇ,ḣ], cự ly 3D (width prior + ground contact), v_rel hồi quy 1.5 s, TTC,
                         lane memory 10 frame, cut-in, FCW đa cấp
road_geometry.hpp        calibration (hfov, h, horizon, vanish_x = yaw, hood), toGround/toImage
detection_filter.hpp     loại box capo / trên chân trời / sai tỉ lệ / sai bề rộng
calibration_manager.hpp  tự hiệu chuẩn khi chạy > 30 km/h
dual_engine_pipeline.hpp NanoDet (ORT, chỉ phát hiện xe), chỉ chạy trong AI thread
```

### Luồng dữ liệu
- **Fast loop** = thread gọi `AdasPipeline::step(frame, t)` (thread camera của bạn; gọi `pinFastThread()` một lần).
  Mỗi frame: đưa frame cho AI nếu AI rảnh (copy vào buffer đôi, **không chờ**), lấy kết quả AI mới nhất (seqlock,
  3 buffer), mask vạch kinh điển (0.3 ms), Kalman predict + tìm vạch BEV, lọc detection, tracker predict/update,
  FCW, hiệu chuẩn, điền `AdasOutput` (mảng cố định, không heap).
- **AI thread**: pinned core 2-3, `DualEnginePipeline::step()` 4-8 Hz; xong thì công bố kết quả và quay về chờ.
- AI chết/treo: `ai_alive=false` sau 45 frame, làn vẫn chạy bằng mask kinh điển, tracker coast rồi xoá.

### Số đo (x86 2 nhân, NanoDet thật, 270 frame)
- fast step **1.2 ms trung bình**, max 9.8 ms (frame đầu cấp phát); AI 30–50 ms/lần, nhận **8.9 Hz** trên core riêng.
- Pi 4 ước: fast loop ~6–8 ms (mask 1.5 + BEV/làn 3 + tracker 0.5 + HUD), AI NanoDet-320 ~120–180 ms → 5–8 Hz.
  Còn dư để GStreamer decode + JPEG encode ở 30 FPS.

### Hành lang làn (theo spec)
vạch trái x ∈ [−2.4, −0.8] m, vạch phải x ∈ [+0.8, +2.4] m (chọn đỉnh gần xe nhất), bỏ |x| < 0.6 m (mũi tên),
bề rộng hợp lệ 2.8–3.8 m, thiếu một bên → dựng song song cách bề rộng đã học (mặc định 3.5 m), không bao giờ cảnh báo
từ vạch dựng.

### FCW (theo spec, cộng thêm)
- L1: TTC ≤ 3.0 s **hoặc** d ≤ 18 m (khi xe đang chạy > 2 m/s, hoặc chưa biết tốc độ và khoảng cách đang thu hẹp)
- L2: TTC ≤ 1.8 s **hoặc** d ≤ 10 m (cùng điều kiện)
- thêm: headway < 0.8 s khi có tốc độ thật; d < 6 / 3.5 m đang thu hẹp ở mọi tốc độ.
- TTC chỉ khi v_rel < −0.5 m/s; v_rel = hồi quy tuyến tính cự ly 1.5 s (Kalman cho track non).

### Build
```bash
cmake -S . -B build -DONNXRUNTIME_DIR=/opt/onnxruntime
cmake --build build -j4
# chạy
ADAS_NANODET=/opt/adas/models/nanodet.onnx \
  ./build/adas_main /dev/video0                      # camera, không ghi file
ADAS_CALIB_ASSUME_KPH=60 ./build/adas_main test.mp4 out.avi   # video -> AVI có HUD
```
Trên Pi, CMake tự thêm `-O3 -mcpu=cortex-a72` (aarch64) hoặc `-mfpu=neon-fp-armv8` (armhf).

### Nối vào CameraWorker.h (Qt + MjpegServer)
`AdasPipeline` thay cho toàn bộ phần fast path / deep thread / applyTracking trong CameraWorker.h:
1. tạo `AdasPipeline adas(cfg)` trong `run()`, `adas.start()`, `adas.pinFastThread()`;
2. mỗi frame GStreamer: `const AdasOutput& o = adas.step(frame, t)`; điền `PerceptionOutput` từ `o`
   (lane: `left_img/right_img/ldw_*`; xe: `veh[]`, `lead_idx`, `fcw_*`; `calib_text`);
3. `setEgoSpeedKph` / `setTurnSignals` chuyển tiếp từ CAN/OBD;
4. stream web: `adas.drawHud(frameCopy, o)` (hoặc gửi telemetry JSON như cũ).
`CameraWorker.h` trong gói này vẫn là bản tích hợp thủ công (v3.3) — chạy được nhưng không dùng `adas_pipeline.hpp`.

### Heap trong vòng lặp
Các vector của pipeline/lane/tracker được `reserve()` lúc khởi tạo và tái dùng; `AdasOutput` là mảng cố định (16 xe).
Còn cấp phát: `cv::remap/threshold/dilate` nội bộ OpenCV (dùng buffer có sẵn, không cấp phát lại khi kích thước
không đổi) và `std::vector<Track>` của tracker khi xuất hiện xe mới (hiếm). Chuỗi tiếng Việt HUD: ASCII không dấu.

## Cập nhật 28/10 — TwinLiteNet + NanoDet, hiệu chuẩn video nhanh, dashboard mới
- **Bỏ YOLOPv2.** Kiểu dữ liệu chung nằm ở `adas_types.hpp`; `--model` / `ADAS_MODEL_PATH` là *thư mục* model (tìm trước `/opt/adas/models`).
- **TwinLiteNet chạy trên luồng riêng** (`DualEnginePipeline`): model làn có self-attention, cố định 640x360, ~340 ms/lần trên x86 (Pi 4 chậm hơn nhiều). Trước đây nó chặn NanoDet → xe chỉ ~2 Hz; nay NanoDet chạy đủ `det_hz` (~12 Hz trên x86).
- **Locale:** `main_qt.cpp` đặt `LC_NUMERIC=C` sau `QGuiApplication` — với vi_VN, `strtod` đọc `0.4500` thành 0 và file hiệu chuẩn bị đọc/ghi sai.
- **Hiệu chuẩn nhanh cho video test** (`CalibrationManager::Params::quickVideo()`, mặc định khi nguồn là video, tắt bằng `ADAS_CALIB_QUICK_VIDEO=0`), không cần tốc độ, xong trong ~10–20 s (video được lặp):
  1. mép capo = bước sáng tĩnh ngay dưới vùng có chuyển động (áp dụng ngay, trước điểm tụ);
  2. chân trời từ xe (đáy box vs bề rộng), rồi **điểm tụ thật** = giao của vạch đang bám với vạch bên kia (đường thẳng trên ảnh);
  3. chiều cao camera từ bề rộng làn so với `ADAS_LANE_WIDTH_REF` (mặc định 3.5 m), lệch ngang camera từ tâm làn trung bình.
  Kết quả lưu `<video>.calib.json`; upload video mới sẽ xoá file cũ. `ADAS_CALIB_DEBUG=1` in tiến trình.
- **LaneDetector:** khi chỉ bám được một vạch, vạch còn lại được tìm trong cả dải bề rộng làn hợp lệ (theo hướng/cong của vạch đã bám); dải khởi động ±2.9 m, bề rộng tối đa 4.3 m.
- **Đổi hiệu chuẩn → reset tracker xe** (không còn TTC/“PHANH GẤP” giả khi khoảng cách nhảy).
- **Dashboard web mới** (`MjpegServer.hpp`): overlay và bird's-eye view vẽ trên trình duyệt từ telemetry (`bev`, `ai`, `calibCfg`, `warn`, `hoodY`), Pi chỉ nén 1 JPEG. Nút “Mask làn” (`/api/debug?mask=1`) cho Pi tô mask vạch vào ảnh. Đã bỏ `/bev_stream`, `/api/bev.jpg`, `/api/view_mode`.

## Cập nhật 29/10: test đa video, tinh chỉnh thuật toán, HUD không quầng viền

- Test trên 5 video (clip chuẩn NAVICOM ngày/đêm, cao tốc 50 fps, 2+1 25 fps, phố 4K, sa mạc):
  không còn cảnh báo PHANH GẤP giả.
- FCW: TTC chỉ tính khi tốc độ tiếp cận có ý nghĩa thống kê VÀ box to ra theo cả hai chiều;
  xe sinh ra ở mép ảnh (đang vượt) phải ổn định 1 s mới được tính; tạt đầu cần ≥0.7 m/s, ≤0.3 m, giữ 0.4 s;
  phía vạch nội suy không mở rộng hành lang quá 1.2 m.
- Hiệu chuẩn video: mép capo theo trung vị thời gian (bỏ phản chiếu, chuyển cảnh, lúc đứng yên),
  tự kiểm tra lại liên tục (chỉ được kéo lên); chiều cao camera / lệch ngang tiếp tục tinh chỉnh
  (lệch ngang ≤0.3 m mỗi bước, lấy tâm cặp vạch thật).
- Làn: vạch đứt dùng 2 cửa sổ khi có hình tham chiếu, giữ vạch 1.0 s.
- HUD (qml/): giao diện như hud_preview nhưng mọi hình là khối vuông thẳng trục trên pixel nguyên,
  màu đúng lưới RGB565, chữ số đứng; cảnh báo giữ ≥1 s, nháy FCW 4 Hz / lệch làn 2 Hz / xi-nhan ~1.3 Hz,
  một thông điệp theo ưu tiên (FCW > lệch làn > giữ cự ly > bám mép > lỗi hệ thống).

## Cập nhật 29/10: giảm thời gian boot

| Chỗ sửa | Thay đổi |
|---|---|
| `recipes-bsp/bootfiles/rpi-cmdline.bbappend` | Bỏ `console=tty1`: kernel không còn vẽ log lên LCD SPI (rất chậm) |
| `recipes-kernel/linux/files/adas-display.cfg` | `SPI_BCM2835`, `FB_TFT`, `FB_TFT_ILI9486`, `ADS7846` = `y` (built-in); `FRAMEBUFFER_CONSOLE_DEFERRED_TAKEOVER=y` |
| `build/conf/local.conf` (`RPI_EXTRA_CONFIG`) | `dtoverlay=disable-bt`, `dtparam=audio=off`, `initial_turbo=30` |
| `recipes-core/images/adas-image.bb` | Bỏ `packagegroup-base-extended` (ofono, neard, rpcbind, avahi, bluez5, alsa), bỏ python3/numpy/python3-opencv, `plugins-bad-meta` → chỉ `videoparsersbad` (h264parse) |
| `adas.service` | `DefaultDependencies=no`, chạy ngay sau `systemd-udev-trigger`; cache QML bền ở `/var/lib/adas/cache` |
| `adas-launch.sh` | Bỏ chờ cảm ứng 5 s và quét camera 3 s |
| `CameraWorker.h` | 30 s đầu dò camera mỗi 2 s (trước: 20 s) để camera cắm/nhận muộn vẫn lên nhanh |

### Bước làm tay một lần trên Pi (bootloader EEPROM)
```
rpi-eeprom-config --edit      # hoặc: rpi-eeprom-config > b.conf; sửa; rpi-eeprom-config --apply b.conf
  BOOT_ORDER=0xf1             # chỉ khởi động từ thẻ SD, không thử USB/mạng
  DISABLE_HDMI=1              # bỏ màn hình chẩn đoán HDMI
  BOOT_UART=0
reboot
```
(Cần gói `rpi-eeprom` hoặc làm trên thẻ Raspberry Pi OS.)

### Đo
```
systemd-analyze
systemd-analyze blame | head -20
systemd-analyze critical-chain adas.service
journalctl -b -t adas-launch -o short-monotonic
```

## Cập nhật 29/10: tinh chỉnh thuật toán theo video chuẩn WEBVISION S8

Video chuẩn: camera hành trình WEBVISION S8, cao tốc Long Thành – Dầu Giây (3 phút, 1080p).
Âm thanh cảnh báo lệch làn của chính camera đó được dùng làm mốc. Các lần xe đè hẳn lên vạch
nằm ở giây 29,5; 41,6; 71,5 và 149,7.

| Thay đổi | File | Lý do |
|---|---|---|
| Dò capô bằng phân vị 75% của độ thay đổi theo hàng, khi không có bậc độ sáng | `calibration_manager.hpp` | Taplô tối dưới mặt đường tối: capô bị nhận ở 0,73H thay vì 0,88H, nên chỉ còn thấy làn 3% thời gian |
| Ước lượng capô "yếu" (không có bậc sáng) không được dời capô đã áp dụng | `calibration_manager.hpp` | Đoạn đường nhẵn kéo ước lượng lên 0,79H và gây hiệu chỉnh lại giữa chừng |
| Cảnh báo đỏ thành **sự kiện**: bánh xe vượt vạch 0,3 m (đường cảnh báo muộn nhất của ISO 17361), giữ 2,5 s, chỉ báo lại khi bánh xe đã quay vào trong làn hoặc vượt sâu thêm 0,4 m | `lane_detector.hpp` | Tài xế thường chạy đè vạch đứt hàng phút: ngưỡng cũ báo đỏ 30–75% thời gian |
| Xe đổi hẳn sang làn khác mà chưa được báo thì báo theo hướng đã vượt; 2 s sau khi đổi làn thì im lặng | `lane_detector.hpp` | Tránh báo nhầm phía bên kia của làn mới |
| Bỏ cảnh báo đỏ theo TLC (`tlc_warn_s = 0`) | `lane_detector.hpp` | Báo theo mọi dao động nhỏ |
| Video thử: chưa hiệu chỉnh xong thì chưa báo đỏ (vẫn hiện màu vàng) | `adas_pipeline.hpp` | Vài giây đầu dùng hình học mặc định |

Kết quả trên video WEBVISION (offline, 3 lần chạy):
- thấy làn: 3% → 94% (cả hai vạch thật 82–90%);
- bắt đúng lần đè vạch: 0/4 → 2–3/4;
- thời gian báo đỏ: 30–43% (ngưỡng cũ) → 8–24%.

Các video thử cũ vẫn ổn: video đêm giảm báo đỏ 20% → 10%, video NAVICOM thấy làn 25% → 38%.

Lượt chỉnh thứ hai (xem trực tiếp trên dashboard `http://localhost:8080`):
- Vị trí vạch dùng cho LDW được đo ở khoảng cách gần nhất nhìn thấy được (`ldw_ref_z_max = 8 m`), không ngoại suy về z = 0. Chỉ cần lệch góc 0,1 rad là vạch đã sai 0,6 m.
- Độ lệch ngang camera tự ước lượng bị giới hạn ở ±0,3 m (`max_lat_quick_m`). Trước đây nó nhảy tới ±0,8 m do tài xế hay chạy lệch tâm.
- Điểm tụ tính từ cặp vạch chỉ được nhận khi các mẫu khớp nhau và gần điểm tụ của pha A. Trước đây có lần nó nhảy vp_x từ 0,55 lên 0,64, kéo chiều cao camera xuống 0,95 m.
- Màu vàng chỉ hiện khi bánh xe đã chạm vạch (`drift_margin_m = 0`).
- Đường cong của vạch phải rõ ràng hơn mới được nhận (`curv_sig = 3`). Trước đây vật phản chiếu trên kính làm uốn cong vạch thẳng.
- Sau một cảnh báo, 5 s không báo phía ngược lại. Quy tắc "đổi làn mà chưa báo" chỉ chạy khi độ lệch đổi dấu và cả trước lẫn sau đều sát vạch.
- App trên laptop, video WEBVISION 3 phút: báo đỏ từ 36% → 11–15% thời gian, vàng từ 48% → 17–55% (dao động theo kết quả hiệu chỉnh). Hướng báo khớp với dấu độ lệch.

## Cập nhật 29/10 (lượt 3): bản thuần computer vision cổ điển (không deep learning)

Chạy: `./run_laptop.sh <video> --cv` (laptop) hoặc đặt `ADAS_CV_ONLY=1` trong `adas.env` (Pi).
Khi đó app không nạp TwinLiteNet và NanoDet:
- **Vạch làn:** bộ lọc ridge có median dọc, kiểm tra độ rộng sơn theo phối cảnh, rồi chiếu BEV, cửa sổ trượt và Kalman. Mặt nạ CV chạy mỗi khung.
- **Xe:** dò bằng bóng gầm và độ đối xứng. Hộp phải qua kiểm tra hình học và nằm trong làn mình hoặc làn kế bên; lan can và cột ven đường bị loại.
- **Điểm tụ:** hai vạch được khớp thành hai đường thẳng *trong ảnh*, tâm mỗi hàng lấy từ dải sơn gần vạch đang bám, có loại ngoại lai. Giao điểm của chúng là điểm tụ.
  - Sau khi đã hiệu chỉnh, app vẫn tiếp tục lấy trung vị 400 mẫu gần nhất để chỉnh dần, nhưng không lệch quá 0,04 so với lúc hiệu chỉnh.
  - Video WEBVISION: (0,544W; 0,576H) → (0,522–0,526W; 0,605H), khớp giá trị đo trực tiếp từ sơn (0,521; 0,605).
- **Thẳng/cua:** dùng trung vị độ cong trong 1,5 s, có trễ: vào cua khi R < 450 m, ra khi R > 800 m. Kết quả hiện trên web ("phía trước: đường thẳng / cua trái…") kèm mũi tên lệch làn.
- **Video:** không ước lượng lệch ngang camera nữa (giả định camera ở giữa xe). Lý do: trong một clip 90 s, giá trị này nhảy từ +0,3 đến -0,3 m.

Kết quả trên WEBVISION, 90 s:

| | CV thuần | AI + CV |
|---|---|---|
| Thấy làn / cả hai vạch thật | 100% / 95% | 87% / 75% |
| Lệch vạch so với sơn (trung vị, trái/phải) | 2,6 / 1,9 px | 2,4 / 2,0 px |
| Sự kiện lệch làn chuẩn trong 90 s | 2/3, 0 báo nhầm | 2/3, 0 báo nhầm |

### Sửa lỗi: nhận nhầm chân lan can thành vạch làn

- **Đo bề rộng làn:** chọn vạch sơn *gần nhất* bên kia làn, có ít nhất 35% lượng sơn của vạch mạnh nhất, thay vì chọn vạch mạnh nhất.
  - Trước đây chân lan can và bó vỉa có khối sơn bị chọn, làm làn rộng gấp 1,4 lần.
  - Hệ quả là chiều cao camera tụt từ 1,2 xuống 0,84 m, và làn vẽ ra bị đẩy lên lan can.
- **`StaticMaskFilter`:** loại các vùng "sơn" đứng yên trên ảnh, như vệt phản chiếu trên kính.
  - Vùng bị loại phải sáng hơn 75% thời gian trong 8 giây và nằm ở nửa gần của mặt đường.
  - Vùng có dạng vạch, tức là dài và hướng về điểm tụ, được giữ lại.
  - Bộ lọc chỉ bật sau khi đã hiệu chỉnh xong.
- **Vạch bị capo che khi xe đè lên:** vạch suy ra từ vạch thật bên kia cộng bề rộng làn đã học vẫn được phép cảnh báo. Trước đây cảnh báo trễ khoảng 1,5 s.
- **Kết quả WEBVISION (180 s, CV thuần):**
  - Chiều cao camera ổn định ở 1,20–1,24 m.
  - Cảnh báo đỏ lúc 29,5 s và 71,9 s, đúng thời điểm chuẩn; không có báo nhầm.

### Nhận diện biển báo (TSR)

- **Model:** `models/tsr_640x224.onnx`, xuất từ `tsr.pt` (github.com/nhhoang1510/adas, YOLO11s, 32 loại biển Việt Nam) bằng `yolo export model=tsr.pt format=onnx imgsz=224,640 opset=17`. Giấy phép Ultralytics là AGPL-3.0.
- **Dải ngang thay vì cả khung:** biển trong khung 640×360 rất nhỏ; thu cả khung về 320/416 mất 75–85% số biển. Model chỉ nhìn dải 224 hàng ở độ phân giải gốc, 65% nằm trên đường chân trời đã hiệu chuẩn. Dải này giữ 92% số biển so với chạy cả khung 640×640.
- **Luồng riêng** (`traffic_sign_engine.hpp`) trên nhân 2–3, khoảng 1 lần mỗi giây; vòng xử lý chính không chờ nó.
- **Xác nhận:** biển phải xuất hiện ở 2 lần nhận diện trong 3 s mới hiện; HUD giữ biển cuối cùng thêm 5 s sau khi biển ra khỏi khung.
- **Hiển thị:** ô góc dưới phải trên LCD (vòng đỏ = cấm / tốc độ, tam giác = nguy hiểm, xanh = hiệu lệnh / chỉ dẫn); khung biển và ô "Biển báo" trên trang web; telemetry `signs`, `sign`, `tsr`.
- **Biến môi trường:** `ADAS_TSR=0` tắt; `ADAS_TSR_PERIOD_MS` (600) khoảng cách tối thiểu giữa hai lần chạy; `ADAS_TSR_THREADS` (2); `ADAS_TSR_CONF` (0,40); `ADAS_TSR_MODEL` đường dẫn model khác.

| Pi 4 (đo thật) | Một mình | Trong app, CV thuần, video NAVICOM |
|---|---|---|
| Dải 640×224, 2 luồng | 0,65 s | 1,08 s/lần, ~0,9 lần/giây; vòng chính vẫn 30 FPS |
| Cả khung 640×640, 2 luồng | 1,88 s | — |

Hạn chế: lớp "Giới hạn tốc độ" không có con số (cần thêm bộ phân loại số); model gán nhãn biển Việt Nam cho biển nước ngoài; đoạn chữ trên nền xanh (quảng cáo đầu video NAVICOM) bị nhận là "Chỉ dẫn hướng đi".

## Cập nhật 29/10: chế độ lai 30 FPS (mặc định)

Màn hình và cảnh báo chạy 30 FPS trên Pi 4; mạng nơ-ron chạy nền ở nhịp thấp hơn:

| Phần | Chạy ở đâu | Nhịp đo trên Pi (video NAVICOM) |
|---|---|---|
| Vạch làn | CV cổ điển mỗi khung, nhân 1 | 30 lần/s |
| Xe | NanoDet nền, nhân 2+3; tracker Kalman mỗi khung | ~4 lần/s (≈225 ms) |
| Biển báo | YOLO11s, 2 luồng, nhân 0+3 | ~0.7 lần/s |

- **Kết quả xe bị trễ ~0.2 s**: khung hình đưa cho NanoDet đã cũ khi có kết quả. `box_flow.hpp` (`FrameHistory`)
  giữ bản xám 320 px của ~0.5 s gần nhất và dùng optical flow (Lucas-Kanade) dời từng khung xe về khung hiện
  tại trước khi đưa vào tracker. Đo bằng `test_flow` trên 6 video (đáp án = NanoDet mọi khung, nhận diện
  5 lần/s trễ 0.2 s): IoU trung bình tăng ở mọi video, cao tốc 0.57 → 0.67. Tốn ~2 ms/khung trên Pi.
  Thử đưa flow vào Kalman ở mọi khung: không tốt thêm → không dùng.
- **Biển báo**: luồng TSR nạp model *sau khi* đã ghim nhân, nên luồng phụ của ONNX Runtime cũng ở nhân 0+3
  (trước đây nó thừa hưởng nhân 1 của vòng chính). Một lần nhận diện có điểm ≥ 0.75 đủ để xác nhận biển
  (`ADAS_TSR_CONF1`), vì TSR chạy chậm hơn chế độ CV.
- Đổi chế độ: `./pi_set_mode.sh hybrid|ai|cv`. Đo tốc độ nhiều cấu hình: `./pi_bench_hybrid.sh video.mp4 "BIEN=..." ...`

Biến môi trường mới: `ADAS_LANE_HZ` (0 = tắt TwinLiteNet), `ADAS_DET_HZ`, `ADAS_DET_THREADS`, `ADAS_LANE_THREADS`,
`ADAS_AI_CORES`, `ADAS_TSR_CORES` (vd `0,3`), `ADAS_FLOW` (0 = tắt bù trễ), `ADAS_CV_THREADS`, `ADAS_TSR_CONF1`.

## Cập nhật 30/10: lượng tử hóa INT8 (NanoDet + biển báo)

- `models/nanodet-plus-m_320_int8.onnx`, `models/tsr_640x224_int8.onnx`: INT8 tĩnh (QDQ, theo kênh),
  hiệu chuẩn trên khung hình dashcam thật; tạo lại bằng `tools/quant_int8.py`.
- App tự dùng bản `_int8` nếu có; `ADAS_INT8=0` quay về FP32. Biển báo bản INT8 dùng ngưỡng 0,35
  (điểm INT8 thấp hơn FP32 ~0,04); `ADAS_TSR_CONF` vẫn ghi đè được.
- Đo trên Pi 4 (2 luồng, máy rảnh): NanoDet 151 → 85 ms, biển báo 641 → 324 ms.
  Trong app (chế độ lai, video cao tốc): xe 253 → 163 ms/lần, biển báo 0,55 → 0,97 lần/s.
- Độ chính xác: NanoDet AP50 0,466 → 0,465 (429 khung hình, 7 video). Biển báo INT8@0,35 giữ 92 %
  số biển FP32@0,40 tìm được (485 khung hình, 2 video Việt Nam).
- `deploy_to_pi.sh` chép mọi `models/*.onnx` khác md5 với bản trên Pi.

## Cập nhật 30/10: đọc số trên biển giới hạn tốc độ (5 → 120 km/h)

Mô hình biển báo (`tsr_640x224`) chỉ có một lớp "Giới hạn tốc độ" cho mọi biển P.127. Tầng thứ hai đọc con số:

- `models/speed_value.onnx`: CNN 25 lớp (24 mức 5, 10, …, 120 km/h + "không phải biển tốc độ"), vào ảnh xám 32x32 cắt từ hộp của detector, khoảng 10 triệu phép nhân-cộng (dưới 1 ms/biển). Chạy trên luồng TSR, chỉ cho các phát hiện "Giới hạn tốc độ". Thiếu file thì app vẫn chạy như cũ (biểu tượng ghi "km/h").
- `SignTracker` bỏ phiếu theo track, có trọng số theo kích thước biển. Một giá trị được nhận khi đủ phiếu (một lần nhìn rõ khoảng 24 px, hoặc vài lần nhỏ hơn) và gấp đôi giá trị đứng thứ hai. Biển nhỏ hơn 12 px không bỏ phiếu. Nếu đa số phiếu là "không phải biển tốc độ" (ví dụ biển hạn chế chiều cao hoặc trọng lượng bị detector nhận nhầm) thì track bị bỏ qua.
- HUD vẽ con số lên biểu tượng. Telemetry web có `speedValue` và giá trị trên từng hộp biển, và `limit` lấy theo biển đã đọc.
- Train bằng ảnh tổng hợp: `tools/speed_sign_synth.py` vẽ biển theo QCVN 41:2019 với 10 font, rồi làm xấu như camera 640x360 thấy (12–64 px, mờ, nghiêng, JPEG, tối/chói). Mẫu âm gồm biển đỏ khác (chiều cao, tải trọng, hết hạn chế tốc độ, ký hiệu), ảnh cắt thật của biển khác và nền. Train bằng `tools/train_speed_value.py` (CPU, khoảng 15 phút).
- Kết quả:
  - Dữ liệu tổng hợp kiểm tra: 95,2% (99,7% khi độ tin cậy ≥ 0,85).
  - Ảnh thật: 26/26 (biển 70 và 90 nền vàng, từ 14 px).
  - `tools/eval_speed_value.py` (chèn biển vào video cao tốc thật, chạy detector + đọc số + bỏ phiếu): đọc đúng 98%, sai 0% trong số biển detector thấy.
- Hạn chế: chưa có ảnh biển tốc độ Việt Nam thật để kiểm tra. Detector vẫn là giới hạn chính, vì biển chỉ ở trong tầm khoảng 0,5 s mà TSR chạy khoảng 0,6 s một lần.

## Cập nhật 30/10: tốc độ xe từ ELM327 (OBD-II)

- `obd_reader.hpp`: luồng riêng (thừa hưởng nhân 1), đọc cổng serial bằng termios. Hỗ trợ ELM327 USB (`/dev/ttyUSB*`, `/dev/ttyACM*`) và ELM327 Bluetooth đã bind vào `/dev/rfcomm0` (image hiện tắt Bluetooth, nên dùng bản USB).
- Tự dò cổng: chỉ nhận thiết bị trả lời `ATZ` bằng "ELM", nên GPS hay thiết bị serial khác không bị nhận nhầm. Thử lần lượt baud 38400, 9600, 115200.
- Trình tự lệnh: `ATZ`, `ATE0 ATL0 ATS0 ATH0 ATAT1 ATSP0`, rồi `0100` (dò giao thức, tối đa ~10 s). Nếu tắt khóa điện thì thử lại mỗi 3 s. Sau đó hỏi `010D` (PID 0x0D, km/h) tối đa 10 lần/s; dùng `010D1` nếu ELM hỗ trợ (nhanh hơn trên CAN). `ATRV` đo điện áp ắc quy mỗi 2 s.
- Tốc độ đi vào `setEgoSpeedKph()`. Nếu quá 1 s không có câu trả lời hợp lệ thì tốc độ là **không biết** (-1), không phải 0. Rút ELM thì tự kết nối lại; cắm lại là chạy tiếp.
- Khi nguồn là **video thử**, tốc độ OBD bị bỏ qua (`CameraWorker::egoMps()`), vì video được quay ở tốc độ khác.
- Nhờ có tốc độ thật: hiệu chuẩn pha B (f·h) chạy được, điều kiện ≥ 30 km/h có hiệu lực, có cảnh báo giữ cự ly (headway < 0,8 s), HUD hiện tốc độ thật.
- Telemetry: `"obd": {state, text, kph, hz, volt, dev, elm, proto}`, `"video"`. Dashboard web có thẻ "Xe (OBD-II)".
- Kernel Pi đã có sẵn driver CH341 / FTDI / PL2303 / CP210x / CDC-ACM (dạng module), không cần build lại image.
- Biến môi trường: `ADAS_OBD=0` (tắt), `ADAS_OBD_DEV`, `ADAS_OBD_BAUD`, `ADAS_OBD_PERIOD_MS` (100), `ADAS_OBD_STALE_MS` (1000).
- Đã kiểm tra bằng ELM327 giả lập trên pty (`fake_elm.py`): xe tắt máy → "xe chưa trả lời"; bật máy → 10 lần/s; rút thiết bị → báo mất, tốc độ thành không biết; cắm lại → chạy tiếp; ở chế độ video, tốc độ không được dùng. **Chưa thử với ELM327 và xe thật.**

### ELM327 Bluetooth

- App mở socket RFCOMM thẳng tới địa chỉ MAC của ELM327 (kênh 1). Không cần lệnh `rfcomm bind`, không cần header bluez khi build.
- Địa chỉ MAC lấy từ `ADAS_OBD_BT`, nếu không có thì đọc file `/var/lib/adas/obd_bt`. File được đọc lại ở mỗi lần thử kết nối, nên ghép đôi xong là app tự kết nối, không cần khởi động lại.
- Image: bỏ `dtoverlay=disable-bt` (`local.conf`), thêm `bluez5` và `bluez-firmware-rpidistro-bcm4345c0-hcd` (`adas-image.bb`). **Phải build và flash lại image.**
- Ghép đôi một lần: `./pi_obd_pair.sh` (tự tìm thiết bị có tên OBD/ELM/V-LINK…, thử PIN 1234, 0000, 6789) hoặc `./pi_obd_pair.sh <MAC> <PIN>`.
- Thông báo lỗi trên dashboard: "chưa cắm vào xe / ngoài tầm" (không có phản hồi), "chưa ghép đôi?", "Pi chưa có Bluetooth".
- Đã thử trên laptop: lỗi khi MAC không tồn tại báo đúng; đường USB vẫn chạy 10 lần/s. Chưa thử với ELM327 Bluetooth thật.
- **Tự ghép đôi lúc boot** (`adas-obd-pair.service` → `/usr/libexec/adas/adas-obd-pair.sh`):
  - Nếu `/var/lib/adas/obd_bt` chưa có hoặc chưa ghép đôi, script quét 15 s, cứ mỗi 30 s một lần.
  - Chọn thiết bị có tên OBD, ELM, V-LINK, Vgate hoặc CBT, **tín hiệu mạnh nhất** và ≥ `ADAS_OBD_PAIR_RSSI` (-75 dBm). Nếu có nhiều thiết bị OBD mà không đo được tín hiệu thì không ghép, để tránh ghép nhầm xe bên cạnh.
  - Thử các PIN 1234, 0000, 6789 (`ADAS_OBD_PINS`), rồi trust và ghi MAC vào file.
  - Ghép xong thì dịch vụ thoát.
  - Tắt bằng `ADAS_OBD_AUTOPAIR=0`. Muốn đổi sang bộ ELM327 khác thì xóa `/var/lib/adas/obd_bt`.
  - Xem log: `journalctl -t adas-obd-pair`.
  - Đã thử logic với `bluetoothctl` giả lập: có 2 ELM327 (-75 và -52 dBm) và 1 điện thoại thì chọn đúng thiết bị -52 dBm; lần chạy sau thoát ngay.

## Cập nhật 01/11/2026 — bỏ TwinLiteNet
- Làn đường giờ **100% computer vision cổ điển**: mask vạch `laneMarkingMask` (`lane_detector.hpp`) + `LaneDetector`. NanoDet vẫn giữ để phát hiện xe.
- Xoá `twinlitenet_engine.hpp`; `DualEnginePipeline` chỉ còn chạy NanoDet. Bỏ cổng vùng đường đi được (drivable area).
- `tools/adas_lab.py`: bỏ class `TwinLite` và các tuỳ chọn `--twin`, `--bgr`, `--imagenet`, `--swap`, `--no-classic`, `--lane-every`; lệnh `info` chỉ in I/O của NanoDet.
- Biến môi trường đã bỏ: `ADAS_LANE_HZ`, `ADAS_LANE_THREADS`, `ADAS_LANE_SIZE`, `ADAS_CLASSIC_LANES`, `ADAS_DA_GROW`, `ADAS_TWINLITE`.

## Cập nhật 01/11/2026 — biển giới hạn chiều cao bị đọc thành biển tốc độ
- Nguyên nhân: detector tsr17 gọi biển P.117 ("3,5m" giữa hai tam giác) là "Giới hạn tốc độ"; bộ đọc số đọc nhầm (4m, 4,2m thành 45) hoặc chưa quyết được, nên HUD hiện biển tốc độ không có số.
- `tools/speed_sign_synth.py`: thêm mẫu âm P.117 (hai tam giác trên/dưới), P.118 (tam giác trái/phải), P.115/P.116 ("10t", có hình xe tải). Train lại `models/speed_value.onnx` (train4, seed 41).
- `SignTracker`: khi có bộ đọc số (`requireSpeedValue`), biển tốc độ chỉ được xác nhận và hiện lên khi đã đọc ra số.
- Kết quả (`tools/eval_speed_value.py`, đã sửa: tsr17 đặt biển tốc độ ở lớp 0):
  - 200 biển chiều cao tổng hợp: trước sai 55% (18% ra số, 38% hiện biển không số), sau 0%.
  - 73 crop biển chiều cao thật (VNTS), 12–40 px: mỗi crop đọc ra số 5–24% trước, 0–4% sau.
  - 200 biển tốc độ tổng hợp: vẫn đọc đúng 100%.

## Cập nhật 08/11/2026 — video 50/60 fps phát đúng tốc độ, đọc số biển tốc độ ổn định hơn
- **Nhịp phát video test** (`CameraWorker.h`, `skipVideoFrames`): đọc fps của video (`CAP_PROP_FPS`). Video ≤ 30 fps phát theo fps của nó (video 25 fps trước bị phát nhanh 1,2 lần). Video > 30 fps vẫn xử lý 30 khung/s, nhưng bỏ qua (`grab`) fps/30 − 1 khung sau mỗi khung đọc (60 fps bỏ 1, 50 fps bỏ 2 trên 3), nên đi đúng thời gian thật (trước phát chậm một nửa). Đã kiểm tra trên laptop bằng video có in đồng hồ: 60 fps và 25 fps đều tiến 2,5 s mỗi 2,5 s thực.
- **Bỏ phiếu đọc số** (`SignTracker` trong `traffic_sign_engine.hpp`):
  - Phiếu của lần đọc khi bám biển (`follow`) tính theo thời gian, không theo khung: 0,5 phiếu mỗi 0,1 s. Ở 30 Hz (mặc định `ADAS_TSR_FOLLOW_HZ`), các lần đọc mờ 13–17 px của biển 120 từng quyết thành "10" trong 0,4 s.
  - Phiếu cũ mờ dần (`vote_tau_s` = 1 s): biển lớn dần, những lần đọc mới nhất (rõ nhất) quyết định.
  - Đo bằng `tsr_video` (mô phỏng nhịp Pi; detector trễ 450/700/1000 ms × 3 pha, `pi_upload_1204.mp4`): biển 120/100/80/60 hiện đúng 3/9/8/9 lần trên 9 (trước 0/9/8/9, cộng 1 lần hiện sai "10"). Không lần nào hiện sai số. Trên `signs_30fps.mp4`, bản mới còn đọc được biển 120 trên giá long môn mà bản cũ bỏ sót.

## Cập nhật 29/11: runtime thứ hai — ncnn

ONNX Runtime vẫn là runtime mặc định khi không có ncnn. Khi có, cả hai engine (`nanodet_engine.hpp`,
`traffic_sign_engine.hpp`) ưu tiên model ncnn: ncnn dùng kernel NEON viết tay cho Cortex-A72, còn
ONNX Runtime dựa vào MLAS chung.

- **File model:** `models/<tên>.ncnn.param` + `.bin` (FP32) và `<tên>_int8.ncnn.param` + `.bin`.
  Tạo lại bằng `tools/to_ncnn.py <model.onnx> <W>x<H> <out_base> [thư_mục_khung_hình]`
  (cần `pip install pnnx` và `ncnn2table`/`ncnn2int8`/`ncnnoptimize`, đặt `NCNN_BIN=` nếu không nằm trong PATH).
- **Mặc định dùng bản FP32.** INT8 của ncnn lượng tử kích hoạt theo lớp, không theo kênh như bản QDQ
  của ONNX Runtime, nên mất nhiều box hơn. Đo trên `test_chuan.mp4` (x86, cùng 30 s):

  | Runtime | Thời gian mỗi lần | Tổng số box | Xe trung bình/khung |
  |---|---|---|---|
  | ONNX Runtime FP32 | 30,1 ms | 506 | 17,45 |
  | ONNX Runtime INT8 | 17,8 ms | 471 | 16,24 |
  | ncnn FP32 | 21,4 ms | 491 | 16,93 |
  | ncnn INT8 | 19,3 ms | 398 | 13,72 |

  Giữ mọi lớp depthwise ở FP32 (điều `to_ncnn.py` tự làm) đưa ncnn INT8 từ 205 lên 398 box.
- **Biến môi trường:** `ADAS_NCNN=0` tắt hẳn đường ncnn và quay về ONNX Runtime;
  `ADAS_NCNN_INT8=1` chọn bản INT8 của ncnn thay vì FP32.
- **Build:** CMake tự tìm ncnn (`find_package(ncnn QUIET)`), truyền `-Dncnn_DIR=<prefix>/lib/cmake/ncnn`.
  Trên Yocto: `recipes-ml/ncnn/ncnn_20250503.bb`, `adas-app_1.0.bb` đã khai báo phụ thuộc.
- **Chưa đo trên Pi 4.** Các con số trên là x86; lợi thế của ncnn nằm ở NEON nên cần chạy lại
  `pi_bench_models.sh` trên Pi để chốt.

## Cập nhật 30/11/2026 — khung gốc 1280×720 cho biển báo và xe, bản 640 cho vạch làn

Trước đây app ép camera về 640×480 và mọi thứ chạy trên khung 640. Nay app lấy **khung gốc của chính camera**
(chế độ MJPEG lớn nhất mà camera cấp được ở ~30 fps; Logitech C270 là 1280×960 hoặc 1280×720, chỉ MJPEG mới
chở nổi qua USB 2.0) cho hai mạng nơ-ron, còn vạch làn, tracker, HUD, web stream dùng bản 640 (một lần resize
INTER_AREA, một lần đổi sang ảnh xám cho cả vòng).

- **Bắt camera** (`CameraWorker.h::bestMjpegMode` + `autoFindAndOpenGStreamer`): hỏi driver qua V4L2
  (`VIDIOC_ENUM_FRAMESIZES` / `FRAMEINTERVALS`) các chế độ MJPEG, chọn khung lớn nhất có ≥ 29 fps (không có thì
  lớn nhất ≥ 15 fps), log tất cả chế độ. `ADAS_CAM_SIZE=WxH` ép một cỡ cụ thể. Decoder thử lần lượt
  `v4l2jpegdec ! v4l2convert` (JPEG phần cứng Pi 4 + ISP đổi màu), `v4l2jpegdec ! videoconvert`, rồi `jpegdec` phần mềm
  (~20 ms/khung ở 720p); không được thì MJPEG 640×480 như cũ, rồi YUYV.
- **Video test** (`tryOpenVideoFile`): decode ở cỡ gốc của video, tối đa `ADAS_VIDEO_MAX_W` (1920). Cỡ video đọc qua
  header FFmpeg hoặc atom `tkhd`, không decode.
- **Vòng chính**: `full` = khung gốc (chỉ khi rộng hơn 640 và `ADAS_FULL_RES` ≠ 0), `frame` = bản 640 (INTER_AREA),
  `gray` = ảnh xám của bản 640, tạo một lần và đưa cho: đo ánh sáng, mask vạch (`laneMarkingMask` nhận ảnh xám),
  lịch sử khung cho optical flow (`FrameHistory::push` nhận ảnh xám), `CalibrationManager::step`, bộ dò xe cổ điển.
  Trước đây mỗi nơi tự đổi màu lại.
- **Xe** (`DualEnginePipeline::step(frame, full)` → `NanoDetEngine::infer(..., hi, farZoom)`): input mạng vẫn 320×320.
  Letterbox lấy pixel thẳng từ khung gốc (một lần INTER_AREA 4:1 thay vì hai lần). Inset xa (ô dưới letterbox quanh
  điểm tụ) cắt từ khung gốc với `ADAS_DET_FAR_ZOOM` (mặc định 2 = pixel 1280 nguyên bản): xe ở 100 m ~25 px thay vì
  ~13, đổi lại cửa sổ inset chỉ phủ nửa chiều rộng so với trước (±80 px của khung 640 quanh điểm tụ, tức ±11 m ở 100 m,
  ±5,7 m ở 50 m). `ADAS_DET_FAR_ZOOM=1` = hành vi cũ. Box trả về luôn theo pixel khung 640.
- **Biển báo** (`stepTrafficSigns(frame, full, perc)` → `TrafficSignRunner::submit(frame, tiles, t)`): input 640×224 của
  model được **ghép từ các ô (tile)** của khung, runner tự cắt/thu trên luồng riêng; box trả về theo pixel khung đưa vào.
  - Nguồn 640 px: một ô = dải cũ (toàn chiều rộng, tỷ lệ model, 1:1, 65 % trên chân trời). Không đổi gì.
  - Nguồn gốc 1280 px: **ô XA** 640×`ADAS_TSR_FAR_ROWS` (128) pixel 1:1 quanh chân trời (70 % trên, 30 % dưới), tâm ngang =
    điểm tụ + `ADAS_TSR_BAND_SHIFT` (0,10) chiều rộng — biển xa hai bên đường đều tụ về đó, biển 40 m ~25 px thay vì ~12;
    **ô GẦN** = toàn chiều rộng thu 1/2 vào 96 hàng còn lại, nằm phía trên và chồng lên nửa trên của ô xa — biển gần thì to
    và nằm cao. Hai ô phủ ~110 px trên đến ~20 px dưới chân trời (đơn vị khung 640; dải cũ phủ 146 trên / 78 dưới,
    phần dưới chân trời hầu như không có biển). Một lần chạy mạng nhìn cả hai; box ở vùng chồng được khử trùng theo IoU.
    Thử cắt một cửa sổ 640×224 đơn 1:1 thì biển gần (to, cao) lọt khỏi mép trên và mất — vì vậy mới ghép hai ô.
  - `SignTracker`, bộ đọc số, `follow()` chạy hoàn toàn trên pixel khung gốc; crop 32×32 của bộ đọc số và mẫu bám
    (patch) lấy thẳng từ khung gốc 1:1 dù biển được phát hiện ở ô nào; ngưỡng 12 px giữ nguyên (là số pixel thật của
    crop). Box chia cho k khi ra HUD / telemetry. Cổng ghép track (25 px) nhân theo k (`SignTracker::setPixelScale`).
    Khung follow 1,5 s và khung đưa cho runner là khung gốc **không copy** (buffer của `read()` mới mỗi khung, không ai
    ghi vào): ~120 MB chia sẻ ở 1280×720.
- **Video test**: mở lần đầu (`--src file.mp4`) cũng đi qua `tryOpenVideoFile` (decode phần cứng + caps kích thước) thay
  vì `cap.open` thuần. Kích thước video đọc từ header FFmpeg; OpenCV trên Yocto không có FFmpeg nên có thêm
  `mp4VideoSize()` đọc atom `tkhd` của MP4 (8 MB đầu và cuối file), đã đối chiếu đúng với FFmpeg trên 4 video.
- **Dashboard**: `tsr.tiles` trong telemetry = `[[x, y, w, h], ...]` (pixel khung 640) thay cho `tsr.band`; JS vẽ từng ô.
- **Log**: `ADAS_TSR_LOG=1` in từng phát hiện biển (lớp, điểm, box, cỡ pixel gốc) và mỗi lần biển / số trên HUD đổi.

Ước tính với C270 (HFOV ~49°, f ≈ 704 px ở khung 640): biển 0,7 m đạt 12 px (ngưỡng đọc số) ở ~41 m với khung 640,
~82 m với khung 1280; xe 1,8 m đạt 12 px ở ~106 m / ~211 m. Ống kính C270 mềm và nén JPEG mạnh nên chi tiết thật tăng
ít hơn 2 lần.

**Chưa đo trên Pi 4.** Cần kiểm tra trước khi tin: dòng log `MJPEG modes: ... -> dung WxH@fps` (C270: nếu driver
liệt kê 1280×960@30 thì app lấy nó, giữ nguyên góc nhìn dọc 4:3 của 640×480; nếu chỉ 1280×720 thì khung cắt ~25 %
chiều dọc và cần hiệu chỉnh lại chân trời), `gst-inspect-1.0 v4l2jpegdec`, dòng `[Loop] ... read x ms` (decode + resize)
và CPU của luồng `adas-fast`. Quay về hành vi cũ: `ADAS_FULL_RES=0` (vẫn bắt khung gốc, bỏ nó sau resize) hoặc
`ADAS_CAM_SIZE=640x480`.

### Lưu ảnh từng khung để xem lại (30/11/2026)

`ADAS_DUMP_DIR=1` lưu mỗi khung thành `frame_NNNNNN.jpg` (JPEG 90, kèm overlay: làn, chân trời, xe + khoảng cách,
biển + số) vào `~/Desktop/adas_frames_<ngày_giờ>/`; `ADAS_DUMP_DIR=/đường/dẫn` chọn thư mục khác. `ADAS_DUMP_EVERY=5`
lưu mỗi 5 khung; `ADAS_DUMP_RAW=1` lưu khung gốc của camera, không vẽ gì. Ghi file trên luồng riêng (`FrameDumper`),
hàng đợi 8 khung, đĩa chậm thì bỏ khung chứ không chặn vòng xử lý; tổng số đã lưu / bỏ qua in ra khi thoát.
Khung 640x360 nặng ~75 KB, 30 khung/s ≈ 2,2 MB/s ≈ 8 GB/giờ, chỉ bật khi cần. `ADAS_DET_LOG=1` in khoảng cách lúc mỗi
track xe xuất hiện lần đầu, `ADAS_TSR_LOG=1` in phát hiện biển.

### Mép capô (30/11/2026)

Bộ dò capô tự động (`CalibrationManager::hoodSample`, "hàng không đổi khi xe chạy") bị đánh lừa bởi táp-lô bóng phản
chiếu cảnh đang chuyển động: trên hai clip dashcam test nó cho 0,80–0,93H trong khi mép thật ~0,70H; clip đêm test_chuan
(đèn phản chiếu khắp táp-lô) cho 0,93H thay vì ~0,68H. Đã sửa một lỗi phụ (dòng phụ đề/đồng hồ in chìm ở đáy clip bị lấy
làm mép, 0,934H): phép tìm bước sáng dừng sau 4 hàng tĩnh hoàn toàn. `test_calib` vẫn đúng (0,823 so với 0,820).
**Tiêu chí mới (flow)**: `CalibrationManager::flowHoodSample/flowHoodEstimate`. Trên ảnh xám 320×180, mỗi dải 8 hàng
(bước 4) lấy tối đa 16 điểm góc, bám bằng Lucas–Kanade sang khung sau (mỗi 2 khung), đếm tỷ lệ khung mà trung vị dịch
chuyển dọc > 0,2 px đi **xuống**. Mặt đường trôi xuống đều đặn khi xe chạy; táp-lô và ảnh phản chiếu trên nó thì không
(phản chiếu mờ, ít điểm góc, dịch chuyển không nhất quán). Mức đường = tỷ lệ cao nhất trong 0,3H dưới chân trời; mép capô
= tâm dải đầu tiên (sau ≥ 2 dải đường) có tỷ lệ < 15 % mức đường, dải kế cũng vậy. Thiếu dữ liệu hoặc đường không có
vân (< 8 %) thì quay về tiêu chí cũ. Kết quả hiệu chuẩn lại từ đầu:

| Video | Cũ (hoạt động theo hàng) | Mới (flow) | Mép thật nhìn bằng mắt |
|---|---|---|---|
| signs_30fps | 0,84H | 0,667H | ~0,70H |
| pi_upload_1204 | 0,84H (mặc định, không tìm được) | 0,711H | ~0,74H |
| test_chuan (đêm) | 0,93H | 0,711H | ~0,68H |
| test_calib (tổng hợp, sự thật 0,820) | 0,823H | 0,800H | 0,820H |

Chi phí ~2 ms/khung x86 ở mỗi 2 khung, chỉ trong lúc hiệu chuẩn. `ADAS_FH_DEBUG=1` in bảng dải. Vẫn có `ADAS_HOOD=0.70`
để khóa mép capô bằng tay với camera lắp cố định (bộ hiệu chuẩn không đo và không ghi đè). Xem bằng `ADAS_DUMP_DIR=1`
(đường nét đứt cam "capo").

## Cập nhật 04/12/2026 — HUD: đồng hồ tốc độ tròn và biển báo (theo ảnh HUD mẫu)

Cột trái của HUD (14..270 × 50..320) làm lại theo dáng HUD sau thị trường: đồng hồ tròn,
số to ở giữa, biển giới hạn nằm trong chỗ hở dưới đáy. Cột đường bên phải giữ nguyên.

| Phần | Thiết kế |
|---|---|
| `qml/SpeedGauge.qml` (mới) | Cung 240° hở đáy, tâm (142, 204), bán kính 102, thang 0..160 km/h. Dải nền xám mỏng + vạch chia mỗi 10 km/h (dài hơn mỗi 20) vẽ một lần, khử răng cưa rồi ép về đúng màu nền (như `SignIcon.snapToPalette`). Cung tô từ 0 đến tốc độ rộng 14 px, màu theo `speedColor` (trắng / cam / đỏ khi quá giới hạn), vẽ không khử răng cưa nên vẽ lại rẻ trên Pi. Vạch đỏ đánh dấu giới hạn vừa đọc. |
| Số tốc độ | Bản 2 (04/12, sau khi bản 7 đoạn bị chê xấu): `qml/DialNumber.qml` vẽ số đứng DejaVu Sans Bold 88 px (cao 64) trên Canvas, khử răng cưa rồi ép về đúng màu (`qml/palette_snap.js`, tách từ SignIcon); căn giữa đồng hồ, 3 chữ số bị ép hẹp cho vừa 128 px. "km/h" 14 px trắng cố định ngay DƯỚI số (ảnh mẫu để trên, người dùng muốn dưới; đơn vị luôn trắng, yêu cầu 04/12). Vành mỏng 3 px màu ghost `colIdle` #181818 như biểu tượng tắt trên thanh trên (yêu cầu 04/12), vạch chia xám `#7B797B` bên trong (dài 12 mỗi 20 km/h, 6 mỗi 10), cung tô 11 px nằm NGOÀI vành, quét 290° từ 125°, cả đường đi của cung hiện mờ màu `colFrame` #282828 bên dưới (yêu cầu 04/12), màu theo mã của vạch làn: xanh lá `colSafe` khi dưới giới hạn, cam khi quá, đỏ khi quá ≥ 10 km/h; kim giới hạn là tam giác đỏ bên trong vành. (Phối màu 04/12: thử vành đỏ + vạch xanh dương + cung xanh lá bị chê không hợp, chuyển về khung trung tính, chỉ phần trạng thái có màu.) `SegmentDisplay`/`SevenSegmentDigit` không còn dùng trên HUD. |
| Biển giới hạn | 72 px trong chỗ hở dưới chữ km/h (102, 246). Vẫn nháy khi quá giới hạn ≥ 10 km/h. |
| Biển phụ | Bỏ hẳn (yêu cầu 04/12): HUD chỉ còn biển giới hạn tốc độ; `auxSign` của backend vẫn phát nhưng không vẽ. |
| Khoảng cách xe trước | Bỏ dãy vạch cự ly (yêu cầu 04/12). Số 70 px (cao 51) cùng kiểu chữ với tốc độ, giữa làn ở đáy hình đường, căn tim đường x 374 (322..426 × 242..297); dưới số là "m" 17 px trắng cố định và sai số ±n 13 px xám mờ. Vạch tim đường gần nhất (z 1.0..1.25) chỉ bỏ khi đang hiện số. Vị trí gần nhất của hình xe nâng từ z 1.07 lên 1.3 (`barZ`) để đáy xe dừng ở y 238, trên số. Không có xe trước: không hiện gì, vạch tim đường vẽ đủ cả đoạn gần nhất (yêu cầu 04/12). |
| Hình đường | Vẽ thẳng, không uốn theo `roadBend` nữa (yêu cầu 04/12): khi cong, vạch làn trái đè lên số khoảng cách. Backend vẫn phát `roadBend`; muốn vẽ lại xem chú thích tại `bend` trong Main.qml. |
| Chiều sâu đường | Thử nấc ngang qua làn: không tạo chiều sâu, bỏ. Thay vào đó hạ điểm tụ từ y 14 (trên mép màn) xuống y 120 trong màn (`roadYh`), đường dừng ở y 130 (`roadTop`), phần trên đen như bầu trời; vạch tim đường chỉ vẽ tới z 8 (yêu cầu 04/12). Xe trước xa nhất (z 2.9) giờ ở y ≈ 187. |
| Căn lại 04/12 ("đỡ trống màn hình", "chưa kín lắm") | Đồng hồ: tâm (142, 194), r 126, cách mép cột 2 px, dưới thanh trên 18 px; số 100 px, "km/h" y 231, biển 70 px tại (107, 249). Chân trời y 76 (`roadYh`), đường dừng y 86, làn xuất phát từ hai góc dưới cột phải (`roadHW0` 104). |
| Cân hai cột 04/12 ("đồng hồ hơi to, cái kia hơi nhỏ") | Cột trái thu còn 14..238: đồng hồ tâm (126, 196), r 110, số 90 px, biển 66 px tại (93, 250). Cột đường mở rộng 240..480: tim đường `roadX` 360, `roadHW0` 119 (vạch từ hai góc dưới), số khoảng cách căn x 360. |
| Bố cục lại 04/12 (giữ nguyên component, chỉ đổi vị trí/kích thước) | Đồng hồ tâm (124, 182), r 112 (y 70..294): số 88 px tại y 140..208, "km/h" y 210, biển 64 px tại (92, 252), các phần có khoảng thở thay vì dính nhau. Cột đường 244..480: `roadX` 362, `roadHW0` 114, chân trời y 80. Sửa lỗi xe trước gần nhất đè số khoảng cách: `barZ` 1.3 → 1.45 (đáy xe y 235, số bắt đầu y 242). |
| Bố cục 3 (người dùng chọn "đồng hồ ở giữa") | Đồng hồ to giữa màn: tâm (208, 184), r 118, số 96 px y 139, "km/h" y 215, biển 66 px tại (175, 252). Hình đường nhỏ ở cột phải 336..476: `roadX` 406, `roadHW0` 62, đáy đường `roadY0` 236, vạch làn 10 px; khoảng cách 56 px nằm DƯỚI đường tại y 246, "m ±n" bên dưới; vạch tim đường luôn vẽ đủ; `barZ` 1.2 + 0.45 i. Bản hai cột trước đó: `adas-app_backup_20261204_hud/Main.qml.two_columns`. |
| Quay về hai cột (04/12, người dùng: bố cục 3 lệch, trống bên trái) | `qml/Main.qml` khôi phục từ `Main.qml.two_columns`: đồng hồ trái tâm (124, 182) r 112, đường phải 244..480, khoảng cách 70 px trong làn. ĐÂY LÀ BẢN HIỆN HÀNH. Bố cục 3 lưu ở `adas-app_backup_20261204_hud/Main.qml.dial_centre`. |
| Kiểm tra lúc khởi động | Cung tô quét lên/xuống cùng các chữ số (`bootLevel / 7`). |
| Không có tốc độ (chưa có OBD) | Ô số để trống, không còn gạch ngang (yêu cầu 04/12); cung tô trống, "km/h" và biển vẫn hiện. |
| Mép số răng cưa | Do bước ép màu (mỗi điểm mép chỉ sáng/tắt theo ngưỡng 50 %). Cờ `--smooth` tắt ép màu cho số, vành, vạch chia và biển, giữ khử răng cưa. Mặc định vẫn ép màu vì màn TN nhòe tông trung gian; cần thử cả hai trên Pi (`adas-launch.sh` thêm `--smooth` nếu màn thật chấp nhận được). |
| Chụp thử trên máy bàn | `--screenshot <png> [--shot-at <ms>]` cùng `--mock`: lưu HUD rồi thoát. Chạy với `QT_QPA_PLATFORM=offscreen QT_QUICK_BACKEND=software` (không cần màn hình; laptop không có qmlscene, dùng một runner nhỏ gọi `QQmlApplicationEngine`). |

Màu giữ quy ước cũ của bảng (một màu một nghĩa): cung tô và số trắng, cam/đỏ khi quá giới hạn;
không dùng cung đỏ thường trực và vạch xanh lam như ảnh mẫu. Chưa chạy trên Pi và bản TN:
cần xem dải nền xám `#7B797B` và cung tô có nhòe ở mép không.

### Nạp lên Pi 04/12/2026
- `deploy_fast.sh` / `deploy_to_pi.sh` + `pi_net.sh` (chuyển sang Wi-Fi "pi4" 192.168.4.1 rồi tự về; đặt `HOME_CON=TEN_WIFI_NHA` nếu mạng nhà không phải "TEN_WIFI_NHA"). Binary chéo mới 57 MB vì ncnn liên kết tĩnh.
- Binary cần `libgomp.so.1` (OpenMP của ncnn) mà image cũ trên Pi không có: đã chép tay từ `build/tmp/sysroots-components/cortexa72/gcc-runtime/usr/lib/` vào `/usr/lib` trên Pi và thêm `libgomp` vào `RDEPENDS` của `adas-app_1.0.bb` cho lần flash sau.
- `main_qt.cpp`: biến `ADAS_QML_DIR` (adas-launch.sh đặt `/opt/adas/qml` khi có Main.qml ở đó) cho app nạp HUD từ file; `deploy_to_pi.sh` chép cả `qml/*.js`. Từ nay sửa HUD chỉ cần chép QML và `systemctl restart adas`, không cần bitbake.
- Xem HUD thật không cần máy ảnh: `ssh root@192.168.4.1 cat /dev/fb-lcd > fb.raw` (RGB565 480×320) rồi đổi sang PNG bằng PIL.
- `touch /opt/adas/smooth` trên Pi bật `--smooth` (giữ khử răng cưa) để so với mặc định ép màu.

## Cập nhật 05/12/2026 — Trang cài đặt thông số xe (cảm ứng)

| Hạng mục | Nội dung |
| --- | --- |
| Mở trang | Nhấn giữ ~0,8 s ở bất kỳ đâu trên HUD khi xe đứng yên (tốc độ 0 hoặc chưa có OBD). Đang chạy thì không mở. `--settings` mở sẵn khi thử trên máy tính. |
| Thông số | **Camera → đầu xe** 0..4,00 m, bước 0,05; **Bề rộng xe** 1,20..2,60 m, bước 0,01. Nút −/+ 96×64, giữ để chạy nhanh. LƯU / HỦY. |
| Lưu ở đâu | `/var/lib/adas/vehicle.json` (đổi bằng env `ADAS_VEHICLE_CFG`), ghi kiểu tmp + fsync + rename. Đọc khi khởi động, áp dụng ngay không cần khởi động lại. |
| Dùng trong tính toán | Camera → đầu xe: khoảng cách xe trước hiển thị và các mức FCW (18/10 m, 6/3,5 m, headway 0,8 s) tính theo **khe hở trước đầu xe** = cự ly từ camera − giá trị này (`VehicleTracker::setFrontOffset`). Mặc định 0 = như trước (tính từ camera). Bề rộng xe: nửa bề rộng cho lề tới vạch làn (`LaneDetector::setCarHalfWidth`), mặc định 1,84 m = 2 × 0,92 cũ. |
| Web dashboard | Thanh trượt "camera → đầu xe" (`/api/calibration/front_offset`) trước đây chưa được nối; nay đọc/ghi cùng giá trị. |
| File | `qml/VehicleSettings.qml` (mới, có trong qrc), `qml/Main.qml` mục 3.7, `CameraWorker.h` (`frontOffset()`, `carWidth()`, `setVehicle()`), `vehicle_tracker.hpp`, `lane_detector.hpp`. Bản trước: `../adas-app_backup_20261205_vehicle/`. |
| Hai trang thiết lập trước màn ADAS (05/12, thay trang đơn ở trên) | `qml/SetupWizard.qml` (thay `VehicleSettings.qml`): trang 1 "Gắn camera đúng chỗ" (3 gạch đầu dòng + hình kính lái), trang 2 "Thông số xe" (thanh trượt + nút −/+ cho Camera → đầu xe 0..3,00 m và Bề rộng xe 1,40..2,40 m, hình xe có mũi tên kích thước). Hiện khi khởi động cho tới khi đã lưu một lần (`adasWorker.vehicleConfigured()`), chưa từng đặt thì gợi ý 1,60 m; nhấn giữ HUD khi đứng yên mở lại trang 2. Thử trên máy tính: `--setup` (thêm `--setup-page2`). Bố cục theo ảnh onboarding người dùng gửi, lời và hình tự làm. Đã build và chạy bản x86 (`build-x86/adas_pi4 --src test_chuan.mp4`, `ADAS_VEHICLE_CFG=~/claude_scratch/adas_vehicle.json`); CHƯA nạp lên Pi (Pi còn trang đơn). |
| Trình tự khởi động (05/12): logo → 2 trang thiết lập → HMI | `qml/LogoSplash.qml` (mới, trong qrc): biểu tượng hai vạch làn hội tụ + vạch tim đường trong vòng đồng hồ hở, chữ "ADAS", thanh tiến trình; hiện 2,5 s, chạm để bỏ qua. Xong thì mở hai trang thiết lập nếu chưa lưu thông số, rồi HMI bắt đầu kiểm tra đèn (`introDone` chặn bộ đếm `bootStep`). `--no-logo` bỏ logo; với `--screenshot` logo không hiện trừ khi thêm `--logo` (giữ nguyên mốc thời gian chụp). `adas-splash.rgb565` đổi thành hình logo (bản HUD cũ: `../adas-app_backup_20261205_vehicle/adas-splash.rgb565.hud`). Đã chạy đúng trong app x86; bản Pi đã build nhưng CHƯA nạp (Pi tắt). |
| Cảm ứng trên Pi | Chưa bấm được (05/12). IRQ ads7846 có tăng, app đã mở `/dev/input/event0`; overlay `piscreen,rotate=90` chỉ có `ti,swap-xy` → nghi lệch/đảo trục. Cần ghi tọa độ thô khi chạm 3 góc (`evtest /dev/input/event0`) rồi đặt `QT_QPA_EVDEV_TOUCHSCREEN_PARAMETERS`. |
| Ảnh boot = logo (05/12) | Ảnh boot KHÔNG bỏ mà thay bằng logo của người dùng (khiên + hai vạch làn + cung cảm biến, cyan `#00E3FF` trên ô `#002936`). `LogoSplash.qml` vẽ lại logo đó + chữ "ADAS" + thanh tiến trình; `adas-splash.rgb565` là chính màn này với thanh rỗng nên từ lúc bật nguồn tới khi app lên không đổi hình. |
| Cảm ứng: đảo trục X (05/12) | Một lần chạm ghi được X thô 892/4095 khi bấm vùng bên phải → X bị ngược. `adas-launch.sh` thêm `invertx` vào `QT_QPA_GENERIC_PLUGINS=evdevtouch:…`; ghi đè bằng file `/opt/adas/touch_opts` (`-` = không tham số). Chờ người dùng xác nhận. |
| Nhiễu màu trên trang thiết lập (05/12) | Nguyên nhân: chữ `Text` và hình vẽ được làm mượt (điểm ảnh pha màu ở mép) cùng các mảng xám `#181818` → lốm đốm màu trên màn TN. Sửa: `qml/SnapText.qml` (chữ vẽ trên Canvas rồi ép về đúng một màu), hình vẽ ép về bảng màu bằng `palette_snap.js` (phải có màu đen trong bảng), bỏ mảng xám, chỉ còn viền. Áp dụng cho `SetupWizard.qml` và `LogoSplash.qml`; `--smooth` tắt chế độ này. Ảnh framebuffer trên Pi chỉ còn 5 màu thuần. |
| Chữ bị cắt / tràn khung trên Pi (05/12) | Font của Canvas trên Pi rộng hơn số đo `TextMetrics` → chữ cuối dòng bị cắt, đoạn ghi chú thành 4 dòng tràn khung. `SnapText` nay rộng hơn số đo 25 % và vẽ theo `halign` (left/center/right); các câu ghi chú rút ngắn, khung 62 px. (Cách "đo rồi đặt lại width" làm mất hết chữ một dòng trên Pi, không dùng.) |
| Thứ tự khởi động chốt (05/12) | Mỗi lần khởi động: logo → trang 1 → trang 2 → HMI (không còn bỏ qua hai trang sau lần lưu đầu; `--no-setup` để bỏ qua khi thử). Logo giữ 3 s tính từ khung hình đầu tiên thực sự hiện (`frameSwapped`), vì trên Pi bộ đếm cũ hết giờ trước khi có hình. Đã kiểm trên Pi bằng chụp LCD mỗi giây. Cảm ứng với `invertx` hoạt động: người dùng đã lưu được `vehicle.json`. |
| Hiệu chỉnh cảm ứng (05/12) | Chỉ một phần ô nút ăn chạm vì ADS7846 khai dải 0..4095 trong khi vùng nhìn thấy chỉ trải X 350..3770, Y 515..3560 (đo bằng chạm góc: TL 3718/609, TR 410/569, BL 3686/3486). `main_qt.cpp: applyTouchCalibration()` ghi dải thật vào thiết bị bằng `EVIOCSABS` trước khi Qt mở nó; `adas-launch.sh` xuất `ADAS_TOUCH_CAL` (ghi đè: `/opt/adas/touch_cal`, `-` = tắt). Log trên Pi: "Touch calibration … applied". |
| Hiệu chỉnh cảm ứng lần 2 bằng dấu + (05/12) | Dải ước lượng từ chạm góc lệch 20–40 px (ngón tay không tới được góc thật). Trang dịch vụ `qml/TouchTargets.qml`: trên Pi `touch /opt/adas/touch_test` rồi restart → hiện 4 dấu + tại (60,60) (420,60) (60,260) (420,260), ghi tọa độ thô bằng `evtest /dev/input/event0`. Kết quả: X thô 3460 / 648, Y thô 796 / 2981 → `TOUCH_CAL="179,3929,140,3637"` trong `adas-launch.sh`. Xong thì xóa `/opt/adas/touch_test`. |
| Khoảng cách tối thiểu theo Điều 11, Thông tư 38/2024/TT-BGTVT (05/12) | `vehicle_tracker.hpp`: `vnMinGapM()` — 60 km/h: 35 m; trên 60 đến 80: 55 m; trên 80 đến 100: 70 m; trên 100: 100 m; dưới 60 km/h luật không ấn định số mét nên giữ các mức cũ (18 m / 10 m / headway 0,8 s). Khi có tốc độ OBD và khoảng hở tới xe trước (tính từ đầu xe) nhỏ hơn mốc luật → FCW mức 1. `Params::vn_min_gap=false` để tắt. `LeadOutput::min_gap_m` mang mốc hiện tại. Mới build và thử hàm trên laptop, chưa nạp Pi, chưa chạy với OBD. |
| Biển báo chỉ dùng ảnh gốc (05/12, thử nghiệm) | `ADAS_TSR_NATIVE` (mặc định 1): trên khung gốc, đầu vào mạng biển báo là MỘT cửa sổ 640×224 tỷ lệ 1:1, các cửa sổ phủ bề ngang luân phiên mỗi lần chạy (2 cửa sổ với 1280 px). `ADAS_TSR_NATIVE=0` = cách cũ (ô xa 1:1 + ô gần thu nhỏ 1/2 trong cùng một đầu vào). Thử trên laptop với video phố 720p 62 s: cách mới 35 lần phát hiện / 4 lần đổi biển trên HUD, cách cũ 53 / 8. Hai video thử không có biển tốc độ nên chưa đánh giá được việc đọc số. Chưa nạp Pi. |
| Mạng biển tốc độ SpeedSignNet (06/12) | `models/ssn_1280x224[_int8].onnx` + `ssn_verify[_int8].onnx`: mạng 14 nghìn tham số tìm tâm biển tốc độ trên cả dải 1280×224 ảnh gốc, mạng xác nhận 28×28 loại khung giả (`traffic_sign_engine.hpp`: `decodeHeat()`). Tự bật khi có file; `ADAS_TSR_SPEEDNET=0` quay về YOLO 17 lớp; `ADAS_TSR_PROP` (0,12), `ADAS_TSR_VERIFY` (0,50). Khi bật: CHỈ còn biển tốc độ, nhịp chạy 100 ms / 50 ms. tsr21 val: 91,1 % biển, 57 khung sai (YOLO 88,3 % / 61). Pi 4, 2 luồng: 22,9 ms + 0,38 ms mỗi ô xác nhận (YOLO 1280×224: 238 ms). Video `pi_upload_1204.mp4` trên laptop: hiện đúng 120/100/80/60. Huấn luyện: `tools/ssnet/` (thầy YOLO dạy mạng nhỏ), chi tiết `BAO_CAO_TOI_UU_33MS.md`. Model INT8 nhận ảnh 8-bit; luồng biển báo chạy SCHED_FIFO 1 (`ADAS_TSR_RT=0` tắt), 3 luồng trên nhân 0+2+3; `ADAS_TSR_TIMES=1` in thời gian từng bước. Đã nạp Pi 06/12: trong ứng dụng đầy đủ, trung vị 27,9 ms một lần, chậm nhất 31,6 ms (đo bằng video, chưa có camera); mạng xe chậm đi 165 → khoảng 185 ms. |

## Cập nhật 08/12/2026 — bỏ hẳn nhận diện biển báo, chia lại nhân CPU

Phần nhận diện biển báo đã được gỡ khỏi ứng dụng (các mục phía trên nói về biển báo, TSR, SpeedSignNet,
`ADAS_TSR_*` chỉ còn giá trị lịch sử):

- Mã: xoá `traffic_sign_engine.hpp`, toàn bộ phần TSR trong `CameraWorker.h`, các thuộc tính
  `hasSign / signCode / signName / signType / speedSign / auxSign / speedValue` của `adasBackend`.
- HUD: xoá `qml/SignIcon.qml`, biển giới hạn dưới đồng hồ, kim giới hạn trên vành và màu cảnh báo
  vượt tốc (số tốc độ luôn trắng, cung luôn xanh). Bố cục còn lại giữ nguyên.
- Web: bỏ ô "Biển báo", lớp vẽ biển, dòng "Suy luận YOLO11n (biển)"; telemetry không còn
  `signs / sign / speedSign / speedValue / tsr`.
- Mô hình và công cụ: xoá `models/tsr_640x224*`, `ssn_*`, `speed_value.onnx`, `tools/ssnet/`,
  `tools/*speed_value*.py`, `tools/speed_sign_synth.py`, `pi_sign_demo.sh`, `pi_test_tsr.sh`.
- Bản trước khi gỡ: `../adas-app_backup_20261208_truoc_bo_bien/`; trên Pi:
  `/usr/bin/adas_pi4.before_no_tsr`, `/etc/adas/adas.env.before_no_tsr`.

### Chia nhân mới (đo trên Pi 4, video 1280 px, không gắn camera, mỗi lượt 30 s)

| Cấu hình | Vòng chính | Mỗi khung (flow) | NanoDet | Bận nhân 0/1/2/3 |
|---|---|---|---|---|
| Trước: có biển báo (xe 1 luồng nhân 2, biển 3 luồng 0+2+3) | 16,9 FPS | 50,4 ms (20,2) | 177 ms · 4,4 lần/s | 63/100/80/28 % |
| Bỏ biển, xe 1 luồng nhân 2 | 19,3 FPS | 47,5 ms (19,9) | 144 ms · 4,9 lần/s | 54/100/72/1 % |
| **Xe 2 luồng nhân 2+3, `ADAS_CV_THREADS=0` (đang dùng)** | **19,1 FPS** | 48,5 ms (20,1) | **98 ms · 9,4 lần/s** | 57/100/72/72 % |
| Xe 3 luồng nhân 0+2+3 | 18,6 FPS | 50,0 ms (21,2) | 99 ms · 9,2 lần/s | 55/100/74/73 % |
| Xe 1 luồng nhân 2, luồng từng khung trên nhân 1+3 | 19,0 FPS | 48,4 ms (20,4) | 146 ms · 4,9 lần/s | 25/32/72/100 % |

- Nhân 0: Qt/HUD, web, giải mã. Nhân 1: luồng xử lý từng khung. Nhân 2+3: NanoDet INT8 2 luồng.
- `/etc/adas/adas.env`: `ADAS_AI_CORES=2,3`, `ADAS_DET_THREADS=2`, `ADAS_CV_THREADS=0`.
- Ở bước này vòng chính còn bị chặn ở ~19 FPS bởi luồng từng khung (~48 ms/khung, trong đó optical
  flow ~20 ms); xem mục tách ego-motion bên dưới.
- Biến mới để thử nghiệm (mặc định như cũ): `ADAS_FAST_CORES` (nhân của luồng từng khung, mặc định 1),
  `ADAS_DEC_CORES` (nhân của luồng giải mã video/camera, mặc định 0,1).
- Chưa đo với camera thật (Pi lúc đo không gắn camera).

### Tách ego-motion (optical flow) ra luồng riêng — 08/12/2026

Phần optical flow nặng là ego-motion (`ego_motion.hpp`, hai lượt LK mỗi khung), không phải việc đẩy box
xe về khung hiện tại (`box_flow.hpp`, ~1 ms, vẫn ở luồng từng khung). `EgoWorker` trong `CameraWorker.h`
chạy ego-motion trên luồng `adas-ego`: luồng từng khung chỉ gửi ảnh xám nhỏ và đọc kết quả mới nhất
(trễ một khung). Khi luồng ego chưa kịp, khung chờ cũ bị thay bằng khung mới.

| Cấu hình (Pi 4, video 1280 px, không camera) | Vòng chính | Mỗi khung | Ego | NanoDet |
|---|---|---|---|---|
| Chưa tách (`ADAS_EGO_THREAD=0`) | 19,1 FPS | 48,2 ms | trong luồng chính ~20 ms | 97 ms · 9,3 lần/s |
| Ego trên nhân 0 | 22,6 FPS | 35,2 ms | 34 ms | 103 ms · 7,3 lần/s |
| **Ego trên nhân 3, NanoDet 2 luồng 2+3 (đang dùng)** | **27 FPS** | 31 ms | 24 ms | 125 ms · 6,7 lần/s |
| Ego riêng nhân 3, NanoDet 1 luồng nhân 2 | 29,5 FPS | 30,1 ms | 20 ms | 148 ms · 5,6 lần/s |

- `/etc/adas/adas.env` thêm `ADAS_EGO_CORES=3`. Dòng `[Loop]` in thêm `ego thread X ms, skipped N`.
- Bận nhân 0/1/2/3 ở cấu hình đang dùng: khoảng 76/99/87/80 %.
- Chưa đo với camera thật, chưa chạy thử trên đường.

### Dưới 33 ms một khung: tách phần dò mép capô — 08/12/2026

`ADAS_PROF=1` in thêm dòng `[Prof]` (thời gian từng phần của luồng từng khung). Trên Pi, trong 31 ms xử lý
mỗi khung có 23 ms là bước tự hiệu chuẩn, và 20 ms trong đó là dò mép capô bằng optical flow
(`flowHoodSample`: 44 lần tìm góc + LK trên ảnh 320×180, ~40 ms, chạy cách khung). Vạch làn chỉ ~4,5 ms.

Phần này giờ chạy trên luồng `adas-hood` (ưu tiên thấp, `nice 10`), ghim vào nhân 1 để dùng thời gian rảnh
của chính luồng từng khung. Mỗi mẫu vẫn là cùng một cặp ảnh cách nhau 2 khung; khi luồng bận, cặp đang chờ
bị thay (ít mẫu hơn, cách đo mỗi mẫu không đổi). Trên laptop kết quả mép capô trùng với bản cũ (0,711H).

| Cấu hình (Pi 4, video 1280 px, không camera) | Vòng chính | Đọc + xử lý 1 khung | NanoDet | Dò capô |
|---|---|---|---|---|
| Trước (dò capô trong luồng chính) | 27,5 FPS | 4,2 + 31,6 = 35,8 ms | 125 ms · 6,8 lần/s | mọi mẫu |
| Luồng riêng trên nhân 0+2+3 | 30 FPS | 7,0 + 14,1 ms | 173 ms · 5,2 lần/s | 120 ms, bỏ 14/31 |
| Luồng riêng trên nhân 0 | 29,9 FPS | 9,1 + 16,3 ms | 143 ms · 6,3 lần/s | 74 ms, bỏ 4/30 |
| **Luồng riêng trên nhân 1 (đang dùng)** | **30 FPS** | **5,5 + 13,1 = 18,6 ms** | 130 ms · 6,5 lần/s | 81 ms, bỏ ~5/30 |

- 30 FPS là nhịp của video nguồn; mỗi khung còn dư khoảng 14 ms.
- `/etc/adas/adas.env` thêm `ADAS_HOOD_CORES=1`; `ADAS_HOOD_THREAD=0` = chạy trong luồng chính như cũ.
- Bận nhân 0/1/2/3: khoảng 80/100/87/83 %; nhiệt độ lúc đo 64–66 °C.

### Video thử dạng MJPEG — 08/12/2026

`tryOpenVideoFile` nhận tệp MP4/MOV chứa Motion JPEG (`mp4IsMjpeg`) và giải mã bằng `jpegdec` phần mềm.
Tạo tệp: `ffmpeg -i clip.mp4 -an -c:v mjpeg -q:v 4 -pix_fmt yuvj420p -f mov clip_mjpeg.mp4` (36 s 720p: 91 MB
so với 21 MB H.264). Pi 4, cùng nội dung, 2 lượt mỗi dạng:

| Dạng | Vòng chính | Đọc + xử lý | Bận nhân 0 | Luồng dò capô |
|---|---|---|---|---|
| H.264 (`avdec_h264`) | 29,9 FPS | 4,4 + 14,2 ms | 78–82 % | 82 ms, bỏ 6/30 |
| MJPEG (`jpegdec`) | 30 FPS | 3,8 + 11,3 ms | 46–63 % | 57 ms, không bỏ |

### Trang cài đặt tự đóng, âm cảnh báo, bản HUD mới chờ duyệt — 08/12/2026

- **Trang cài đặt không chặn HUD nữa** (`qml/SetupWizard.qml`): tự đóng, không ghi gì, khi OBD báo tốc độ > 0
  hoặc sau 30 s không ai chạm (`--setup-idle <ms>`, 0 = tắt). Thứ tự logo → trang 1 → trang 2 → HUD giữ nguyên.
- **Âm cảnh báo** (`beeper.hpp`, luồng `adas-beep`): va chạm = bíp dồn 1900 Hz; lệch làn = 2 bíp 1200 Hz, lặp
  1,6 s; chú ý = 1 bíp 880 Hz. Phát qua ALSA `default`, nạp `libasound` lúc chạy (dlopen). Pi hiện
  **im lặng**: image đặt `dtparam=audio=off`, chưa có loa. Biến: `ADAS_SOUND=0`, `ADAS_SOUND_DEV`,
  `ADAS_SOUND_VOL`, `ADAS_SOUND_TEST=1`.
- **HUD thiết kế lại** (`qml/Main.qml` + `qml/hud_draw.js` + `qml/Ubuntu-B.ttf`, đã nạp lên Pi): thanh trên dạng
  dải bo tròn (Wi-Fi, Bluetooth | cảnh báo | AI, camera), vòng tốc độ bên trái, thẻ đường bên phải (làn, xe trước,
  khoảng cách). Bỏ xi nhan. Ba canvas, mỗi cái chỉ vẽ lại khi dữ liệu của nó đổi, tối đa 80 ms/lần. Bản cũ:
  `../Main.qml.before_redesign_20261208`, trên Pi `/opt/adas/qml.before_redesign`. Pi (clip MJPEG): 30 FPS,
  nhân 0 bận 67 %. Bản phác để so: `qml/HudConcepts.qml`, `qml/HudPro.qml`.

### Cài đặt, nhắc hiệu chỉnh — 08/12/2026 (tối)

- **Nút bánh răng** ở cuối thanh trên mở `qml/SettingsPage.qml`: Âm cảnh báo, Cảnh báo lệch làn (bật/tắt, lưu trong
  `vehicle.json`: `sound_on`, `lane_warning_on`), Thông số xe (trang 2 của phần lắp đặt), Hiệu chỉnh lại camera
  (chạm hai lần để xác nhận; `CameraWorker::recalibrate()`). Trang tự đóng khi xe lăn bánh hoặc sau 30 s không chạm.
- **Hiệu chỉnh**: vạch tiến độ màu cam giữa thanh trên và hai thẻ; lần đầu thấy hiệu chỉnh chạy sau khi vào HUD
  hiện dòng "Vui lòng chạy trên 30 km/h để hiệu chỉnh" 8 s (ngưỡng thật: `min_speed_kph = 30`).
- Sắp va chạm chỉ còn khung đỏ ngoài; bỏ hai gạch ngang trong thẻ đường; vòng tốc độ nằm trong thẻ cùng cỡ thẻ đường.
- Kiểm tra trên LCD thật bằng chế độ giả lập (`touch /opt/adas/mock`): 64 khung, màu phẳng đúng từng điểm ảnh RGB565.
  Sửa: xe trước giữ màu cảnh báo khi mờ dần; mất camera/AI thì không vẽ xe trước.

### HUD: nét cứng cho tấm nền TN, căn hàng — 08/12/2026 (đêm)

- **Hết lem màu**: ba canvas của HUD vẽ với `antialiasing: false`; mọi chữ số là `SnapText` (thêm thuộc tính
  `family`), trang Cài đặt và dòng nhắc dùng `PixRect` + `SnapText`. Ảnh chụp bộ nhớ màn hình trên Pi chỉ còn các màu
  chuẩn. `--smooth` (hoặc `/opt/adas/smooth`) giữ khử răng cưa cho màn hình máy tính.
- **Thanh trên**: 6 biểu tượng đậm cách đều 79 px (Wi-Fi, Bluetooth, cảnh báo, AI, camera, bánh răng trắng), không còn
  vạch ngăn và chữ phần trăm (tiến độ hiệu chỉnh là vạch cam dưới thanh).
- **Căn hàng**: vòng tốc độ (tâm 123,179, r 88) có đỉnh và hai đầu cung trùng hàng với đỉnh và đáy làn; chân chữ
  "km/h" nằm đúng hàng đáy làn (hàng 243, đo trên LCD). Đơn vị màu trắng.
- Bỏ dòng "Xem lại: nhấn giữ màn." ở trang lắp đặt 1. Pi, clip MJPEG: 30 FPS, nhân 0 bận 59 %.

### Cảm ứng, logo, bỏ dữ liệu giả — 08/12/2026 (khuya)

- **Lỗi cảm ứng**: linuxfb tự mở thiết bị cảm ứng lần thứ hai (không có `inverty`), mỗi lần chạm sinh thêm một điểm
  đối xứng theo chiều dọc, đôi khi điểm sai thắng. `adas-launch.sh`: `QT_QPA_FB_DISABLE_INPUT=1`. Đo 10 lần mở/đóng
  trang Cài đặt bằng chạm giả lập: 5/10 → 10/10. Chạm giả lập: `pi_tap.sh X Y` (chép lên Pi, ghi sự kiện vào
  `/dev/input/touch-lcd`).
- **HUD hiện xe trước tới 90 m** (trước là 80 m) cho khớp tầm của bộ theo dõi (`max_range_m`). Mốc 100 m của Điều 11
  (trên 100 km/h) vì thế chỉ cảnh báo được với xe trong 90 m.
- **Logo**: bỏ thanh tiến trình ở `LogoSplash.qml` và trong ảnh khởi động `adas-splash.rgb565`.
- **Đã xoá toàn bộ dữ liệu giả** (`--mock`, `--mock-fast`, `--mock-tour`, tệp `/opt/adas/mock*`) khỏi `Main.qml` và
  `adas-launch.sh` theo yêu cầu. Bản còn mã giả lập: `~/claude_scratch/Main.qml.with_mock_20261208`.
