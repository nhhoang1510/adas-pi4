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
- `twinlitenet_engine.hpp`: tên I/O tự động, auto-swap, int64/sigmoid.
- `nanodet_engine.hpp`: `setConfThreshold()`, log ORT mức ERROR.
- `dual_engine_pipeline.hpp`: horizon = calibration; ngưỡng NanoDet ban đêm 0.20 (ngày 0.30).
- `vehicle_tracker.hpp`: sửa lỗi biên dịch; include lane_detector.
- `CameraWorker.h`: làn = AI mask OR mask kinh điển; lọc detection; debug view trên web.
- `tools/adas_lab.py`: chạy toàn bộ pipeline trên laptop, kiểm tra model.

## Cách kiểm tra trên laptop (làm trước khi flash Pi)
```bash
pip install onnxruntime opencv-python numpy
# 1. Xem I/O model + tìm tiền xử lý đúng cho TwinLiteNet
python3 tools/adas_lab.py info --twin twinlitenet.onnx --nanodet nanodet.onnx --video test.mp4
# 2. Chạy pipeline -> video có chú thích + gợi ý horizon
python3 tools/adas_lab.py run --video test.mp4 --nanodet nanodet.onnx --twin twinlitenet.onnx \
        --out out.mp4 --write-calib
```
Video ra: mask vạch (xanh lá), làn trái/phải (đỏ/xanh dương), horizon (vàng), capo (cam), ô BEV + cửa sổ tìm kiếm ở góc phải.

## Biến môi trường mới (Pi)
| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `ADAS_DEBUG_VIEW` | 1 | Vẽ mask + BEV + box thô lên stream web (0 = tắt, tiết kiệm ~1–2 ms) |
| `ADAS_CLASSIC_LANES` | 2 | Chạy bộ trích vạch kinh điển mỗi N frame (0 = chỉ dùng AI) |
| `ADAS_DET_LOG` | — | Đặt bất kỳ giá trị: in lý do giữ/loại từng box mỗi 2 s |

Telemetry thêm: `lanePts` [trái, phải], `laneSrc` (CV / AI / AI+CV), `detFilter` [vào, giữ].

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
3. **Vùng đường đi được của TwinLiteNet** (khi có): mask vạch được AND với vùng drivable nở thêm 21 px
   (`ADAS_DA_GROW`). Rào chắn, vỉa hè, tường nằm ngoài vùng này. `laneSrc` có thêm `+DA` khi đang dùng.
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
