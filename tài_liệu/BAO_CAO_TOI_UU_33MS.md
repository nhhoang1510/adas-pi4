# Báo cáo tối ưu: tìm biển tốc độ dưới 33 ms mỗi khung trên Raspberry Pi 4

Mục tiêu (yêu cầu 05/12/2026): một lần tìm biển giới hạn tốc độ trên Pi 4 mất dưới 33 ms,
không thu nhỏ ảnh gốc. Mỗi lần thử ghi lại ở đây: đổi gì, kết quả ra sao.

Cách đo dùng chung cho mọi lần thử:
- **Thời gian**: `ortbench_arm64` trên Pi, app `adas` tạm dừng, trung vị nhiều lần chạy, 1 và 2 luồng.
- **Độ chính xác**: bộ `tsr21` phần val, 1.202 ảnh 640×224, 383 biển tốc độ. "Tìm thấy" = có
  một phát hiện nằm trong khung biển thật.

## Mốc ban đầu

| Mạng | Đầu vào | Pi, 1 luồng | Pi, 2 luồng | Biển tìm thấy | Riêng biển 12–24 px |
|---|---|---|---|---|---|
| YOLO11n 17 lớp, INT8 (đang dùng) | 640×224 | 208 ms | 124 ms | 88,3 % | 94,2 % |
| Bộ đọc số `speed_value` | 32×32 | 3,3 ms | 2,1 ms | – | – |

## Lần 1 — Dò vòng đỏ bằng xử lý ảnh thay cho mạng (thất bại)

- Đổi gì: `~/claude_scratch/redring/` — dò vùng đỏ + kiểm tra vành/tâm (`proto.py`), và lọc
  vòng tròn đa tỷ lệ trên bản đồ độ đỏ (`ringf.py`), rồi đưa vào bộ đọc số.
- Kết quả: dò vùng đỏ tìm 33 % biển (9–17 % với biển 12–24 px); lọc vòng tròn tìm 55 % nhưng
  chỉ 27 % qua được bộ đọc số, 67 lần đọc nhầm, ~20 ms/ảnh trên laptop.
- Kết luận: viền đỏ 1–2 px ở biển nhỏ không tách được chỉ bằng màu. Bỏ.

## Lần 2 — Chỉ dùng cửa sổ ảnh gốc 1:1, luân phiên trái/phải (kém hơn)

- Đổi gì: `CameraWorker.h`, biến `ADAS_TSR_NATIVE` (mặc định 1).
- Kết quả (laptop, video phố 720p 62 s): 35 lần phát hiện so với 53 của cách cũ.
- Kết luận: thời gian mỗi lần không đổi (124 ms), mỗi bên đường chỉ được nhìn một nửa số lần.

## Lần 3 — Mở rộng đầu vào mạng hiện tại lên 1280×224 (đúng nhưng chậm gấp đôi)

- Đổi gì: `~/claude_scratch/tsr1280/widen.py` sửa trực tiếp file ONNX (file trọng số `.pt` gốc
  không còn trên máy): lưới anchor 2940 → 5880, các Reshape của khối attention; lượng tử hoá
  INT8 lại bằng `quant1280.py`.
- Kết quả:

| Mạng | Pi, 1 luồng | Pi, 2 luồng | Biển tìm thấy | 12–24 px |
|---|---|---|---|---|
| 1280×224 INT8 | 412 ms | 238 ms | 88,3 % | 92,9 % |
| 1280×224 FP32 | 830 ms | 455 ms | 89,3 % | 94,2 % |

- Kết luận: độ chính xác giữ nguyên, một lần nhìn hết bề ngang ảnh gốc, nhưng 238 ms, còn xa
  mốc 33 ms. Mạng YOLO11n quá nặng cho mục tiêu này dù ở cỡ nào: cần mạng nhỏ hơn hẳn.

## Lần 4 — Mạng tí hon một lớp "biển tốc độ" (SpeedSignNet): đo tốc độ kiến trúc trước khi huấn luyện

- Đổi gì: `~/claude_scratch/ssnet/net.py` — mạng tích chập tách kênh (depthwise separable),
  đầu ra bản đồ tâm biển ở bước 8 px (kiểu CenterNet: điểm tâm + lệch tâm + rộng/cao), chỉ một
  lớp "biển tốc độ", chạy được với mọi bề ngang. Ba cỡ A / B / C (65 nghìn / 31 nghìn / 14 nghìn
  tham số; YOLO11n khoảng 2,6 triệu).
- Kết quả đo thời gian trên Pi (trọng số chưa huấn luyện, đầu vào **1280×224 ảnh gốc**):

| Cỡ | INT8, 1 luồng | INT8, 2 luồng | FP32, 2 luồng |
|---|---|---|---|
| A | 78 ms | 47 ms | 98 ms |
| **B** | 52 ms | **31,7 ms** | 54 ms |
| **C** | 35 ms | **22,5 ms** | 35 ms |
| (YOLO11n hiện tại, 1280×224) | 412 ms | 238 ms | 455 ms |

- Kết luận: cỡ B và C đạt mốc dưới 33 ms với 2 luồng trên cả bề ngang ảnh gốc. Việc còn lại là
  huấn luyện và xem độ chính xác có giữ được không (mốc so sánh: 88,3 % / 94,2 %).
- Đang chạy: huấn luyện B và C trên CPU laptop (torch trên máy không có CUDA), 24 vòng, bộ
  `tsr21s` (11.928 ảnh gồm cả ảnh tổng hợp), chấm trên `tsr21` val. Một vòng thử của B: 307 giây.

## Lần 5 — Chuyển huấn luyện sang card RTX 3050

- Đổi gì: tải PyTorch 2.4.1 bản CUDA 12.1 vào `~/claude_scratch/torch_cu` (4,9 GB, dùng qua
  `PYTHONPATH`, bản PyTorch của hệ thống giữ nguyên); `train.py` chạy trên `cuda`.
- Kết quả: một vòng của cỡ B từ 307 giây (CPU) còn 45 giây khi chạy một mình; chạy hai mạng
  cùng lúc thì chậm hơn vì nghẽn ở khâu đọc và biến đổi ảnh trên CPU.
- Bỏ cỡ A khỏi huấn luyện: 47 ms trên Pi, không thể đạt mốc. Đang huấn luyện B và C, 60 vòng.

## Lần 6 — Kết quả huấn luyện B và C (60 vòng, chưa có thầy)

- Đổi gì: huấn luyện xong `B.pt`, `C.pt`; `export_eval.py` xuất ONNX 1280×224, lượng tử hoá INT8
  và chấm bằng đúng thước đo của mạng YOLO (tâm khung nằm trong biển, tối đa 61 khung sai).
- Kết quả:

| Mạng | Biển tìm thấy (FP32) | Biển tìm thấy (INT8) | 12–24 px (INT8) | Pi 2 luồng |
|---|---|---|---|---|
| YOLO11n (mốc) | 89,3 % | 88,3 % | 94,2 % | 238 ms |
| B | 68,4 % | 65,3 % | 77,6 % | 31,7 ms |
| C | 60,1 % | 58,7 % | 67,3 % | 22,5 ms |

- Kết luận: đủ nhanh nhưng bỏ sót một phần ba số biển, chưa dùng được nếu chỉ đứng một mình.
- Chẩn đoán (`miss.py`, `curve.py`): mạng nhỏ thật ra **có thấy** gần hết biển. Hạ ngưỡng xuống
  0,05 thì B tìm được 94,3 % (97,8 % với biển ≥ 12 px), C 95,3 % (99,4 %). Cái thiếu là khả năng
  phân biệt: ở ngưỡng thấp có thêm khung giả (C: khoảng 8 khung/ảnh ở ngưỡng 0,08; 3 khung/ảnh
  ở 0,12), nên muốn giữ ≤ 61 khung sai thì phải đẩy ngưỡng lên 0,44 và mất biển.
- Hai hướng làm tiếp, chạy song song:
  1. **Thầy dạy trò** (`teach.py`, `train2.py`): YOLO gán nhãn mềm cho 11.928 ảnh huấn luyện
     (`teacher_train.npz`), mạng nhỏ học theo điểm số của thầy, thêm một bản đồ phụ "biển khác"
     (chỉ dùng lúc huấn luyện) và trung bình trượt trọng số (EMA). Đang chạy Bd, Cd 70 vòng.
  2. **Hai tầng**: mạng nhỏ đề xuất khung ở ngưỡng thấp, một mạng xác nhận tí hon nhìn ô cắt
     28×28 màu để loại khung giả (`mine.py`, `verif.py`).

## Lần 7 — Hai tầng: mạng nhỏ đề xuất + mạng xác nhận 28×28, ghép vào ứng dụng

- Đổi gì:
  - `mine.py`: chạy B và C (INT8) trên ảnh huấn luyện với ngưỡng thấp, cắt mỗi đề xuất thành ô
    36×36 (146.895 ô, 39.247 ô là biển tốc độ thật).
  - `verif.py`: mạng xác nhận `V16` (5 lớp tích chập, đầu vào 28×28 màu, đầu ra một xác suất
    "là biển tốc độ"); `vexport.py` xuất ONNX nhận số ô tuỳ ý + INT8 (lệch FP32 0,0016).
  - `casc.py`: chấm cả chuỗi hai tầng bằng đúng thước đo cũ (≤ 61 khung sai trên tsr21 val).
  - Ứng dụng: `traffic_sign_engine.hpp` nhận ra model SpeedSignNet qua dạng đầu ra, lấy đỉnh bản
    đồ tâm (tối đa 16 đề xuất/lần), cắt 28×28, chạy mạng xác nhận một lượt, giữ ô ≥ 0,70;
    `CameraWorker.h` tự dùng `models/ssn_1280x224[_int8].onnx` + `ssn_verify[_int8].onnx` khi có
    (`ADAS_TSR_SPEEDNET=0` quay về YOLO 17 lớp; `ADAS_TSR_PROP`, `ADAS_TSR_VERIFY` chỉnh ngưỡng);
    dòng log `ADAS_TSR_LOG=1` in thêm số mà mạng đọc số trả về.
- Kết quả trên tsr21 val (ngưỡng chọn trên chính bộ này nên hơi lạc quan):

| Chuỗi | Biển tìm thấy | Khung sai | Số ô phải xác nhận mỗi ảnh |
|---|---|---|---|
| YOLO11n INT8 (mốc) | 88,3 % | 61 | — |
| B + V16, không giới hạn số ô | 89,3–90,1 % | 59–61 | 5–12 |
| C + V16, không giới hạn số ô | 87,5–87,7 % | 60 | 8–20 |
| C + V16, tối đa 12 ô | 86,7–86,9 % | 60–61 | 8–11 |
| C + V16, tối đa 8 ô | 84,9–85,4 % | 60 | 6–8 |

  Mạng xác nhận rộng hơn (`V24`, 40 vòng) không tốt hơn V16 (học vẹt sau vòng 20–27): giữ V16.
- Kết quả trên video thực tế `videos_bien/pi_upload_1204.mp4` (5 phút, cao tốc, bản laptop,
  C + V16 INT8):

| Bộ phát hiện | Nhịp chạy | Số lần bắt biển tốc độ | Số hiện lên HUD |
|---|---|---|---|
| YOLO11n (cũ) | 600 ms | 20 | 100, 80, 60 (sót biển 120) |
| C + V16 | 600 ms | 34 | 120, 100, 80, 60 |
| C + V16 | 100 ms | 151–164 | 120, 100, 80, 60 |

  Không có số nào sai. Biển "giới hạn chiều cao 4,5 m" trên cầu vượt (giây 46) bị chuỗi mới coi
  là biển tốc độ 17 lần, nhưng mạng đọc số trả lời "không phải" nên không lên HUD.
- Thời gian: mạng xác nhận trên laptop mất 0,07 ms/ô (1 luồng). **Chưa đo được trên Pi** (Pi tắt
  nguồn đêm 05–06/12); ước theo tỉ lệ laptop/Pi của mạng B thì khoảng 0,4 ms/ô, tức C 22,5 ms +
  16 ô ≈ 29 ms trong trường hợp xấu nhất. Con số này phải đo lại trên Pi mới được coi là đạt.

## Lần 8 — Thầy dạy trò (YOLO → mạng nhỏ), bản cuối và đo trên Pi — ĐẠT dưới 33 ms

- Đổi gì:
  - `teach.py`: YOLO11n FP32 chạy trên 11.928 ảnh huấn luyện, lưu điểm "biển tốc độ" và "biển
    khác" của mọi ô có điểm đáng kể (`teacher_train.npz`, 229.739 dòng).
  - `train2.py`: mạng nhỏ học bản đồ tâm theo nhãn thật **và** điểm mềm của thầy (hàm mất mát
    kiểu quality focal), thêm bản đồ phụ "biển khác" chỉ dùng khi huấn luyện, trọng số trung bình
    trượt (EMA). Huấn luyện `Bd`, `Cd` 70 vòng.
  - Ứng dụng: ngưỡng mặc định đề xuất 0,12, xác nhận 0,50, tối đa 12 ô; khi dùng mạng mới thì
    nhịp chạy mặc định 100 ms (50 ms khi đang chờ đọc số) thay cho 600 / 200 ms.
  - Model cuối trong `models/`: `ssn_1280x224_int8.onnx` (= Cd, 61 KB) và `ssn_verify_int8.onnx`
    (= V16, 50 KB). Kịch bản huấn luyện chép vào `tools/ssnet/`.
- Kết quả độ chính xác (tsr21 val, 383 biển tốc độ, cùng thước đo):

| | Biển tìm thấy | Biển 12–24 px | Khung sai |
|---|---|---|---|
| YOLO11n INT8 (mốc) | 88,3 % | 94,2 % | 61 |
| Cd một mình, ngưỡng 0,54 | 57,7 % | 59,0 % | 54 |
| Cd làm đề xuất, ngưỡng 0,12 (trước khi xác nhận) | 94,5 % | — | 2.368 |
| **Cd + V16, INT8 (bản cuối)** | **91,1 %** | **98,7 %** | **57** |
| Bd + V16 | 89,3–89,6 % | — | 59–61 |

  Học theo thầy không làm mạng nhỏ "đứng một mình" tốt hơn, nhưng làm nó xếp hạng đề xuất tốt
  hơn hẳn: cùng khoảng 4 khung giả mỗi ảnh, C thấy 89,0 % biển, Cd thấy 94,5 %.
  Huấn luyện lại mạng xác nhận có thêm đề xuất của Cd (`V16d`) không tốt hơn V16 (89,0 %).
  Ngưỡng được chọn trên chính bộ val nên con số 91,1 % hơi lạc quan.
- Kết quả đo trên Pi 4 (06/12, `ortbench_arm64`, ứng dụng tạm dừng, trung vị, INT8):

| Thành phần | 1 luồng | 2 luồng | 3 luồng |
|---|---|---|---|
| Cd, 1280×224 ảnh gốc | 35,6 ms | **22,9 ms** | 19,4 ms |
| Bd, 1280×224 | 52,3 ms | 32,1 ms | 26,0 ms |
| V16, 1 ô | 0,7 ms | 0,5 ms | |
| V16, 8 ô | 4,8 ms | 3,1 ms | |
| V16, 16 ô | 9,5 ms | 6,1 ms | |

  **Tổng một khung, 2 luồng: 22,9 ms + khoảng 0,38 ms/ô.** Trung bình 4,5 ô/khung → khoảng
  24,6 ms; xấu nhất 12 ô → khoảng 27,5 ms. So với YOLO11n trên cùng bề ngang ảnh gốc: 238 ms.
- Video thực tế `pi_upload_1204.mp4`, cài đặt mặc định mới (laptop): 162 lần bắt biển tốc độ,
  HUD hiện 120 (giây 130,7), 100 (230,3), 80 (240,6), 60 (250,0); YOLO cũ: 100 (231,4),
  80 (241,7), 60 (251,4), sót 120. Không có số sai.
- Còn chưa làm / chưa biết:
  - Chưa nạp bản mới lên Pi, nên chưa có số đo **trong ứng dụng** trên Pi (gồm cả chép dải ảnh
    1280×224 và đổi sang số thực, ước 1–2 ms, và mạng đọc số 2,1 ms cho mỗi biển được giữ).
  - Mạng mới chỉ có biển tốc độ: 16 loại biển khác (kể cả "hết hạn chế tốc độ") không còn được
    nhận khi nó bật. `ADAS_TSR_SPEEDNET=0` quay về YOLO.
  - Biển giới hạn chiều cao / trọng lượng vẫn bị coi là biển tốc độ ở tầng phát hiện; hiện mạng
    đọc số là thứ chặn chúng lại.

## Lần 9 — Nạp lên Pi và đo NGAY TRONG ỨNG DỤNG — ĐẠT: trung vị 27,9 ms, chậm nhất 31,6 ms

Cách đo: Pi không cắm camera nên cho ứng dụng (đủ mọi phần: HUD, luồng nhanh, mạng phát hiện xe,
đọc số) chạy trên đoạn 36 giây cắt từ `pi_upload_1204.mp4` (`~/claude_scratch/pi_cliprun.sh`,
`ADAS_TSR_TIMES=1` in thời gian từng bước). "Một lần" = chép dải ảnh + mạng nhỏ + mạng xác nhận.

| Bước | Đổi gì | Một lần trong ứng dụng đầy đủ (trung vị) |
|---|---|---|
| 9.1 | Nạp bản Lần 8 nguyên trạng (luồng biển báo nice 10, 2 luồng trên nhân 2+3 chung với mạng xe) | 53–100 ms |
| 9.2 | Luồng biển báo nice 0 (trên mạng xe); đổi ảnh sang số thực bằng hàm NEON của OpenCV | 41–49 ms |
| 9.3 | Model INT8 nhận thẳng ảnh 8-bit (cắt nút lượng tử hoá đầu vào: thang 1/255, điểm 0 nên giá trị lượng tử chính là điểm ảnh; đầu ra giống hệt từng bit). Chuẩn bị ảnh 5–7 ms → 1,4 ms | 35–52 ms |
| 9.4 | Ưu tiên thời gian thực SCHED_FIFO 1 cho luồng biển báo (`ADAS_TSR_RT=0` để tắt) | 33,2 ms (p90 34,3) |
| 9.5 | 3 luồng trên nhân 0+2+3 thay cho 2 luồng | 25,2–26,7 ms (max 30,4) |
| 9.6 | Đúng cấu hình dịch vụ trên Pi (`/etc/adas/adas.env`, chế độ hybrid: mạng xe 1 luồng trên nhân 2). Với cấu hình cũ của file này (biển báo 2 luồng, nhân 0+3): 33,1 ms. Sửa file thành `ADAS_TSR_CORES=0,2,3`, `ADAS_TSR_THREADS=3` | **27,9 ms (p90 29,8, max 31,6; 160 lần)** |

- Trong 27,9 ms: chuẩn bị ảnh khoảng 1,4 ms, mạng nhỏ khoảng 24–25 ms, giải mã + mạng xác nhận
  khoảng 2 ms. Đo riêng mạng trên Pi rảnh là 22,9 ms (2 luồng) / 19,4 ms (3 luồng).
- Đoạn thử trên Pi: biển 100 hiện lên HUD đúng; đoạn chạy bị dừng trước khi tới biển 80 và 60
  (Pi giải mã file 720p chỉ được khoảng 15 khung/giây).
- Cái giá: mạng phát hiện xe chậm đi, 165 → khoảng 185 ms mỗi bước, vì nhường nhân 2 cho các lần
  chạy ngắn của mạng biển báo. Một trong ba luồng biển báo nằm trên nhân 0 của phần vẽ HUD.
- Thử thêm, không dùng: thu dải ảnh còn 192 hàng (bớt 14 % phép tính nhưng 13 % biển trong bộ
  val rơi ra ngoài dải).
- File đã đổi trên Pi: `/usr/bin/adas_pi4` (md5 493a2935…), `/opt/adas/models/ssn_*`,
  `/etc/adas/adas.env` (bản cũ: `/etc/adas/adas.env.before_ssn`). Trên máy: `pi_set_mode.sh`
  (chế độ hybrid ghi cấu hình mới).
- Chưa kiểm: chạy với camera thật (Pi không cắm camera hôm 06/12), chạy trên xe.

## Lần 10 — Sự cố sau khi nạp: tải video lên web thì ứng dụng sập (06/12)

- Hiện tượng (người dùng báo): FPS trên web chậm, hiển thị sai lung tung.
- Tìm thấy: với video 640×368 (`~/Downloads/e374450e-….mp4`) ứng dụng **sập (segfault) ngay lúc mở
  video** rồi systemd khởi động lại về chế độ không nguồn. Đếm trên Pi, mỗi cấu hình 6 lần mở:
  bản mới sống 1/6; bộ phát hiện cũ 0/6; tắt hẳn biển báo (`ADAS_TSR=0`) 4/6; đoạn 1280×720 6/6.
  Tức lỗi không riêng của SpeedSignNet. Log dừng ở ba lần thử giải mã phần cứng
  (`v4l2h264dec`), cả ba đều thất bại trên image này, và ứng dụng chết khi GStreamer dọn đường
  ống hỏng. Không lấy được backtrace (Pi không lưu core, không có gdb) nên nguyên nhân gốc bên
  trong GStreamer chưa xác định.
- Sửa: `CameraWorker.h` chỉ thử giải mã phần cứng khi `ADAS_VIDEO_HW=1`; mặc định mở thẳng bằng
  `avdec_h264` (đường mà mọi video vẫn kết thúc ở đó). Sau sửa: 6/6 lần mở sống, tải lên qua web
  chạy được.
- FPS vòng lặp với video này trên Pi: bản mới 17–18, bộ phát hiện cũ 18–19. Giới hạn là bước xử
  lý ảnh chung khoảng 52 ms/khung (trong đó optical flow 22 ms), có ở cả hai bản. Mạng biển báo
  trong lần chạy này: 22,6–24,9 ms. Mạng xe: 138 → 167 ms mỗi bước.
- Video 1920×1080 người dùng tải lên trước đó chạy khoảng 10 khung/giây: riêng đọc + giải mã
  phần mềm khung gốc 1080p đã 35 ms.
- Chưa có số đo của bản trước hôm nay để khẳng định 52 ms là có từ trước (journal của Pi không
  giữ qua lần khởi động).

## Lần 11 — Đường chân trời sai với video điện thoại (06/12)

- Hiện tượng (người dùng báo, video 640×368): đường chân trời vẽ ở 0,45H trong khi thật ở khoảng
  0,75H (máy quay ngửa lên). Hệ quả: vùng làn, khoảng cách xe (1,7–3 m cho xe ở xa), cảnh báo
  "LỆCH TRÁI" đều sai. Không liên quan tới mạng biển báo.
- Nguyên nhân: tự hiệu chuẩn không bao giờ xong pha A. Điểm tụ từ vạch làn tán xạ quá rộng
  (MAD 0,04–0,07 > ngưỡng 0,02), còn đường chân trời tính từ xe bị loại vì nằm ngoài khoảng cho
  phép 0,22–0,68H (`auto_calibrator.hpp`). Web vẫn báo "CALIB 100 %" dù chưa có kết quả.
- Sửa 1: nới khoảng cho phép lên 0,80H → pha A xong sau 18 s, nhưng lần khớp đầu (80 hộp xe) cho
  0,80H, hơi thấp; các lần khớp sau dao động 0,73–0,80.
- Sửa 2 (`calibration_manager.hpp`): mỗi giây lấy một lần khớp, dùng trung vị; áp ngay trong lúc
  chạy (mỗi 8 lần khớp, khi lệch > 1,2 % H) vì Pi xử lý ít khung hơn laptop nên không tới được
  bước quyết định cuối pha.
- Kết quả trên laptop: 0,799 → 0,783 → 0,768 → 0,771H; vp_x 0,551W; bề rộng làn đo được 3,55 m
  (chuẩn 3,50) → cao camera 1,33–1,48 m; file hiệu chuẩn được lưu.
- Kết quả trên Pi (bản md5 f207d508003e, tải video qua web): 0,799 → 0,783 → 0,770H; khoảng cách xe
  trước hợp lý (7–12 m xe gần, 20–45 m xe xa); 18–21 khung/giây; mạng biển báo 23–25 ms; không sập.
- Còn tồn: làn đường phần lớn "NO_LANE" trên đoạn này (đường phố ít vạch, vòng xuyến); bước "refine"
  kéo cao camera 1,72 → 0,93 m ở lần chạy trước; chữ tiến độ "CALIB 100 %" hiện trước khi có kết quả.
