# Trang 01 — AI & Deep Learning

[← Mục lục](00_MUC_LUC.md) · [Trang sau: Thị giác máy tính →](02_THI_GIAC_MAY_TINH.md)

> **Câu hỏi của trang này:** Máy tính chỉ thấy một đống con số (pixel). Làm sao nó biết trong ảnh có một chiếc ô tô hay một biển báo?

---

## 1. Ý tưởng đời thường

Một em bé không được ai dạy định nghĩa "con mèo". Em chỉ được cho xem **rất nhiều con mèo**, mỗi lần người lớn nói "mèo đấy". Dần dần em tự nhận ra: tai nhọn, có ria, mắt to… → mèo.

**Deep Learning** làm y hệt: cho máy xem hàng nghìn ảnh có đánh dấu sẵn "đây là ô tô", "đây là biển 50 km/h". Máy tự điều chỉnh bên trong cho đến khi đoán đúng. Sau đó, đưa ảnh **mới** vào, máy đoán được.

---

## 2. Khái niệm cốt lõi

### 2.1. Mạng nơ-ron (Neural Network)
Một chuỗi các **lớp** (layer) nối tiếp nhau. Mỗi lớp nhận một đống số, nhân với các "trọng số" (weight), cộng lại, rồi chuyển cho lớp sau.

- Lớp đầu học thứ đơn giản: **cạnh, góc**.
- Lớp giữa ghép cạnh thành **hình**: hình tròn, hình chữ nhật.
- Lớp cuối ghép hình thành **vật**: bánh xe + thân xe → ô tô; viền đỏ tròn + số → biển tốc độ.

> Ví dụ: trọng số giống các **núm vặn** trên bàn trộn âm thanh. Huấn luyện = vặn hàng triệu núm cho đến khi "âm thanh" (kết quả) đúng.

### 2.2. CNN — Mạng tích chập
Loại mạng chuyên cho ảnh. Thay vì nhìn cả bức ảnh một lúc, nó trượt một **ô cửa sổ nhỏ** (ví dụ 3×3 pixel) đi khắp ảnh, ở mỗi chỗ hỏi "chỗ này có cạnh dọc không? có góc không?". Phép trượt đó gọi là **convolution** (tích chập).

### 2.3. Huấn luyện (Training) và Suy luận (Inference)
| | Training | Inference |
|---|---|---|
| Làm gì | Dạy model, vặn trọng số | Dùng model đã dạy để đoán |
| Ở đâu | PC có GPU mạnh | Ngay trên Raspberry Pi |
| Mất bao lâu | Hàng giờ – hàng ngày | Vài trăm mili-giây mỗi ảnh |

Trên Pi **chỉ có inference**. Việc dạy đã làm xong trên máy tính.

### 2.4. Object Detection — Phát hiện vật thể
Không chỉ nói "ảnh có ô tô", mà còn chỉ ra **ở đâu**: vẽ một **hộp bao** (bounding box) quanh từng chiếc xe, kèm **lớp** (ô tô / xe máy…) và **điểm tin cậy** (score, 0–1).

```
 ┌──────────┐
 │  ô tô    │  score 0.87
 │  [xe]    │
 └──────────┘
```

**NMS** (Non-Maximum Suppression): model thường vẽ nhiều hộp chồng lên cùng một vật. NMS giữ hộp có điểm cao nhất, xoá các hộp trùng.

### 2.5. ONNX và ONNX Runtime
- Model được dạy bằng PyTorch (Python). Pi chạy C++.
- **ONNX** là một định dạng file chung — như file PDF: soạn bằng Word hay LibreOffice thì ai cũng mở được.
- **ONNX Runtime** là "trình đọc PDF" đó: một thư viện C++ chạy file `.onnx` trên Pi.

### 2.6. Lượng tử hoá INT8 (Quantization)
Trọng số bình thường là số thực 32-bit (FP32), ví dụ `0.73914205`. INT8 làm tròn về số nguyên 8-bit (-128…127) kèm một hệ số tỉ lệ.

- File nhỏ hơn ~3–4 lần, chạy nhanh hơn trên CPU ARM.
- Đổi lại mất một chút độ chính xác.
- Để làm tròn khéo, cần **ảnh hiệu chỉnh** (calibration): chạy model trên ảnh thật để biết mỗi lớp thường có giá trị trong khoảng nào.

> Ví dụ: như đổi ảnh PNG sang JPEG — nhỏ hơn nhiều, mắt thường gần như không thấy khác.

---

## 3. Trong dự án của bạn

App dùng **ba model**, mỗi cái một việc. Tất cả nằm trong thư mục `models/` của app.

### 3.1. NanoDet-Plus — tìm xe
| | |
|---|---|
| File | `nanodet-plus-m_320_int8.onnx` (1.7 MB) — bản FP32 4.8 MB |
| Đầu vào | Ảnh 320×320 |
| Dạy trên | COCO (80 loại vật). App chỉ giữ: ô tô, xe máy, xe đạp, bus/tải |
| Tần suất trên Pi | ~5 lần/giây, 1 luồng, nhân số 2 |
| Code | `nanodet_engine.hpp` |

Những bài học thật trong code (đọc phần chú thích đầu file `nanodet_engine.hpp`):
1. **Thứ tự màu**: NanoDet được dạy với ảnh **BGR** (xanh-lục-đỏ). Lỡ đưa RGB vào → model thấy đèn hậu đỏ thành xanh → nhận xe kém hơn.
2. **Letterbox**: ảnh camera 640×360 (hình chữ nhật) mà ép thành 320×320 (hình vuông) thì xe bị **bẹp dẹt** → model không nhận ra. Cách đúng: thu nhỏ giữ tỉ lệ rồi đệm thêm phần trống. Dự án còn tận dụng phần trống đó để đặt một ảnh **phóng to ×2** vùng xa phía trước, nên xe ở 60 m to gấp đôi trong mắt model.
3. **Ban đêm** hạ ngưỡng điểm, vì xe tối màu cho điểm thấp hơn.

### 3.2. tsr17 (YOLO11n) — tìm biển báo
| | |
|---|---|
| File | `tsr_640x224_int8.onnx` (3.2 MB) — bản FP32 10.6 MB |
| Kiến trúc | YOLO11n của Ultralytics ("n" = nano, bản nhỏ nhất) |
| Số loại biển | 17 |
| Đầu vào | Dải ảnh ngang 640×224 (biển báo nằm ở dải giữa ảnh, không cần cả khung) |
| Tần suất trên Pi | ~1.6 lần/giây, 2 luồng, nhân 0 và 3 |
| Độ chính xác | mAP50 0.63 trên video kiểm tra; riêng biển tốc độ 0.90 |
| Code | `traffic_sign_engine.hpp` |

> **mAP50** là điểm đánh giá detector: 1.0 là hoàn hảo. Hộp đoán được tính là đúng nếu trùng hộp thật ≥ 50 %.

Vì sao dùng dải 640×224? Log đo trên Pi (`pi_bench_models.log`, 4 luồng):
- ảnh 640×640: **1170 ms**
- dải 640×224: **424 ms**

→ nhanh gần 3 lần mà vẫn thấy biển.

### 3.3. speed_value — đọc số trên biển tốc độ
tsr17 chỉ biết "đây là biển giới hạn tốc độ" — **không biết là 40 hay 60**. Nên có model thứ ba:
- Cắt biển ra, đổi thành ảnh xám **32×32**.
- Một CNN nhỏ (206 nghìn trọng số) phân vào **25 lớp**: lớp *i* = (i+1)×5 km/h (5, 10, …, 120), lớp cuối = "không đọc được".
- File `speed_value.onnx` (0.8 MB). Dạy bằng `tools/train_speed_value.py` trên ảnh tổng hợp từ `tools/speed_sign_synth.py`.

### 3.4. Lượng tử hoá trong dự án
`tools/quant_int8.py nanodet|tsr <vào.onnx> <ra.onnx> <thư_mục_ảnh>` — INT8 tĩnh, hiệu chỉnh trên ảnh dashcam 640×360 thật. App tự dùng file `_int8.onnx` nếu có; đặt `ADAS_INT8=0` để quay về FP32.

### 3.5. Lưu ý: không có YOLOPv2
Repo có thư mục `yolopv2-opencv-onnxrun-cpp-py`, nhưng đó chỉ là **mã tham khảo**. App thật **không** dùng YOLOPv2. Vạch kẻ đường được tìm bằng thị giác máy tính cổ điển (trang 02).

### 3.6. Chế độ không AI
Đặt `ADAS_CV_ONLY=1` trong `adas.env`: app không nạp NanoDet, tìm xe bằng cách cổ điển (bóng đen dưới gầm xe + tính đối xứng, file `fast_vehicle_detector.hpp`). Hữu ích để so sánh hoặc khi máy quá yếu.

---

## 4. Tự kiểm tra

1. Training và inference khác nhau thế nào? Pi làm cái nào?
2. Vì sao đưa ảnh RGB vào NanoDet làm kết quả kém đi?
3. Vì sao không ép thẳng ảnh 640×360 thành 320×320?
4. tsr17 nhận ra biển tốc độ, vậy ai đọc con số trên biển?
5. INT8 được lợi gì, mất gì?

<details><summary>Đáp án gợi ý</summary>

1. Training = dạy (trên PC), inference = dùng (trên Pi). Pi chỉ làm inference.
2. Model được dạy với BGR; đảo kênh làm màu sai (đỏ thành xanh).
3. Xe bị méo, model không nhận ra; dùng letterbox giữ tỉ lệ.
4. Model `speed_value.onnx` (25 lớp).
5. Lợi: nhỏ, nhanh. Mất: một chút độ chính xác.
</details>

---

[← Mục lục](00_MUC_LUC.md) · [Trang sau: Thị giác máy tính →](02_THI_GIAC_MAY_TINH.md)
