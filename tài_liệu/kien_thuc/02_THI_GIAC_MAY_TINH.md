# Trang 02 — Thị Giác Máy Tính (Computer Vision)

[← Trang trước: AI](01_AI_DEEP_LEARNING.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Thuật toán ADAS →](03_THUAT_TOAN_ADAS.md)

> **Câu hỏi của trang này:** Có ảnh rồi, làm sao tìm được vạch kẻ đường, và làm sao biết chiếc xe kia cách mình **bao nhiêu mét** — chỉ từ một camera?

---

## 1. Ý tưởng đời thường

AI (trang 01) giống như **trí nhớ hình ảnh**: "cái này trông giống ô tô". Thị giác máy tính cổ điển giống như **thước kẻ và compa**: đo, tính toán hình học, lọc nhiễu theo công thức rõ ràng.

Dự án dùng **cả hai**: AI để tìm xe và biển báo; thước-kẻ-compa để tìm vạch làn, đo khoảng cách, theo dõi chuyển động.

---

## 2. Khái niệm cốt lõi

### 2.1. Ảnh là một bảng số
Ảnh 640×360 = bảng 360 hàng × 640 cột. Mỗi ô có 3 số (Xanh, Lục, Đỏ — thứ tự **BGR** trong OpenCV), mỗi số từ 0 (tối) đến 255 (sáng). Ảnh **xám** chỉ có 1 số mỗi ô.

Trong OpenCV, bảng này là kiểu dữ liệu `cv::Mat`.

### 2.2. OpenCV
Thư viện miễn phí, rất phổ biến, chứa sẵn hàng nghìn phép xử lý ảnh: đổi kích thước, lọc nhiễu, tìm cạnh, biến đổi phối cảnh, theo dõi điểm… Dự án dùng OpenCV bằng C++.

### 2.3. Mask (mặt nạ)
Một ảnh đen trắng cùng kích thước: điểm **trắng** = "có thể là vạch sơn", điểm **đen** = "không phải". Giống như lấy bút dạ quang tô lên những chỗ nghi là vạch.

### 2.4. Phối cảnh và BEV (Bird's Eye View — góc nhìn chim bay)
Đứng giữa đường ray tàu nhìn ra xa, hai thanh ray **chụm lại** một điểm, dù ngoài đời chúng song song. Đó là **phối cảnh**.

BEV = "nắn" ảnh lại như thể nhìn từ trên trời xuống. Khi đó hai vạch làn **song song trở lại**, và khoảng cách giữa chúng tính được bằng **mét**.

```
  Camera thấy:            BEV (nhìn từ trên):
      \    /                 |    |
       \  /                  |    |
        \/   ← điểm tụ       |    |
```

### 2.5. Điểm tụ và đường chân trời
Chỗ hai vạch chụm lại gọi là **điểm tụ** (vanishing point). Hàng ngang đi qua điểm tụ là **đường chân trời** (horizon). Biết chân trời ở hàng pixel nào là cực kỳ quan trọng để đo khoảng cách (xem 2.6).

### 2.6. Đo khoảng cách bằng một camera — mô hình lỗ kim (pinhole)
Giả sử đường **phẳng**. Camera gắn ở độ cao `h` (ví dụ 1.3 m). Một điểm trên mặt đường:
- Ở **xa** → trong ảnh nằm **gần** đường chân trời.
- Ở **gần** → trong ảnh nằm **thấp** xuống dưới.

Công thức (trong `road_geometry.hpp`):

```
z = f × h / (v − v_h)
```
- `z`: khoảng cách tới điểm đó (mét)
- `f`: tiêu cự camera, tính bằng pixel
- `h`: độ cao camera (mét)
- `v`: hàng pixel của điểm; `v_h`: hàng pixel của chân trời

> Ví dụ trực giác: đáy xe phía trước càng gần đường chân trời → xe càng xa.

### 2.7. Lọc nhiễu "bền vững": RANSAC và IRLS
Dữ liệu thật luôn có điểm sai (bóng cây, vết nứt, ổ gà lấp lánh). Nếu tính trung bình thường, vài điểm sai kéo lệch cả kết quả.

- **RANSAC**: thử nhiều lần — mỗi lần bốc ngẫu nhiên vài điểm, vẽ đường thẳng, đếm xem bao nhiêu điểm khác "đồng ý". Giữ đường được đồng ý nhiều nhất. Giống như hỏi ý kiến nhiều nhóm nhỏ rồi theo số đông.
- **IRLS với hàm Tukey**: fit một lần, xem điểm nào lệch xa thì **giảm trọng số** của nó, fit lại, lặp vài lần. Điểm quá xa bị cho trọng số 0 (bỏ qua hẳn).

### 2.8. Bộ lọc Kalman
Một công thức kết hợp **dự đoán** và **đo đạc**:
1. Dự đoán: "khung trước vạch ở đây, đang dịch sang phải → khung này chắc ở kia".
2. Đo: "ảnh mới thấy vạch ở chỗ này".
3. Trộn hai cái, tin cái nào **chắc chắn hơn** nhiều hơn.

Kết quả: đường vạch không bị nhảy giật mỗi khung. Phép đo nhiễu thì gần như không làm vạch nhúc nhích; phép đo rõ ràng thì "khoá" vạch ngay.

### 2.9. Optical flow — dòng quang học (Lucas-Kanade)
Theo dõi một điểm nhỏ (ví dụ góc của biển số xe) từ khung này sang khung sau: nó đã dịch đi bao nhiêu pixel? Lucas-Kanade "pyramid" làm việc này trên nhiều mức thu nhỏ của ảnh để theo được cả chuyển động lớn.

---

## 3. Trong dự án của bạn

### 3.1. Lấy ảnh từ camera — `CameraWorker.h`
- Mở camera qua **GStreamer** (`cv::VideoCapture(..., cv::CAP_GSTREAMER)`), tự tìm camera, tự kết nối lại nếu mất tín hiệu.
- Không có camera → chạy chế độ **mô phỏng** thay vì chết.
- Ảnh rộng hơn 640 pixel được thu về 640 pixel ngang cho nhẹ.

### 3.2. Tìm vạch làn — `lane_detector.hpp` (phiên bản 4, **không dùng AI**)

```mermaid
flowchart LR
    A["Ảnh"] --> B["Mask vạch sơn<br/>(bộ lọc ridge)"]
    B --> C["Nắn sang BEV"]
    C --> D["Giữ vệt dài, mảnh<br/>dọc đường"]
    D --> E["Fit đường cong<br/>Tukey IRLS"]
    E --> F["Fit chung 2 bên<br/>song song"]
    F --> G["Kalman<br/>mỗi bên"]
    G --> H["Vị trí xe trong làn<br/>(mét)"]
```

Giải thích từng bước:
1. **Bộ lọc ridge**: vạch sơn là một dải **sáng hơn hai bên** (như một sống núi). Bộ lọc so độ sáng của điểm với hai bên **một cách tương đối**, nên vạch nằm trong bóng râm (tối hơn) vẫn được nhận.
2. **Lọc nhiễu**: lọc trung vị dọc 3 điểm để xoá chấm lấp lánh.
3. **BEV + thành phần liên thông**: trong ảnh BEV chỉ giữ những vệt **dài và mảnh chạy dọc đường** — vết nứt ngang, vạch đi bộ bị loại.
4. **Fit bền vững** (Tukey IRLS): mỗi hàng của ảnh BEV có trọng số như nhau; chỉ thêm độ cong khi khúc cua thật sự rõ.
5. **Fit "hai đường song song"**: vạch trái và phải dùng chung hướng và độ cong. Nên vạch **đứt** hoặc **mòn** mượn hình dạng của vạch **liền** bên kia.
6. **Kalman** cho mỗi bên, trạng thái `[c0, rate, c1, c2]` (vị trí, tốc độ thay đổi vị trí, hướng, độ cong).

Kết quả đo được ghi trong code (video nhiễu tổng hợp có đáp án, so v3 → v4):

| | v3 | v4 |
|---|---|---|
| Sai số vị trí trung bình (RMSE) | 0.37 m | **0.08 m** |
| Sai số lớn nhất | 0.88 m | 0.22 m |
| Rung giữa các khung | 18 mm | 4 mm |
| Khung cảnh báo LDW sai (40 s) | 222 | **0** |

### 3.3. Hình học mặt đường — `road_geometry.hpp`
Chứa công thức lỗ kim ở 2.6 và hàm `estimateRange()` để đo khoảng cách tới xe (chi tiết ở trang 03). Mọi thứ được đổi sang **mét trên mặt đất**, nên "độ rộng làn" là một con số mét, không phải pixel.

### 3.4. Tự hiệu chỉnh camera — `auto_calibrator.hpp`
Muốn dùng công thức 2.6 thì phải biết **chân trời ở đâu** và **camera cao bao nhiêu**. Thay vì đo tay, app tự tìm từ video bằng hai nguồn độc lập:

- **A. Từ vạch làn**: RANSAC tìm vạch trái và phải → giao điểm = một mẫu chân trời. Lấy **trung vị** nhiều mẫu, nên khúc cua hay chuyển làn không làm sai.
- **B. Từ các xe**: với xe trên đường phẳng, đáy xe và độ rộng hộp liên hệ theo đường thẳng:
  `y_đáy = v_h + (h_cam / W_xe) × w_px`. Vẽ nhiều xe lên đồ thị, fit đường thẳng → **giao trục** cho chân trời, **độ dốc** cho chiều cao camera. Hay ở chỗ: tiêu cự `f` triệt tiêu, không cần biết.

Kết quả được lưu, ví dụ `test_chuan.mp4.calib.json`; giá trị mặc định ở `calib/video_default.json`, `calib/picam.json`.

### 3.5. Bù trễ cho AI — `box_flow.hpp`
NanoDet trên Pi trả kết quả **trễ ~0.2 giây**. Trong 0.2 s, ở 60 km/h, mọi thứ đã dịch 3 m! Cách giải:
- `FrameHistory` giữ các ảnh xám **thu nhỏ** của ~0.5 s gần nhất.
- Khi có kết quả cũ, tìm các điểm góc **bên trong** mỗi hộp, theo dõi bằng Lucas-Kanade tới khung mới nhất, dịch và co giãn hộp theo **trung vị** chuyển động.
- Tốn ~1 ms mỗi khung trên Pi.
- Đo trên 6 clip: độ trùng hộp (IoU) tăng trên mọi clip, ví dụ đường cao tốc 0.57 → 0.68.

### 3.6. `bev_transformer.hpp`
Thực hiện phép nắn phối cảnh sang BEV (dùng cho bước 3 ở mục 3.2).

---

## 4. Tự kiểm tra

1. Vì sao trong ảnh camera hai vạch làn chụm lại, còn trong BEV thì song song?
2. Đáy chiếc xe nằm càng gần đường chân trời thì xe gần hay xa?
3. RANSAC khác "tính trung bình" ở chỗ nào?
4. Vì sao vạch đứt vẫn được vẽ mượt?
5. Kết quả AI bị trễ 0.2 s thì dự án sửa bằng cách nào?

<details><summary>Đáp án gợi ý</summary>

1. Phối cảnh; BEV nắn lại như nhìn từ trên xuống.
2. Xa.
3. RANSAC theo "số đông", bỏ qua điểm sai; trung bình bị điểm sai kéo lệch.
4. Fit chung hai bên song song + Kalman.
5. Optical flow (box flow) đưa hộp cũ về vị trí hiện tại.
</details>

---

[← Trang trước: AI](01_AI_DEEP_LEARNING.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Thuật toán ADAS →](03_THUAT_TOAN_ADAS.md)
