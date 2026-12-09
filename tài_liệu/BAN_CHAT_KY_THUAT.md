# Bản chất kỹ thuật của dự án ADAS — vì sao làm thế này mà không làm thế kia

Cập nhật 09/11/2026. Tài liệu này dành cho người đã đọc bộ `kien_thuc/` (mức nhập môn). Ở đây không giải thích lại *cái gì*, mà giải thích **vì sao**: mỗi quyết định thiết kế giải quyết ràng buộc nào, phương án thay thế là gì và vì sao bị loại, giới hạn vật lý nằm ở đâu.

**Quy ước về con số**
- **Đo**: lấy từ chú thích trong code, `README_VI.md` hoặc log. Đều đã ghi nguồn.
- **Tính**: suy ra từ hình học và thông số trong code. Chưa đo trên đường thật.
- Thông số dùng để tính:
  - ảnh 640 px ngang, góc nhìn ngang 70°, nên tiêu cự `f = 320 / tan 35° ≈ 457 px`;
  - camera cao `h = 1,35 m`, nên `f·h ≈ 617`;
  - xe con rộng 1,8 m; biển P.127 đường kính 0,7 m.
- Camera thật trên Pi (Logitech C270, 640×480, khoảng 62°) có `f ≈ 530 px`, nên mọi con số về pixel tốt hơn khoảng 15 %.

---

## Mục lục

0. [Ràng buộc gốc: mọi thứ là phân bổ một ngân sách tính toán](#0)
1. [Hình học một camera — nền móng của mọi con số "mét"](#1)
2. [Vạch làn bằng thị giác máy tính cổ điển](#2)
3. [Cảnh báo lệch làn (LDW)](#3)
4. [Phát hiện xe: NanoDet, letterbox, ô nhìn xa, INT8](#4)
5. [Theo vết và bù trễ](#5)
6. [Đo khoảng cách và lọc khoảng cách](#6)
7. [Cảnh báo va chạm (FCW) và giới hạn vật lý của nó](#7)
8. [Biển báo: detector + bộ đọc số + bỏ phiếu theo track](#8)
9. [Chuyển động của chính xe (ego-motion)](#9)
10. [Kiến trúc thời gian thực trên 4 nhân](#10)
11. [Giao diện, web, độ tin cậy khi chạy](#11)
12. [Yocto và hệ điều hành](#12)
13. [Bản đồ giới hạn và việc nên làm tiếp](#13)

---

<a id="0"></a>
## 0. Ràng buộc gốc: mọi thứ là phân bổ một ngân sách tính toán

**Ngân sách phần cứng của Raspberry Pi 4**
- 4 nhân Cortex‑A72 khoảng 1,5 GHz, NEON 128‑bit.
- Không có NPU.
- GPU VideoCore VI không chạy được ONNX Runtime.
- Màn hình nối qua SPI, nên GPU cũng không vẽ được giao diện (mục 11).

**Ngân sách thời gian**
- Ở 30 FPS, mỗi khung có **33 ms**.
- Đo trên Pi: NanoDet INT8 mất 85 ms/lần, detector biển báo INT8 mất 324 ms/lần (2 luồng, máy rảnh — `README_VI.md`).
- Riêng hai mạng nơ‑ron đã vượt ngân sách một khung nhiều lần.

Từ đó có ba hệ quả. Gần như mọi quyết định trong dự án là hệ quả của chúng:

1. **Không thể chạy mọi thứ ở mọi khung.**
   - Cần kiến trúc nhiều nhịp (multi-rate): phần rẻ chạy mỗi khung, phần đắt chạy thưa.
   - Khoảng trống giữa các lần chạy được lấp bằng dự đoán (Kalman) và hình học (optical flow).
2. **Mỗi pixel đưa vào mạng nơ‑ron phải đáng tiền.**
   - Thời gian chạy tỷ lệ gần tuyến tính với số pixel đầu vào.
   - Vì vậy có letterbox, ô nhìn xa đặt vào vùng đệm, dải 640×224 cho biển báo, và INT8.
3. **Cái gì giải được bằng hình học thì không dùng mạng nơ‑ron.**
   - Vạch làn, khoảng cách, hiệu chỉnh, chuyển động của xe đều là hình học.
   - Hình học gần như miễn phí về CPU, xác định (cùng đầu vào thì cùng kết quả) và gỡ lỗi được. Mạng nơ‑ron thì không có ba tính chất đó.

> Nguyên tắc ngầm của cả dự án: **mạng nơ‑ron chỉ làm việc mà hình học không làm được** — nhận ra "đây là xe", "đây là biển 60". Mọi thứ còn lại do hình học và lọc thống kê đảm nhận.

---

<a id="1"></a>
## 1. Hình học một camera — nền móng của mọi con số "mét"

### 1.1. Mô hình

`road_geometry.hpp` dùng mô hình lỗ kim (pinhole) trên **mặt đường phẳng**:

```
điểm ảnh (u, v) dưới chân trời  →  z = f·h / (v − v_h),   x = (u − c_x)·z / f
```

- `v_h` là hàng pixel của đường chân trời.
- Độ chúc (pitch) của camera được gộp vào `v_h`. Độ nghiêng (roll) giả định bằng 0.

**Vì sao một camera cần giả định đường phẳng?**
- Một pixel chỉ cho biết **hướng** của tia sáng, không cho biết độ sâu.
- Muốn ra độ sâu phải cắt tia đó với một mặt đã biết. Ở đây là mặt đường, nằm thấp hơn camera đúng `h` mét.
- Không có mặt phẳng ấy thì một camera không đo được khoảng cách. Chỉ đo được nhờ thêm cảm biến (stereo, radar, lidar) hoặc nhờ biết trước kích thước vật.

**Vì sao làm việc trên mặt đất (mét) thay vì trên ảnh (pixel)?**
- Trong ảnh, hai vạch làn chụm lại, độ rộng làn đổi theo từng hàng, và "lệch 10 px" nghĩa là 3 cm ở gần nhưng 1 m ở xa.
- Trên mặt đất: vạch song song, làn rộng một con số (3,5 m), và mọi ngưỡng (vạch cách bánh xe 0,30 m, xe cách 18 m) có nghĩa vật lý cố định ở mọi khoảng cách.
- Nhờ vậy các ngưỡng không phải chỉnh lại theo từng camera. Đổi camera chỉ đổi file hiệu chỉnh.

### 1.2. Sai số tăng theo bình phương khoảng cách

Lấy đạo hàm của `z = f·h / Δv`, với `Δv = v − v_h`:

```
dz = −f·h / Δv² · dΔv   →   |dz| / z = z / (f·h) · |dΔv|
```

**Sai số tương đối tăng tuyến tính theo z, nên sai số tuyệt đối tăng theo z².** Bảng tính với `f·h = 617`:

| z | Δv | Lệch 1 px | Xe chồng chềnh ±0,5° (±4 px) |
|---|---|---|---|
| 10 m | 62 px | ±0,16 m (1,6 %) | ±0,6 m |
| 20 m | 31 px | ±0,65 m (3 %) | ±2,6 m |
| 40 m | 15 px | ±2,6 m (6,5 %) | ±10 m |
| 60 m | 10 px | ±5,8 m (10 %) | ±23 m |

Xe phanh, qua gờ hay chở nặng phía sau đều làm camera chúc lên xuống cỡ ±0,5°, tương đương ±4 px. Nên **ở xa trên 40 m, khoảng cách tính theo điểm chạm đất gần như vô dụng.** Mục 6 cho thấy code xử lý chuyện này thế nào.

**Ngược lại, vị trí ngang ở gần rất bền.**
- `x = (u − c_x)·h / Δv` không chứa `f`.
- Vạch làn ở tầm 5–15 m có Δv khoảng 40–120 px, nên 1 px chỉ lệch vài phần trăm.
- Vì thế LDW (cần vị trí ngang ở gần) chính xác hơn FCW (cần khoảng cách ở xa) nhiều. Đây là đặc tính tự nhiên của camera đơn, không phải lỗi code.

### 1.3. Thang đo không quan sát được — điểm mù sâu nhất

Một camera chỉ đo được **tỷ lệ**:
- Nhân mọi kích thước thật (camera cao, xe rộng, khoảng cách) lên k lần, ảnh không đổi.
- Nên phải có ít nhất **một kích thước thật** từ bên ngoài. Dự án có ba nguồn:

| Nguồn | Ở đâu | Độ tin |
|---|---|---|
| Xe rộng 1,8 m (giả định) | `vehicleClassWidthM`, hiệu chỉnh phương pháp B | ±10 % (xe thật 1,6–2,0 m), lệch theo thành phần xe trên đường |
| Làn rộng chuẩn | `lane_width_ref_m` (tuỳ chọn) | Tốt trên cao tốc (3,5–3,75 m) |
| **Tốc độ thật từ OBD** | `CalibrationManager` giai đoạn B | Tốt nhất |

Giai đoạn B hoạt động như sau:
- Khi xe chạy ≥ 30 km/h, vạch sơn trong ảnh BEV phải trôi đúng `tốc_độ × dt` mỗi khung.
- Đo độ trôi bằng phase correlation giữa hai ảnh BEV liên tiếp.
- Tỷ số giữa độ trôi đo được và độ trôi thật chính là sai số của `f·h`, tức sai số của **mọi** khoảng cách.

Đây là lời giải đúng về nguyên lý, vì thang đo lấy từ một đại lượng vật lý đo được thay vì từ giả định. *(Đính chính: ở lần phân tích trước tôi đề xuất "dùng OBD để hiệu chỉnh thang đo" — code đã có sẵn.)* Điều còn thiếu là **chạy nó trên đường thật**. Hiện mọi video thử chạy ở chế độ `geometry_only`, vì không có tốc độ nên không có thang đo thật.

Dấu hiệu cụ thể:
- `test_chuan.mp4.calib.json` cho camera cao **0,951 m**, thấp bất thường với một dashcam (thường 1,2–1,4 m).
- Với video, chiều cao chỉ suy ra từ giả định xe rộng 1,8 m.
- Mọi khoảng cách vẫn nhất quán với nhau, nhưng có thể lệch đồng loạt 10–30 % mà không có gì phát hiện ra.

### 1.4. Vì sao hiệu chỉnh tự động, và vì sao hai nguồn độc lập

**Vì sao không đo tay?**
- Mỗi lần gắn lại camera là chân trời đổi.
- Lệch 4 px chân trời đã hỏng tầm xa (bảng 1.2).
- Người dùng không tự đo được tới độ chính xác 1 px.

**Nguồn A — điểm tụ của vạch làn**
- Đường song song trên mặt đất hội tụ tại chân trời.
- Dùng RANSAC tìm vạch trái và phải, rồi lấy giao điểm.
- Lấy **trung vị** của hàng trăm mẫu, vì trung vị chịu được tới 50 % mẫu hỏng (khúc cua, chuyển làn). Trung bình thì chỉ cần một mẫu hỏng là lệch.

**Nguồn B — các xe**
- Với xe trên đường phẳng: `y_đáy = v_h + (h/W)·w_px`.
- Đây là một đường thẳng theo `w_px`, và **tiêu cự `f` triệt tiêu**.
- Hồi quy bền trên nhiều xe cho ra hệ số chặn bằng `v_h` và độ dốc bằng `h/W`.
- Hay ở chỗ: nguồn B chạy được cả khi không có vạch (đường làng, ban đêm).

**Vì sao giám sát và hiệu chỉnh lại?**
- Nếu điểm tụ lệch quá 2,5 % chiều cao ảnh trong 60 s chạy hợp lệ, hệ thống coi là camera đã bị va chạm hoặc gắn lại.
- 60 s đủ dài để bỏ qua dốc và cua, đủ ngắn để không chạy sai cả buổi.

**Vì sao chỉ thu mẫu khi ≥ 30 km/h, đường thẳng, không chuyển làn?**
- Mỗi điều kiện loại bỏ một nguồn thiên lệch:
  - Chạy chậm thì xe hay rẽ hoặc ở trong ngõ.
  - Đường cong thì điểm tụ của đoạn gần lệch khỏi chân trời.
  - Chuyển làn thì hai vạch không còn đối xứng quanh xe.
- Đánh đổi: tốn 3 phút chạy để đổi lấy dữ liệu sạch. Thu nhiều dữ liệu bẩn rồi mới lọc thì khó hơn nhiều.

---

<a id="2"></a>
## 2. Vạch làn bằng thị giác máy tính cổ điển

### 2.1. Vì sao không dùng mạng nơ‑ron

Dự án đã thử YOLOPv2 rồi TwinLiteNet, và bỏ cả hai (01/11). Lý do nằm ở bản chất bài toán:

1. **Chi phí.** Một mạng phân vùng làn chiếm trọn một nhân CPU mà chỉ chạy được 6–15 Hz. Mask cổ điển tốn khoảng 0,5 ms/khung và chạy mọi khung.
2. **Cách hỏng.** Chú thích "Why the v2 tracker failed" ghi lại:
   - Khi mask của mạng **rỗng** (sai tên đầu ra, sai ngưỡng), trạng thái kẹt ở NO_LANE mãi mãi.
   - Mạng hỏng kiểu "tất cả hoặc không có gì" và không có tín hiệu nào báo trước.
   - Bộ lọc cổ điển hỏng dần dần và có thể đo được.
3. **Vạch sơn là một mẫu hình rất đơn giản**: một dải sáng hẹp có bề rộng biết trước (khoảng 15 cm). Mạng nơ‑ron mạnh nhất ở mẫu hình *khó mô tả bằng công thức*. Ở đây mô tả được, nên dùng công thức rẻ và rõ hơn.

Phần **hiểu ngữ cảnh** mới cần học máy: vạch mất hoàn toàn, đường đất, làn tạm bằng cọc. Đó là giới hạn được chấp nhận. Khi đó app giữ làn cũ (`held`) hoặc dùng hành lang cố định, và **không cảnh báo**.

### 2.2. Mask: vì sao "đỉnh sáng tương đối" thay vì ngưỡng hay Canny

| Phương án | Hỏng ở đâu |
|---|---|
| Ngưỡng độ sáng tuyệt đối | Vạch trong bóng cây tối hơn mặt đường ngoài nắng, nên bị mất |
| Canny / gradient | Bắt mọi cạnh: bóng, vết nứt, mép xe, mép lan can. Lại cho 2 cạnh mỗi vạch, phải ghép đôi |
| Màu (vàng/trắng HSV) | Phụ thuộc cân bằng trắng của camera; ban đêm mất màu |
| **Đỉnh sáng tương đối (dự án dùng)** | Phải sáng hơn **cả hai** bên ở khoảng cách ±d (d theo bề rộng vạch ở hàng đó), với mức tương phản `max(14, 20 %)` |

Ba chi tiết làm bộ lọc này bền:
1. **So sánh tương đối với hai bên**, không so với giá trị tuyệt đối. Bóng râm làm tối cả vạch lẫn mặt đường như nhau, nên tỷ lệ giữ nguyên.
2. **Hai bên phải "cùng một bề mặt"** (|trái − phải| ≤ 35). Mép lan can, bó vỉa, thành xe có vật liệu khác nhau ở hai bên, nên bị loại. Đây là cách sửa lỗi "chân lan can bị nhận thành vạch".
3. **d theo bề rộng vạch ở từng hàng.** Vạch 15 cm rộng 1 px ở xa và 10 px ở gần. Bộ lọc đỉnh sáng chỉ khớp với dải đúng bề rộng, nên nó vừa là bộ dò vừa là bộ lọc kích thước.

**Vì sao lọc trung vị dọc 3 điểm mà không lọc vuông 3×3?**
- Vạch làn gần như **dọc** trong ảnh. Trung vị dọc giữ nguyên vạch, kể cả vạch chỉ rộng 1 px ở xa.
- Trung vị 3×3 sẽ xoá vạch 1 px.
- Hạt nhiễu và ánh lấp lánh thì nhỏ theo cả hai chiều, nên trung vị dọc vẫn xoá được chúng.

### 2.3. Vì sao tìm vạch trong BEV thay vì trong ảnh

BEV (ảnh nhìn từ trên xuống) ở đây phủ x ±6 m, z 0–40 m, ô 5×10 cm:
- **Cửa sổ trượt kích thước cố định theo mét.** Trong ảnh, cửa sổ phải co giãn theo hàng, phức tạp và dễ sai.
- **Kiểm tra hình dạng có nghĩa vật lý.** "Vệt dài ≥ 0,8 m, dài gấp ≥ 2,5 lần bề ngang, rộng ≤ 0,45 m" chỉ phát biểu được trên mặt đất. Vết nứt ngang, vạch đi bộ, mũi tên đều bị loại bằng hình dạng.
- **Mô hình vạch trở nên đơn giản:** `x(z) = c0 + c1·z + c2·z²` (vị trí, hướng, độ cong). Đây là xấp xỉ bậc hai của đường cong clothoid dùng khi thiết kế đường thật. Trong ảnh, cùng vạch đó là một đường cong phối cảnh khó mô tả.

**Đánh đổi:**
- BEV chỉ đúng khi đường phẳng.
- Gặp dốc hay đỉnh dốc, hai vạch trong BEV loe ra hoặc chụm lại.
- Code chặn bằng điều kiện "bề rộng làn xa và gần chênh ≤ 0,9 m". Vượt quá thì coi là đo hỏng, không phải làn đổi bề rộng.

### 2.4. Khớp đường cong: vì sao Tukey IRLS, trọng số đều theo hàng, độ cong có điều kiện

**Vì sao không dùng bình phương tối thiểu thường?**
- Hàm mất mát bình phương cho điểm sai ảnh hưởng tăng theo bình phương độ lệch.
- Một vệt bóng cách vạch 1 m kéo đường fit lệch nhiều hơn mười điểm đúng.

**Vì sao không dùng RANSAC cho bước này?**
- RANSAC tốt khi phải tìm mô hình giữa rất nhiều điểm sai (dùng ở hiệu chỉnh mục 1.4, nơi chưa biết vạch nằm đâu).
- Khi đã có cửa sổ trượt khoanh vùng, phần lớn điểm là đúng. IRLS cho kết quả mượt hơn và xác định hơn: RANSAC ngẫu nhiên, nên hai lần chạy cho hai kết quả hơi khác, gây rung.

**Tukey IRLS (bình phương tối thiểu lặp có trọng số, hàm Tukey)**
- Fit, tính phần dư, rồi gán trọng số `(1 − (r/c)²)²` cho điểm lệch vừa, 0 cho điểm lệch quá xa. Lặp lại vài lần.
- Hàm Tukey **bỏ hẳn** điểm sai lớn. Hàm Huber thì vẫn cho chúng ảnh hưởng tuyến tính.

**Vì sao mỗi hàng BEV có trọng số như nhau?**
- Ở gần, vạch dày nhiều pixel; ở xa chỉ 1 pixel.
- Nếu mỗi pixel là một phiếu, đoạn gần quyết định toàn bộ và độ cong bị bỏ qua.
- Gán đều theo hàng nghĩa là mỗi đoạn 10 cm đường đóng góp như nhau, đúng với vật lý.

**Vì sao chỉ thêm độ cong khi "đáng kể"?**
- Đây là bài toán chọn mô hình (đánh đổi thiên lệch và phương sai).
- Thêm tham số `c2` thì luôn giảm phần dư, kể cả khi đường thẳng, vì nó khớp vào nhiễu.
- Điều kiện "độ uốn trên đoạn khớp > 3 lần phần dư" là một kiểm định ý nghĩa đơn giản.
- Con số 3 không ngẫu nhiên: với 1,5, một vệt phản chiếu kính chắn gió đã bẻ cong đường thẳng (chú thích `curv_sig`).

### 2.5. Khớp chung hai vạch song song

Trái và phải dùng **chung** hướng `c1` và độ cong `c2`, chỉ khác vị trí `c0`:

```
x_trái(z)  = c0_L + c1·z + c2·z²
x_phải(z)  = c0_R + c1·z + c2·z²
```

- Hai vạch của một làn **thật sự** song song. Đây là ràng buộc vật lý, không phải giả định tiện tay.
- Ràng buộc giảm số tham số từ 6 xuống 4, trong khi dữ liệu của cả hai bên cùng nuôi `c1, c2`.
- Hệ quả: vạch đứt (3 m sơn, 9 m trống) hay vạch mòn, vốn không đủ điểm để tự xác định độ cong, **mượn** độ cong của vạch liền bên kia.

### 2.6. Kalman: vì sao trạng thái `[c0, tốc_độ_ngang, c1, c2]`, và vì sao nhiễu đo lấy từ hiệp phương sai của fit

- **Có thành phần tốc độ ngang** vì vị trí ngang thay đổi liên tục khi lái. Mô hình vận tốc hằng cho phép dự đoán giữa các khung, và cho ra ngay tốc độ dạt ngang (dùng cho LDW).
- **Tốc độ ngang tự tắt dần** (`kf_rate_tau = 1,5 s`) khi không có đo. Nếu không, mất vạch vài giây là dự đoán trôi vô hạn.
- **Nhiễu quá trình nhỏ cho `c1, c2`**: hướng và độ cong của đường đổi chậm. Nếu để `c2` biến thiên nhanh, mỗi khung nhiễu sẽ uốn cong vạch.
  - Chú thích còn nhắc lỗi ngược lại của v2: nhiễu `c2` *quá* nhỏ cộng khởi tạo đường thẳng làm "làn lúc nào cũng thẳng".
- **Nhiễu đo R = ma trận hiệp phương sai đầy đủ của fit**, không phải hằng số. Đây là điểm tinh tế nhất:
  - Fit nhiều điểm, phần dư nhỏ thì R nhỏ, Kalman tin đo, vạch khoá ngay.
  - Fit ít điểm, phần dư lớn thì R lớn, vạch gần như không nhúc nhích.
  - Bộ lọc tự điều chỉnh mức tin theo chất lượng từng khung, không cần ngưỡng "nhận/bỏ" cứng.
  - Ma trận đầy đủ (không chỉ đường chéo) giữ được tương quan giữa `c0` và `c1`: chúng tương quan mạnh khi điểm chỉ phủ đoạn gần.
- **Hệ số thổi phồng 16** (`kf_r_infl`):
  - Công thức hiệp phương sai của bình phương tối thiểu giả định các điểm độc lập.
  - Nhưng các hàng BEV liền nhau đến từ cùng một vài pixel ảnh (phép nắn phối cảnh nội suy). Chúng không độc lập.
  - Không thổi phồng thì bộ lọc tin đo quá mức, và vạch lại rung.

### 2.7. Vì sao tách "làn để hiển thị" và "làn để tính"

`LaneOutput` có hai bộ:
- `left / right`: làm mượt, có hằng số thời gian 0,12–0,5 s, dùng để vẽ và cho LDW.
- `left_trk / right_trk`: phép đo mới nhất được chấp nhận, **không trễ**, dùng để xét xe có nằm trong làn mình không.

Lý do là một đánh đổi cơ bản của mọi bộ lọc: **mượt thì trễ, nhanh thì rung.**
- Mắt người cần mượt.
- Phép xét "xe kia có trong làn mình không" cần đúng vị trí lúc này. Trễ 0,3 s khi chuyển làn có thể gán nhầm xe dẫn đầu.

Dùng một tín hiệu cho cả hai mục đích thì phải hy sinh một bên.

---

<a id="3"></a>
## 3. Cảnh báo lệch làn (LDW)

### 3.1. Vì sao dùng "khoảng hở bánh xe – vạch" theo mét

- `margin = khoảng cách vạch − nửa bề rộng xe (0,92 m)`.
- Cảnh báo dựa trên hình học của **bánh xe**, đúng định nghĩa của chuẩn ISO 17361: chạm vạch, vượt vạch 0,30 m.
- Dùng "lệch tâm làn" thì sai với làn rộng hẹp khác nhau: lệch 0,5 m trên làn 3,75 m vẫn an toàn, trên làn 2,8 m đã chạm vạch.

### 3.2. Vì sao cảnh báo theo sự kiện thay vì theo trạng thái

Đo trên dữ liệu thật: tài xế chạy đè vạch đứt hàng phút. Nếu cảnh báo khi `margin ≤ 0`, app kêu **50–75 % thời gian**, và tài xế sẽ tắt nó.

Đây là vấn đề kinh điển của mọi hệ cảnh báo (alarm fatigue). Một hệ cảnh báo sai nhiều **tệ hơn** không có, vì nó dạy người dùng phớt lờ cả cảnh báo đúng.

Lời giải là máy trạng thái có "chốt":
- Báo một lần, giữ 2,5 s.
- Chỉ "lên cò" lại khi bánh xe quay vào trong 0,30 m.
- Báo tiếp nếu vẫn ra xa thêm 0,40 m.

Mỗi luật còn lại đều sửa một kiểu báo sai cụ thể:

| Luật | Kiểu báo sai nó chặn |
|---|---|
| Phải đúng 0,25 s mới bật, hết 0,40 s mới tắt | Nhiễu đo một hai khung |
| Vị trí nhảy ≥ 1,2 m thì im 2 s | Vừa chuyển làn: vạch "trái" mới chính là vạch "phải" cũ |
| Vừa báo trái thì không báo phải trong 5 s | Tài xế giật lái ngược lại sau cảnh báo |
| Bên vạch được *tổng hợp* (không thấy thật) không bao giờ báo | Không cảnh báo dựa trên điều mình chỉ đoán |

### 3.3. Vì sao tắt TLC (thời gian tới khi chạm vạch)

- `TLC = margin / tốc_độ_ngang`.
- Tốc độ ngang là **đạo hàm** của vị trí, mà đạo hàm khuếch đại nhiễu: nhiễu 4 mm/khung ở 30 Hz thành ±0,12 m/s.
- Xe lắc nhẹ trong làn (bình thường) cho TLC < 1 s rất thường xuyên.
- TLC chỉ có ích khi có tín hiệu lái (góc vô‑lăng, xi‑nhan) để biết đó là cố ý hay vô ý. Dự án không đọc được các tín hiệu này (OBD chỉ đọc tốc độ).

---

<a id="4"></a>
## 4. Phát hiện xe: NanoDet, letterbox, ô nhìn xa, INT8

### 4.1. Vì sao NanoDet‑Plus

- NanoDet‑Plus‑m ở 320 px khoảng 0,9 GFLOPs.
- YOLOv8n ở 640 px khoảng 8,7 GFLOPs. Ở 320 px khoảng 2,2 GFLOPs nhưng giảm mạnh độ chính xác với vật nhỏ.
- Đặc điểm của NanoDet‑Plus hợp với CPU yếu:
  - Đầu dò **không anchor** (anchor-free), mỗi vị trí đoán một hộp.
  - Hồi quy hộp bằng **phân phối** (Generalized Focal Loss, `reg_max = 7`): mỗi cạnh hộp là kỳ vọng của một phân phối 8 bin. Cho biên chính xác hơn khi hộp nhỏ hoặc mờ.
  - Backbone ShuffleNetV2: tích chập nhóm và tráo kênh, ít phép nhân, hợp với NEON.
- Huấn luyện trên COCO, nên đã có sẵn xe con, xe máy, xe đạp, bus, tải. Không cần tự gán nhãn dữ liệu xe.

### 4.2. Ba lỗi "đúng mô hình, sai đầu vào" đã sửa

Chú thích đầu `nanodet_engine.hpp` ghi ba lỗi. Chúng là bài học chung cho mọi mô hình triển khai:

1. **BGR với mean/std riêng.**
   - Mạng học trên ảnh chuẩn hoá theo đúng thống kê lúc huấn luyện.
   - Đảo kênh đỏ–xanh thì đèn hậu đỏ thành xanh, mạng thấy một thế giới khác.
   - Không báo lỗi nào, chỉ kém đi lặng lẽ. Đây là loại lỗi nguy hiểm nhất.
2. **Tâm ô lưới là `x·stride`, không phải `(x + 0,5)·stride`.** Lệch nửa ô làm mọi hộp lệch 4–32 px, đủ làm IoU với tracker tụt.
3. **Letterbox thay vì kéo giãn.**
   - Ép 640×360 thành 320×320 làm xe dẹt 1,8 lần theo chiều dọc.
   - Mạng học hình dạng xe ở tỷ lệ thật; xe dẹt nằm ngoài phân phối huấn luyện.

### 4.3. Ô nhìn xa: tận dụng vùng đệm để mua thêm pixel ở 60 m

Vấn đề là ngân sách pixel:
- Xe 1,8 m ở 60 m rộng `457·1,8/60 ≈ 14 px` trên ảnh 640 px.
- Qua letterbox về 320 px còn **7 px**, dưới ngưỡng phát hiện tin cậy của NanoDet (`min_box_px = 6` là ranh giới).

Lời giải:
- Letterbox 640×360 vào 320×320 thì ảnh chính chỉ chiếm khoảng 320×180. Phần dưới khoảng 128 hàng là **vùng đệm bỏ không**.
- Code đặt vào đó một dải đường quanh điểm tụ **ở độ phân giải gốc** (tỷ lệ 1:1, tức gấp đôi ảnh chính).
- Xe ở 60 m trong ô này lại rộng 14 px.
- **Chi phí suy luận không đổi**, vì đầu vào vẫn 320×320.

Chi tiết đúng kỹ thuật:
- Ô bắt đầu ở hàng chia hết cho 32 (stride lớn nhất), cách ảnh chính ≥ 8 px.
- Lý do: các ô lưới của stride lớn không trải qua ranh giới hai ảnh, nên không sinh hộp "lai".
- Hộp trong ô xa phải nằm trọn trong ô (không chạm mép cắt) rồi mới được đổi toạ độ và gộp NMS với ảnh chính.

**Vì sao không chạy hai lần (cả ảnh + vùng xa)?** Gấp đôi thời gian. Ô nhìn xa cho cùng lợi ích ở vùng quan trọng nhất mà không tốn thêm.

### 4.4. INT8: vì sao lượng tử hoá tĩnh, theo kênh, hiệu chỉnh trên ảnh dashcam thật

Kết quả đo:
- NanoDet: 151 → 85 ms. Biển báo: 641 → 324 ms.
- Độ chính xác: AP50 của NanoDet 0,466 → 0,465.

**Vì sao nhanh?** Phép nhân‑cộng INT8 trên NEON xử lý 16 phần tử mỗi lệnh (FP32 chỉ 4). Băng thông bộ nhớ cho trọng số và activation giảm 4 lần — trên Pi thường đây mới là nút cổ chai.

| Lựa chọn | Vì sao |
|---|---|
| **Tĩnh** (thang đo activation cố định) thay vì động | Lượng tử hoá động phải đo min/max activation mỗi lần chạy, tốn thời gian và mất lợi thế trên CPU yếu |
| **Theo kênh** (mỗi bộ lọc một thang đo) | Các bộ lọc trong một lớp có biên độ rất khác nhau; một thang chung làm bộ lọc nhỏ mất hết độ phân giải |
| **QDQ** (chèn nút Quantize/Dequantize) | Định dạng ONNX Runtime tự gộp thành phép INT8, và vẫn mở được bằng công cụ chuẩn |
| **Hiệu chỉnh trên ảnh dashcam 640×360 thật** | Thang đo activation phụ thuộc phân phối ảnh. Hiệu chỉnh trên ảnh COCO (người, đồ vật trong nhà) cho thang sai với ảnh đường phố, nhất là ban đêm |

Biển báo INT8 cho điểm thấp hơn FP32 khoảng 0,04, nên ngưỡng hạ từ 0,40 xuống 0,35. Lượng tử hoá làm lệch cả **hiệu chỉnh xác suất** chứ không chỉ độ chính xác, nên ngưỡng phải chỉnh theo.

### 4.5. Ngưỡng ngày/đêm có trễ

- Đêm: ngưỡng điểm 0,20 thay vì 0,30, vì xe tối màu, ít chi tiết nên mạng cho điểm thấp hơn.
- Chuyển sang đêm khi độ sáng trung bình mặt đường < 55, về ngày khi > 65.
- Khoảng 55–65 là vùng trễ, để đi qua bóng cầu vượt không bật/tắt liên tục.

---

<a id="5"></a>
## 5. Theo vết và bù trễ

### 5.1. Vì sao tracker kiểu SORT (không dùng đặc trưng ngoại hình như DeepSORT)

- DeepSORT thêm một mạng trích đặc trưng ngoại hình cho mỗi hộp, để ghép lại xe sau khi bị che lâu.
- Ở đây camera đi cùng chiều với xe trước; xe hiếm khi bị che lâu rồi xuất hiện lại.
- Một mạng thứ tư không có chỗ trong ngân sách CPU.
- Hình học (IoU + khoảng cách tâm, cùng loại xe) đủ dùng. Ghép tham lam (greedy) thay vì thuật toán Hungarian: với dưới 10 xe, kết quả gần như giống nhau mà đơn giản hơn.

### 5.2. Trạng thái 8 chiều `[cx, cy, w, h, vx, vy, vw, vh]`, chạy theo dt thật

- **Dự đoán cả tốc độ thay đổi kích thước** (`vw, vh`): xe tới gần thì hộp phình ra. Giữa hai lần detector, hộp vẫn phình đúng nhịp.
- **dt thật thay vì "1 khung"**: detector chạy 4–8 Hz không đều. Mô hình giả định khung đều sẽ dự đoán sai khi nhịp dao động.

### 5.3. Vòng đời đếm theo *lần chạy detector*, không theo giây

Chú thích ghi lại lỗi gốc:
- Luật "3 lần khớp trong 0,5 s" không bao giờ thoả khi detector chỉ chạy 4 Hz, nên không xe nào được xác nhận.
- Đếm theo lần chạy detector thì logic độc lập với tốc độ phần cứng: chạy trên laptop 30 Hz hay Pi 4 Hz đều đúng.
- Giây chỉ còn làm cận trên (`max_coast_s = 1,5`).

### 5.4. Bù trễ bằng optical flow (`box_flow.hpp`)

**Bản chất vấn đề:**
- Kết quả detector thuộc về khung hình đã đưa vào **0,2 s trước**.
- Ở 60 km/h, xe trước có thể đã dịch vài chục pixel theo chiều ngang khi xe mình lắc.
- Đưa hộp cũ thẳng vào tracker là đưa **phép đo sai thời điểm**: Kalman sẽ kéo trạng thái về quá khứ.

**Lời giải:**
- Giữ bản xám thu nhỏ của khoảng 0,5 s gần nhất.
- Theo các điểm góc *bên trong* hộp (thụt vào trong, vì mép hộp chứa nền) bằng Lucas‑Kanade pyramid tới khung mới nhất.
- Dịch hộp theo **trung vị** độ dịch, co giãn theo **trung vị** thay đổi khoảng cách giữa các cặp điểm.

Vì sao từng chi tiết:
- **Trung vị** thay vì trung bình: vài điểm rơi vào nền (cây, đường) chuyển động khác xe. Trung vị bỏ qua chúng nếu dưới 50 %.
- **Ảnh thu nhỏ**: Lucas‑Kanade trên 320 px tốn khoảng 1–2 ms. Chuyển động lớn đã có pyramid lo.
- **Chỉ sửa hộp, không đưa flow vào Kalman mỗi khung**: đã thử, không tốt thêm (`README_VI.md`). Lý do có thể là flow giữa các khung liền nhau tương quan mạnh với dự đoán vận tốc của Kalman, nên không thêm thông tin mới mà thêm nhiễu.

Kết quả đo: IoU trung bình tăng trên cả 6 clip (cao tốc 0,57 → 0,67–0,68).

**Giới hạn cố hữu:**
- Flow chỉ "mang" được xe **đã biết**.
- Xe **mới** phải chờ lần detector kế (tới 0,25 s), cộng 0,2 s trễ, cộng một lần khớp nữa để xác nhận.
- Tổng khoảng **0,4–0,6 s** từ khi xe xuất hiện đến khi được xét cảnh báo. Đây là thành phần lớn nhất của độ trễ hệ thống (mục 7).

### 5.5. Xe dẫn đầu và "trong làn"

- **"Trong làn" = bề rộng xe (mét) chồng lên hành lang làn**, chứ không phải "tâm hộp nằm giữa hai vạch trong ảnh". Lý do: ảnh phối cảnh làm xe ở làn bên trông như lấn vào làn mình.
- **Trễ 7/10 vào, 3/10 ra**, trên bộ nhớ 10 khung. Xe đi sát vạch không làm lead đổi liên tục.
- **Ngoài 40 m, vạch kéo thẳng theo hướng tại 40 m.** Không dùng đa thức bậc hai, vì ngoại suy `c2·z²` ra 65 m từng đặt một xe tải vào làn mình dù nó ở ngoài 1 m. Ngoại suy đa thức ngoài vùng dữ liệu luôn nguy hiểm; ngoại suy tuyến tính an toàn hơn.
- **Chỉ đổi lead khi xe kia gần hơn ≥ 3 m trong 0,3 s; giữ lead 0,4 s khi bị che.** Cảnh báo phải bám một đối tượng ổn định.
- **Tạt đầu**: tốc độ ngang hướng vào làn ≥ 0,7 m/s, kéo dài 0,4 s. Xe vừa vượt mình từ mép ảnh phải ở trọn trong ảnh 1 s mới được tin, vì hộp bị cắt ở mép cho tốc độ ngang giả.

---

<a id="6"></a>
## 6. Đo khoảng cách và lọc khoảng cách

### 6.1. Hai phép đo độc lập, trộn theo nghịch đảo phương sai

`estimateRange()`:

```
z_w = W·f / w_px                 (theo bề rộng)      phương sai tương đối ≈ (1,5/w_px)² + 0,01
z_g = h·f / (y_đáy − v_h)        (theo điểm chạm đất)  phương sai tương đối ≈ (4/Δv)²
z   = (z_w/var_w + z_g/var_g) / (1/var_w + 1/var_g)
```

**Vì sao hai phép?** Chúng hỏng ở những chỗ khác nhau, nên bổ sung cho nhau.

| | Theo bề rộng | Theo điểm chạm đất |
|---|---|---|
| Phụ thuộc | Xe rộng đúng 1,8 m (±10 %) | Đường phẳng, chân trời đúng, thấy đáy xe |
| Nhiễu chủ yếu | Mép hộp ±1,5 px | Xe chồng chềnh ±4 px |
| Ở 20 m | 41 px, nhiễu ±4 % | Δv = 31 px, nhiễu ±13 % |
| Ở 60 m | 14 px, nhiễu ±11 % | Δv = 10 px, nhiễu ±39 % |

**Trộn theo nghịch đảo phương sai** là ước lượng tuyến tính có phương sai nhỏ nhất cho hai phép đo độc lập (cùng công thức với bước cập nhật Kalman). Nó tự động:
- ở gần dùng cả hai;
- ở xa gần như chỉ dùng bề rộng (bảng trên).

Con số 4 px trong `var_g` chính là mức chồng chềnh ±0,5° tính ở mục 1.2.

**Các trường hợp đặc biệt đều có lý do vật lý:**
- Hộp chạm mép trái/phải ảnh: bề rộng thấy được nhỏ hơn thật, `z_w` sẽ quá gần (lỗi cũ "LEAD 2,8 m" bên cạnh). Chỉ dùng điểm chạm đất.
- Đáy xe bị capô che: điểm chạm đất không thấy. Chỉ dùng bề rộng, nhưng không gần hơn đường capô.

### 6.2. Bộ lọc khoảng cách `[z, ż]` cho từng xe

- **Nhiễu đo tỷ lệ theo khoảng cách**: `σ = 0,5 + 0,08·z` (tức 8 %). Đúng với bản chất "sai số tương đối hằng" của phép đo theo bề rộng. Nhiễu hằng số sẽ quá tin ở xa và quá nghi ở gần.
- **Cổng ngoại lai 4σ, khởi tạo lại sau 3 lần bị loại liên tiếp.** Một phép đo hỏng (hộp nhảy sang xe khác) bị bỏ. Nhưng nếu 3 lần liền "hỏng" thì chính bộ lọc mới sai (ví dụ tracker vừa đổi xe), nên khởi tạo lại.
- **`ż` lấy từ hồi quy tuyến tính trên cửa sổ 1,5 s**, kèm sai số chuẩn của độ dốc.
  - "Đang áp sát" chỉ được tin khi độ dốc vượt sai số của chính nó và track đã đủ 0,8 s tuổi.
  - Lấy đạo hàm của tín hiệu nhiễu cần đủ thời gian để nhiễu trung bình bớt. Vì vậy `ż` tốt ở gần, kém ở xa.

---

<a id="7"></a>
## 7. Cảnh báo va chạm (FCW) và giới hạn vật lý của nó

### 7.1. Logic hiện tại

| Mức | Điều kiện |
|---|---|
| 1 | đang chạy và ≤ 18 m; hoặc khoảng thời gian bám đuôi (headway) < 0,8 s (khi có tốc độ OBD); hoặc đang áp sát và < 6 m |
| 2 | đang chạy và ≤ 10 m; hoặc đang áp sát và < 3,5 m |

Tăng mức ngay lập tức, giảm sau 0,5 s. "Đang chạy" nghĩa là tốc độ > 2 m/s.

**Vì sao không dùng TTC tính từ khoảng cách?**
- `TTC = z / ż`, mà `ż` là đạo hàm của khoảng cách đã nhiễu (mục 6.2).
- Ở 40 m, z nhiễu ±7 %, nên ż cần hơn 1 s hồi quy mới ổn, tức TTC đến muộn hơn 1 s.
- Code gọi đó là "muộn và nhiễu". Quyết định không dùng nó là đúng.

### 7.2. Nhưng ngưỡng khoảng cách cố định là cảnh báo "gần quá", không phải cảnh báo va chạm

Quãng đường cần để dừng trước xe **đứng yên**, giả định phản xạ 1 s và phanh 7 m/s²: `d = v·1 + v²/14`.

| Tốc độ | 18 m tương đương | Cần |
|---|---|---|
| 30 km/h (8,3 m/s) | 2,2 s | 13 m — 18 m đủ |
| 50 km/h (13,9 m/s) | 1,3 s | 28 m |
| 72 km/h (20 m/s) | 0,9 s | 49 m |
| 100 km/h (27,8 m/s) | 0,65 s | 83 m |

- Trong phố và khi kẹt xe, thiết kế hiện tại hợp lý. Đó cũng là lý do có điều kiện "đang chạy": để không kêu khi bò 5 km/h.
- Trên cao tốc, gặp xe đứng yên (tình huống FCW quan trọng nhất), cảnh báo ở 18 m đến khi va chạm đã không tránh được.
- Có tốc độ OBD thì điều kiện headway < 0,8 s cứu được trường hợp **bám đuôi**, nhưng không cứu được trường hợp **xe phía trước đứng yên**.

### 7.3. Trần vật lý của cấu hình hiện tại

- Xe được phát hiện tin cậy tới khoảng 60 m (nhờ ô nhìn xa).
- Tốc độ lớn nhất còn dừng kịp trước vật đứng yên phát hiện ở 60 m: `v + v²/14 = 60`, tức **v ≈ 22,8 m/s ≈ 82 km/h**.
- Trừ độ trễ hệ thống khoảng 0,5 s (mục 5.4) thì còn **khoảng 75 km/h**.

Đây là trần của *cảm biến*, không phải của thuật toán. Không tối ưu code nào vượt qua được. Muốn cao hơn phải:
- tăng độ phân giải hoặc dùng ống kính hẹp hơn (thêm pixel cho vật ở xa); hoặc
- thêm radar.

### 7.4. Hướng đúng: TTC từ tốc độ phình to của hộp

Với vật ở khoảng cách z, kích thước trên ảnh là `s = S·f / z`. Lấy đạo hàm theo thời gian:

```
ṡ / s = −ż / z     →     TTC = z / (−ż) = s / ṡ
```

TTC tính trực tiếp từ **tỷ lệ phình to** của hộp, **không cần** f, h, chân trời hay bề rộng xe giả định. Cả ba nguồn sai số lớn nhất của mục 1 đều triệt tiêu. Đây là lý do các hệ thống một camera thương mại tính TTC theo cách này.

- `box_flow.hpp` **đã đo sẵn** đúng đại lượng cần: "scales by the median change of their spacing", tức trung vị thay đổi khoảng cách giữa các điểm đặc trưng.
- Phép đo này chính xác hơn bề rộng hộp nhiều, vì dùng hàng chục điểm thay vì hai mép hộp.
- Tích luỹ tỷ lệ này theo thời gian (lọc tương tự `[z, ż]`, nhưng trên `log s`) cho TTC sạch.
- Khi đó có thể thêm luật cảnh báo theo TTC (khoảng 2–2,7 s, như các bài thử của Euro NCAP), dùng được ở mọi tốc độ trong trần mục 7.3. Giữ ngưỡng 10/18 m cho kẹt xe.

---

<a id="8"></a>
## 8. Biển báo: detector + bộ đọc số + bỏ phiếu theo track

### 8.1. Vì sao dải 640×224 ở độ phân giải gốc

- Thời gian chạy tỷ lệ với số pixel: 640×640 mất 1170 ms, 640×224 mất 424 ms (đo trên Pi, FP32).
- Biển đặt trên cột cao 2–5 m, nên trong ảnh chúng nằm **quanh và trên chân trời**. Dải đặt sao cho 65 % ở trên chân trời.
- **Độ phân giải gốc, không thu nhỏ**: biển đã nhỏ (mục 8.5); thu nhỏ thêm là mất hẳn.

### 8.2. Vì sao tách thành hai mạng: detector + bộ đọc số

Phương án "một detector, mỗi giá trị tốc độ một lớp" (24 lớp tốc độ) bị loại vì:
1. **Thiếu dữ liệu.** Mỗi giá trị cần hàng trăm ảnh thật đủ điều kiện. Biển 5, 15, 25 km/h hầu như không có trong dữ liệu Việt Nam.
2. **Bài toán khác nhau về bản chất.**
   - "Ở đâu có biển tròn viền đỏ" là bài toán phát hiện, cần ngữ cảnh rộng.
   - "Số trong vòng tròn là gì" là bài toán đọc chữ, cần chi tiết hẹp.
   - Một mạng làm cả hai thì phải học cả hai trên cùng một ngân sách.
3. **Phân lớp có thể học hoàn toàn bằng dữ liệu tổng hợp.**
   - Chữ số trên biển theo đúng mẫu QCVN 41:2019, nên vẽ được chính xác.
   - `speed_sign_synth.py` vẽ biển với 10 font, rồi làm xấu như camera thật thấy: 12–64 px, mờ, nghiêng, nén JPEG, tối, chói.
   - Detector thì không học được bằng dữ liệu tổng hợp tốt như vậy, vì nền thật (cây, nhà, xe) quá đa dạng.

**Vì sao ảnh xám 32×32?**
- Màu không mang thông tin về chữ số (biển nền vàng và nền trắng đọc như nhau).
- Bỏ màu giảm 3 lần dữ liệu và tăng tính bất biến.
- 32×32 đủ cho chữ số ở 24 px; crop nhỏ hơn được phóng lên.

**Vì sao có lớp "không phải biển tốc độ"?**
- Detector gọi nhầm biển hạn chế chiều cao (P.117, "3,5m") là biển tốc độ.
- Bộ đọc số là tầng kiểm tra thứ hai. Mẫu âm được huấn luyện gồm P.115–P.118 và các biển đỏ khác.

### 8.3. Bỏ phiếu theo track: vì sao, và vì sao có trọng số

Một crop 14 px đơn lẻ đọc đúng khoảng 60–70 %. Nhiều lần nhìn độc lập cộng lại đáng tin hơn nhiều. Cộng xác suất có trọng số là xấp xỉ đơn giản của suy luận Bayes với nhiều quan sát.

| Thành phần | Vì sao |
|---|---|
| Trọng số tăng theo kích thước crop, crop < 12 px không bỏ phiếu | Crop nhỏ chứa ít thông tin; số 4 px ở biển dưới cầu vượt từng đọc ra "70" với độ tin 0,83 |
| Thắng khi đủ 0,9 phiếu **và** gấp 2 lần phiếu thứ nhì | Ngưỡng tuyệt đối chặn quyết định quá sớm; ngưỡng tương đối chặn quyết định khi hai giá trị ngang ngửa (60 và 80 dễ nhầm nhau) |
| Biển đôi gộp phiếu với nhau | Hai biển 100 cạnh nhau: một cái đọc đều ra 110. Gộp lại thì cái đúng thắng |
| Biển tốc độ chỉ hiện khi đã đọc ra số | Thà không hiện còn hơn hiện biển tốc độ không có số (thực chất là biển chiều cao) |

### 8.4. Bám biển bằng so khớp mẫu giữa hai lần chạy detector

Detector chạy khoảng 0,6–1 s/lần, nên chỉ kịp nhìn biển 1–2 lần (mục 8.5). Giữa các lần đó:
- **So khớp mẫu bằng tương quan chuẩn hoá** (`TM_CCOEFF_NORMED`) với crop gốc của detector, thử 3 tỷ lệ (biển to dần).
  - Luôn dùng crop của detector làm mẫu, không cắt lại từ khung vừa bám. Cắt lại mỗi khung sẽ cộng dồn lệch nhỏ và trượt khỏi biển.
- **Kiểm tra độ tương phản** (độ lệch chuẩn ≥ 15): mẫu nhỏ khớp cao với trời trơn.
- **Bắt hộp vào vòng đỏ** (`snapToRing`): so khớp mẫu tự nó trôi khi biển lớn dần. Viền đỏ là mốc tuyệt đối để kéo hộp về.
- **Chạy lại trên các khung đã lưu**: kết quả detector về muộn, nên bám tiếp qua các khung đã lưu từ lúc đó tới hiện tại.

**Sửa ngày 08/11: phiếu theo thời gian và phiếu cũ mờ dần**
- Khi bám ở 30 Hz, các khung liền nhau **không độc lập**: cùng độ mờ, cùng góc nhìn.
- Cộng phiếu mỗi khung là đếm một bằng chứng nhiều lần. Đó là cách biển 120 bị chốt thành "10" trong 0,4 s.
- Phiếu tính theo thời gian (0,5 phiếu mỗi 0,1 s) sửa việc đếm trùng.
- Phiếu mờ dần với hằng số thời gian 1 s, vì biển **to dần**: lần đọc mới luôn rõ hơn lần cũ, nên phải được nói nhiều hơn.

### 8.5. Bản chất thật: thiếu pixel

| Khoảng cách | Biển 0,7 m rộng | Ý nghĩa |
|---|---|---|
| 13 m | 24 px | đọc số chắc chắn |
| 27 m | 12 px | ngưỡng tối thiểu để bỏ phiếu |
| khoảng 33 m | 9–10 px | detector bắt đầu thấy |

- Biển đặt lệch 5 m sang lề ra khỏi khung khi còn cách khoảng 7 m.
- Cửa sổ đọc được là 27 m → 7 m: **1,2 s ở 60 km/h, 0,7 s ở 100 km/h**.
- Mọi cơ chế ở 8.3–8.4 là để vắt thông tin từ đúng khoảng thời gian ngắn ấy.

**Đòn bẩy lớn nhất không nằm ở thuật toán:**
- Camera đang chụp 640×480. Logitech C270 hỗ trợ 1280×720.
- Giữ 640 px cho làn và xe, nhưng **cắt biển từ ảnh 720p** để đọc số.
- Khoảng cách đọc được tăng gấp đôi (24 px ở khoảng 26 m), cửa sổ đọc dài gấp đôi, model không đổi.
- Chi phí: giải mã JPEG 720p mỗi khung. Có thể dùng bộ giải mã phần cứng `v4l2jpegdec`. Cần đo trên Pi.

---

<a id="9"></a>
## 9. Chuyển động của chính xe (ego-motion)

`ego_motion.hpp` ước lượng tốc độ quay (yaw), độ chúc (pitch), và tốc độ xe khi không có OBD, chỉ từ ảnh.

**Ý tưởng then chốt: tách quay khỏi tịnh tiến mà không cần biết độ sâu.**
- Dòng quang học của một điểm tĩnh = phần do quay (không phụ thuộc độ sâu) + phần do tịnh tiến. Phần tịnh tiến luôn hướng ra xa **tâm giãn nở** (FOE) và tỷ lệ với `tốc_độ / độ_sâu`, một đại lượng chưa biết.
- Vậy thành phần **vuông góc với tia từ FOE** không chứa tịnh tiến, dù điểm ở xa hay gần.
- Thành phần đó tuyến tính theo `(ωx, ωy, ωz)`, nên giải được bằng bình phương tối thiểu có trọng số Tukey. Xe chuyển động mà hộp bỏ sót sẽ có trọng số 0.
- FOE và phép quay giải xen kẽ nhau 3 lần.

**Vì sao làm vậy thay vì dùng con quay hồi chuyển?**
- Phần cứng không có IMU.
- Ảnh cho cả yaw lẫn độ chúc, và độ chúc chính là thứ làm hỏng chân trời (mục 1.2).

**Ứng dụng:**
- **Quỹ đạo dự kiến**: độ cong `k = ω / v`. Khi không có vạch, hành lang "xe mình sẽ đi" uốn theo khúc cua, nên xe phía trước trên khúc cua vẫn là lead.
- **Trạng thái rẽ có trễ**: vào > 6 °/s giữ 0,3 s, ra < 3 °/s. Chuyển làn đỉnh 2–5 °/s, cua cao tốc khoảng 3 °/s, rẽ ở ngã tư 15–40 °/s. Ngưỡng 6 °/s phân biệt được "rẽ ở ngã tư" với hai trường hợp kia.
- **Tốc độ từ ảnh**: điểm trên mặt đường có độ sâu `z = h/y` (đường phẳng), nên `tốc_độ = trung_vị(Δz) / dt`. Thang đo của nó là thang đo hiệu chỉnh, nên được gắn nhãn "visual" và không thay được OBD cho giai đoạn hiệu chỉnh B.

---

<a id="10"></a>
## 10. Kiến trúc thời gian thực trên 4 nhân

### 10.1. Vì sao ghim nhân thay vì để hệ điều hành tự chia

```
Nhân 0   : Qt (vẽ HUD) + GStreamer + 1 luồng biển báo
Nhân 1   : FAST PATH — mỗi khung: vạch làn, tracker, FCW
Nhân 2   : NanoDet INT8 (1 luồng)
Nhân 0+3 : biển báo INT8 (2 luồng)
```

- **Độ trễ của phần nhanh phải ổn định.** Nếu bộ lập lịch Linux đặt luồng NanoDet lên nhân 1 trong 85 ms, phần nhanh lỡ 2–3 khung, HUD giật, và cảnh báo trễ.
- **Bộ nhớ đệm.** Pi 4 có L2 1 MB dùng chung, L1 riêng mỗi nhân. Luồng nhảy nhân thì mất L1 nóng.
- **Bài học đã đo:** hai mô hình AI dùng chung nhân 3 làm nhân đó bận 98 % và cả hai cùng chậm. Hai luồng tranh một nhân chậm hơn nhiều so với tổng thời gian riêng, vì chuyển ngữ cảnh và phá bộ nhớ đệm.

**Vì sao NanoDet 1 luồng, biển báo 2 luồng?**
- Song song hoá trong một mô hình bị giới hạn bởi định luật Amdahl và băng thông bộ nhớ (Pi 4 có khoảng 4 GB/s thực tế).
- Mô hình nhỏ (NanoDet 85 ms) lợi ít khi thêm luồng mà lấy mất một nhân.
- Mô hình biển báo lớn hơn, chạy thưa, nên 2 luồng rút độ trễ một lần nhìn (quan trọng vì cửa sổ nhìn biển ngắn).

**Bài học về kế thừa affinity:**
- Luồng con thừa hưởng affinity của luồng tạo ra nó.
- Luồng giải mã của GStreamer, tạo từ luồng fast path, bị ép lên nhân 1, nên toàn vòng lặp chỉ còn khoảng 5 FPS.
- Luồng phụ của ONNX Runtime trong TSR cũng từng kế thừa nhân 1.
- Cách sửa: mở pipeline video trong một phạm vi tạm cho phép nhân 0+1; nạp model biển báo *sau khi* luồng TSR đã ghim nhân. Đây là lỗi rất khó thấy nếu không đo từng nhân.

### 10.2. Vì sao "nhiều nhịp" thay vì "đợi AI xong rồi mới xử lý khung"

- **Pipeline tuần tự**: mỗi khung chờ NanoDet, nên 85 ms/khung thành 12 FPS, và mọi thứ trễ thêm 85 ms.
- **Nhiều nhịp**: làn và FCW chạy ở 30 Hz với hộp xe đã được mang về hiện tại (mục 5.4). Độ trễ phần nhanh khoảng 10 ms.
- Đánh đổi: thông tin xe *mới* đến chậm hơn (mục 5.4). Thông tin xe *đã biết* luôn tươi.

Mẫu hình này có trong mọi hệ thống nhận thức của xe tự lái: tách tần số của bộ nhận dạng (chậm, đắt) khỏi tần số của bộ theo vết và điều khiển (nhanh, rẻ).

### 10.3. Nhịp phát video thử (sửa 08/11)

- Đọc fps thật của file.
- Video ≤ 30 fps phát theo fps của nó.
- Video > 30 fps vẫn xử lý 30 khung/s nhưng bỏ qua (chỉ `grab`, không giải mã ra BGR) số khung dư.
- Quan trọng không chỉ để xem đúng tốc độ: mọi đại lượng theo thời gian (`ż`, TTC, tốc độ ngang, debounce) sẽ sai theo cùng tỷ lệ nếu video chạy sai tốc độ.

---

<a id="11"></a>
## 11. Giao diện, web, độ tin cậy khi chạy

### 11.1. Vì sao vẽ bằng phần mềm vào framebuffer (`linuxfb`), không dùng GPU

- Màn ILI9486 nối qua **SPI**, không nối với bộ hiển thị của GPU. Mọi pixel phải đi qua CPU rồi qua dây SPI.
- Dùng OpenGL thì phải vẽ trên GPU, đọc ngược về CPU, rồi gửi SPI. Chậm hơn vẽ thẳng bằng CPU.
- 480×320×16 bit × 20 khung/s ≈ 49 Mbit/s, sát giới hạn SPI 32 MHz. Đó là lý do overlay để 20 fps.
- Không X11/Wayland: không cần trình quản lý cửa sổ cho một app toàn màn hình. Bỏ chúng thì boot nhanh hơn và image nhỏ hơn.

### 11.2. Vì sao gửi `HudState` một lần mỗi khung

- Qt chỉ cho sửa giao diện từ luồng chính.
- Mỗi lần gọi `invokeMethod` từ luồng khác là một sự kiện xếp hàng có cấp phát bộ nhớ.
- 14 lần gọi riêng lẻ mỗi khung từng gây tốn CPU và **xé trạng thái**: HUD có thể vẽ tốc độ của khung mới với cảnh báo của khung cũ.
- Một struct duy nhất thì nhất quán và rẻ.

### 11.3. Vì sao web dùng MJPEG tự viết, không WebRTC/HLS

- MJPEG (`multipart/x-mixed-replace`) không cần mã hoá video, không cần thư viện. Mọi trình duyệt xem được.
- Mỗi khung độc lập, nên mất gói không làm hỏng các khung sau.
- HLS trễ vài giây. WebRTC cần thư viện lớn và mã hoá H.264.
- Đánh đổi: tốn băng thông hơn H.264 khoảng 5–10 lần. Mạng Wi‑Fi nội bộ của Pi dư sức.

### 11.4. Ba lớp an toàn khi chạy

| Lớp | Bắt lỗi gì |
|---|---|
| systemd watchdog 10 s (`WATCHDOG=1` chỉ gửi khi pipeline khoẻ) | App còn sống nhưng vòng xử lý treo |
| `Restart=always`, 5 lần trong 2 phút thì khởi động lại máy | App chết liên tục: có thể driver hoặc thiết bị hỏng, khởi động lại cả máy |
| Watchdog phần cứng (15 s / 30 s) | Cả kernel treo |

Điểm tinh tế: watchdog chỉ được "nuôi" khi **pipeline khoẻ**, không phải khi tiến trình còn chạy. Một luồng UI sống trong khi luồng xử lý chết là kiểu treo phổ biến nhất mà kiểm tra tiến trình không thấy.

---

<a id="12"></a>
## 12. Yocto và hệ điều hành

### 12.1. Vì sao Yocto, không dùng Raspberry Pi OS

| Tiêu chí | Raspberry Pi OS | Yocto |
|---|---|---|
| Tái tạo y hệt | Gói cập nhật theo thời gian | Mọi layer ghim commit (`layers.lock`), build lại ra đúng image |
| Kích thước, dịch vụ chạy nền | Desktop, hàng trăm gói | Chỉ những gì khai báo trong `adas-image.bb` |
| Thời gian boot | Chờ mạng, X, nhiều dịch vụ | `adas.service` chạy ngay sau udev (`DefaultDependencies=no`) |
| Tối ưu biên dịch | Gói chung cho ARMv8 | `-mtune=cortex-a72 -O3` cho cả OpenCV, ONNX Runtime |
| Học được | Ít | Hiểu từng lớp: bootloader, kernel, rootfs, dịch vụ |

Đánh đổi: build lần đầu mất hàng giờ, và thêm một gói là một công thức (recipe) phải viết. Với sản phẩm nhúng thì đáng; với thử nghiệm nhanh thì không.

### 12.2. Những điểm cần lưu ý

- **`-ffast-math` trong `adas-app_1.0.bb`:**
  - Cờ này bao gồm `-ffinite-math-only`: trình dịch được phép giả định **không bao giờ có NaN/Inf**, và có thể biến `std::isfinite(x)` thành `true`.
  - `lane_detector.hpp` có 2 kiểm tra `std::isfinite` để bắt fit hỏng (dòng 1038 và 1094). Trên bản build cho Pi, chúng có thể đã bị xoá.
  - Bản laptop không dùng cờ này, nên thử trên laptop không phát hiện được.
  - Cách sửa an toàn: thêm `-fno-finite-math-only`. Vẫn giữ phần lớn lợi ích tốc độ của `-ffast-math` (gộp phép, đảo thứ tự cộng).
- **`debug-tweaks`**: root không mật khẩu, mở SSH. Chỉ hợp cho bản phát triển. Bản phát hành cần bỏ.
- **Thẻ SD và ghi liên tục**: lưu calib và cache QML là ghi ít, ổn. Nếu sau này ghi video hoặc log liên tục thì nên cân nhắc rootfs chỉ đọc + overlay, vì mất điện đột ngột trên xe là chuyện thường.

---

<a id="13"></a>
## 13. Bản đồ giới hạn và việc nên làm tiếp

### 13.1. Mỗi giới hạn đến từ đâu

| Giới hạn | Nguồn gốc | Loại |
|---|---|---|
| Khoảng cách xa nhiễu ±10–40 % | Một camera + xe chồng chềnh | Vật lý của cảm biến |
| Thang đo phụ thuộc giả định 1,8 m | Thang đo không quan sát được bằng một camera | Vật lý; sửa được bằng hiệu chỉnh OBD (đã có, chưa chạy thật) |
| FCW chỉ đủ dưới khoảng 75 km/h với vật đứng yên | Tầm phát hiện 60 m + độ trễ 0,5 s | Vật lý của cấu hình |
| Biển đọc được trong 0,7–1,2 s | 640 px chụp biển 0,7 m | Cấu hình camera |
| Xe mới cần 0,4–0,6 s | Detector 4–5 Hz + trễ 0,2 s + xác nhận 2 lần | Ngân sách CPU |
| Làn hỏng ở dốc, mất vạch | Giả định đường phẳng; không dùng học máy cho làn | Lựa chọn thiết kế, chấp nhận được |

### 13.2. Thứ tự đề xuất

1. **TTC từ tốc độ phình to của hộp** (mục 7.4): tận dụng phép đo đã có trong `box_flow`. Mở FCW cho tốc độ cao trong trần vật lý.
2. **Thêm `-fno-finite-math-only`** (mục 12.2): một dòng, chặn một lỗi tiềm ẩn.
3. **Chụp 720p, cắt biển từ ảnh gốc** (mục 8.5): gấp đôi tầm đọc số.
4. **Chạy hiệu chỉnh đầy đủ trên đường thật có OBD** (mục 1.3): biến mọi con số "mét" từ giả định thành đo được.
5. **Ghi một bộ dữ liệu có đáp án** (video + GPS + OBD, vài đoạn đo khoảng cách bằng thước laser): mọi kết quả hiện tại đều đo trên video không có đáp án khoảng cách.
6. **Ghi rõ phạm vi sử dụng** (FCW trong phố và dưới khoảng 75 km/h): trung thực với người dùng là một phần của an toàn.
