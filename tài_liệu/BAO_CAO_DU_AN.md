# BÁO CÁO DỰ ÁN
# Hệ thống hỗ trợ lái xe nâng cao (ADAS) dùng một camera trên Raspberry Pi 4

Cập nhật: 30/10/2026

---

## Mục lục

1. Giới thiệu
2. Tổng quan hệ thống
3. Cơ sở lý thuyết và ý tưởng thiết kế
4. Kết quả đánh giá
5. So sánh với các công nghệ tương đương
6. Hạn chế
7. Hướng phát triển
8. Kết luận
9. Phụ lục: lệnh build, deploy và biến cấu hình

---

## 1. Giới thiệu

### 1.1. Bối cảnh

ADAS (Advanced Driver Assistance Systems) là nhóm chức năng giúp tài xế nhận biết nguy hiểm sớm hơn. Ba chức năng cơ bản nhất là:

- **LDW** (Lane Departure Warning): cảnh báo lệch làn.
- **FCW** (Forward Collision Warning): cảnh báo va chạm phía trước.
- **TSR** (Traffic Sign Recognition): nhận dạng biển báo.

Trên xe mới, các chức năng này dùng phần cứng chuyên dụng: chip thị giác riêng, radar, camera đã hiệu chuẩn tại nhà máy. Xe đang lưu hành ở Việt Nam phần lớn không có những thứ đó. Thiết bị gắn thêm trên thị trường (camera hành trình có ADAS) thường chỉ có cảnh báo đơn giản và khó kiểm chứng.

### 1.2. Mục tiêu

Xây dựng một hệ thống ADAS **chỉ dùng một camera USB và một máy tính nhúng giá rẻ** (Raspberry Pi 4, không có NPU), chạy **thời gian thực 30 khung/giây**, gồm:

1. Phát hiện làn của xe mình và cảnh báo lệch làn.
2. Phát hiện, bám vết xe phía trước, đo khoảng cách tới ~60 m, tính thời gian va chạm (TTC) và cảnh báo.
3. Nhận dạng biển báo Việt Nam, đọc được số trên biển giới hạn tốc độ.
4. **Tự hiệu chuẩn** camera khi lắp lên bất kỳ xe nào, không cần đo tay.
5. Màn hình HUD trên LCD 3,5" và trang web giám sát qua Wi‑Fi.
6. Hệ điều hành nhúng tự dựng bằng Yocto: khởi động nhanh, chạy thẳng vào ứng dụng.

### 1.3. Phạm vi

Hệ thống chỉ **cảnh báo**, không can thiệp vào lái hay phanh. Đây là nguyên mẫu nghiên cứu, chưa phải sản phẩm an toàn đã chứng nhận.

---

## 2. Tổng quan hệ thống

### 2.1. Phần cứng

| Thành phần | Chi tiết |
|---|---|
| Máy tính | Raspberry Pi 4 Model B, 4 × Cortex‑A72 1,5 GHz, NEON SIMD, không có bộ tăng tốc AI |
| Camera | Camera USB UVC (MJPEG), hoặc video thử upload qua web |
| Màn hình | LCD SPI 3,5" 480×320, chip ILI9486, framebuffer RGB565, ~20 khung/s qua SPI 32 MHz |
| Kết nối | Wi‑Fi Access Point `pi4` (192.168.4.1), dashboard ở cổng 8080 |

### 2.2. Kiến trúc phần mềm

```mermaid
graph LR
    CAM[Camera / video] --> FAST
    subgraph "Nhân 1 — vòng chính 30 Hz"
      FAST[Giải mã + thu nhỏ 640x360] --> LANE[Vạch làn CV<br/>BEV + Kalman]
      FAST --> TRK[Tracker xe<br/>Kalman mỗi khung]
      LANE --> FCW[FCW / LDW]
      TRK --> FCW
      FCW --> OUT[HUD + telemetry]
    end
    subgraph "Nhân 2 — ~5-6 Hz"
      DET[NanoDet-Plus INT8<br/>+ khung nhìn xa]
    end
    subgraph "Nhân 0+3 — ~1-1,5 Hz"
      TSR[YOLO11s INT8 biển báo<br/>+ CNN đọc số]
    end
    FAST -. khung mới nhất .-> DET
    FAST -. dải quanh chân trời .-> TSR
    DET -- box + optical flow bù trễ --> TRK
    TSR -- biển đã xác nhận --> OUT
    OUT --> LCD[LCD QML]
    OUT --> WEB[Web /api/live]
    CAL[Tự hiệu chuẩn] --- LANE
    CAL --- TRK
```

Nguyên tắc: **vòng chính không bao giờ chờ mạng nơ‑ron.** Các mô hình AI chạy ở nhịp riêng trên nhân riêng và công bố kết quả mới nhất. Vòng chính lấy kết quả đó, dời về thời điểm hiện tại rồi dùng.

### 2.3. Mã nguồn chính (`sources/meta-adas/recipes-apps/adas-app/files/adas-app/`)

| File | Vai trò |
|---|---|
| `CameraWorker.h` | Thu ảnh, điều phối các luồng, ghép kết quả, telemetry |
| `lane_detector.hpp` | Mask vạch, BEV, cửa sổ trượt, fit bền vững, Kalman, LDW, giữ làn |
| `bev_transformer.hpp`, `road_geometry.hpp` | Hình học camera ↔ mặt đường, ước lượng khoảng cách |
| `nanodet_engine.hpp`, `dual_engine_pipeline.hpp` | Chạy NanoDet (ONNX Runtime), khung nhìn xa |
| `detection_filter.hpp`, `box_flow.hpp` | Lọc box vô lý, bù trễ bằng optical flow |
| `vehicle_tracker.hpp` | Bám vết, khoảng cách, TTC, chọn xe dẫn đầu, FCW |
| `calibration_manager.hpp`, `auto_calibrator.hpp` | Tự hiệu chuẩn và giám sát |
| `traffic_sign_engine.hpp` | Biển báo, đọc số tốc độ, bỏ phiếu theo track |
| `MjpegServer.hpp` | HTTP server, dashboard web |
| `qml/` | Giao diện HUD |
| `tools/` | Sinh dữ liệu, train, lượng tử hóa, đánh giá |

---

## 3. Cơ sở lý thuyết và ý tưởng thiết kế

Mỗi mục gồm ba phần: **lý thuyết**, **cách làm trong dự án**, và **vì sao chọn cách đó**.

### 3.1. Hình học camera: từ điểm ảnh ra mét

**Lý thuyết.** Theo mô hình camera lỗ kim (pinhole), một điểm trên mặt đường phẳng ở khoảng cách *z* phía trước và lệch ngang *x* hiện lên ở hàng ảnh *y* và cột *u*:

```
y − y_h = f · h / z          u − u_0 = f · x / z
```

Trong đó:

- *f* là tiêu cự tính bằng pixel.
- *h* là chiều cao camera.
- *y_h* là **đường chân trời**: hàng ảnh mà mọi đường song song trên mặt đường cùng hội tụ về. Điểm hội tụ đó là **điểm tụ** (vanishing point).
- *u_0* là cột của điểm tụ; nó cho biết góc lệch (yaw) của camera.

Đảo công thức, ta có khoảng cách theo điểm chạm đất của xe:

```
z_g = f · h / (y_đáy − y_h)
```

Nếu biết bề rộng thật *W* của xe (ô tô ~1,8 m), ta có thêm một cách đo nữa:

```
z_w = W · f / w_pixel
```

**Sai số tăng theo bình phương khoảng cách.** Lệch 1 pixel ở hàng đáy xe gây sai số khoảng cách:

```
Δz ≈ z² / (f · h)
```

Với *f·h* ≈ 300 (giá trị đo được trên camera thử):

| Khoảng cách | Sai số do 1 pixel |
|---|---|
| 10 m | ≈ 0,3 m |
| 25 m | ≈ 2 m |
| 60 m | ≈ 12 m |

**Cách làm và lý do:**

- **Hai cách đo được hợp nhất bằng trọng số nghịch phương sai** (`road_geometry.hpp::estimateRange`).
  - Đo theo mặt đất có phương sai ∝ (4/Δy)². Nó chính xác ở gần, và không phụ thuộc loại xe.
  - Đo theo bề rộng có phương sai ∝ (1,5/w)² + 10% (do bề rộng xe thật không cố định). Nó chịu được việc chân trời hơi sai.
  - Phép hợp nhất tự nghiêng về cách nào đang tin cậy hơn.
- Xe bị mép ảnh cắt thì chỉ dùng điểm chạm đất, vì bề rộng nhìn thấy nhỏ hơn thật sẽ làm xe "gần" giả.
- Mọi phép đo đều phụ thuộc *y_h*, *u_0*, *f·h*. Vì vậy **hiệu chuẩn là nền móng của cả hệ thống** (mục 3.7).

### 3.2. Ảnh nhìn từ trên xuống (BEV / IPM)

**Lý thuyết.** Inverse Perspective Mapping chiếu ngược ảnh camera lên mặt phẳng đường. Trên ảnh BEV:

- Hai vạch làn song song trở lại thành song song.
- Bề rộng vạch sơn là hằng số (~15 cm) ở mọi khoảng cách.
- Đơn vị là mét.

**Cách làm.** Ảnh BEV có kích thước 12 m ngang × 40 m dọc, ô 5 cm × 10 cm (`bev_transformer.hpp`). Bảng remap được tính một lần rồi tái dùng, nên `cv::remap` chạy nhanh bằng NEON.

**Lý do.** Mọi kiểm tra hình học trở nên đơn giản và có ý nghĩa vật lý:

- vạch dày quá 0,45 m thì không phải sơn;
- làn rộng 2,6–4,4 m;
- hai vạch phải song song.

Các vật đứng thẳng như lan can, cột, thân xe bị kéo dài và loe rộng trong BEV, nên dễ loại bỏ.

### 3.3. Phát hiện vạch làn và cảnh báo lệch làn

**Lý thuyết và cách làm (`lane_detector.hpp`):**

1. **Mask vạch (ridge filter).** Vạch sơn là một dải *sáng hơn hai bên*, với bề rộng phù hợp phối cảnh tại hàng đó.
   - Hai bên dải sáng phải *cùng là mặt đường*. Nhờ vậy mép lan can, bó vỉa và bóng cây bị loại.
   - Dùng **tương phản tương đối** nên vạch trong bóng râm vẫn bắt được.
   - Lọc trung vị theo chiều dọc để xóa nhiễu muối và lóa.
2. **Lọc thành phần liên thông trong BEV.** Chỉ giữ vệt dài ≥ 0,8 m và dài ≥ 2,5 lần bề ngang. Cách này loại vạch qua đường, chữ, mũi tên và vết nứt.
3. **Cửa sổ trượt.**
   - Lúc chưa bám: histogram tìm đỉnh gần xe nhất trong hành lang [0,8; 2,9] m mỗi bên.
   - Lúc đã bám: 10 cửa sổ đi dọc theo dự đoán.
   - Chỉ lấy vạch đầu tiên mỗi bên nên vạch làn bên cạnh (~5 m) không bị chọn.
4. **Fit bền vững x(z) = c0 + c1·z + c2·z².**
   - Dùng Tukey IRLS: điểm lạc có trọng số 0.
   - Độ cong chỉ được giữ khi lớn hơn rõ so với nhiễu.
   - Hai vạch được **fit chung** hướng và độ cong, nên vạch đứt hay vạch mòn "mượn" hình dạng của vạch liền.
5. **Bộ lọc Kalman cho mỗi bên** với trạng thái [c0, ċ0, c1, c2].
   - Nhiễu đo chính là ma trận hiệp phương sai của phép fit: fit kém thì gần như không kéo vạch, fit tốt thì khóa vạch ngay.
   - ċ0 là tốc độ trôi ngang, dùng cho TLC.
6. **Giữ và đoán làn khi vạch mờ** (thêm 30/10).
   - Khi mất cả hai vạch thật, làn cũ được giữ tối đa 2,5 s.
   - Làn được dịch theo tốc độ ngang cuối cùng, với lượng dịch giảm dần theo hàm mũ: Δc0 = ċ0·τ·(1 − e^(−t/τ)), giới hạn 0,4 m.
   - Bật xi‑nhan thì không giữ, vì tài xế đang chủ động đổi làn.
   - Trong lúc đoán thì **không phát cảnh báo**.

**Cảnh báo lệch làn.** Tiêu chuẩn ISO 17361 định nghĩa "đường cảnh báo sớm nhất" và "đường cảnh báo muộn nhất" quanh vạch. Ban đầu dự án cảnh báo theo TLC (time‑to‑line‑crossing). Trên video thật, cách này báo đỏ 30–75% thời gian, vì tài xế Việt Nam thường chạy đè vạch đứt rất lâu.

Thiết kế cuối cùng:

- Cảnh báo là một **sự kiện**: bánh xe vượt vạch 0,3 m (đường muộn nhất), giữ cảnh báo 2,5 s.
- Chỉ báo lại khi xe đã quay vào làn hoặc vượt sâu thêm 0,4 m.
- Vị trí vạch đo ở khoảng gần nhất nhìn thấy (≤ 8 m), không ngoại suy về chân xe: lệch góc 0,1 rad đã làm vạch sai 0,6 m ở z = 0.

**Vì sao dùng CV cổ điển cho làn thay vì mạng nơ‑ron?**

- **Tốc độ.** Mạng phân đoạn làn (TwinLiteNet) mất ~340 ms trên x86 và chậm hơn nhiều trên Pi. CV cổ điển mất ~1–4 ms/khung, nên chạy được **mỗi khung**. Với LDW, độ trễ quan trọng hơn độ "thông minh".
- **Đo được, giải thích được.** Mỗi lớp lọc có ý nghĩa vật lý, sai ở đâu sửa ở đó.
- **Kết quả thực nghiệm.** Trên video chuẩn WEBVISION 90 s:

  | | CV thuần | AI + CV |
  |---|---|---|
  | Thấy làn | 100% | 87% |
  | Cả hai vạch thật | 95% | 75% |
  | Sai số vị trí | ngang nhau (~2 px) | ngang nhau (~2 px) |

- Mạng nơ‑ron vẫn được giữ làm tùy chọn (`ADAS_LANE_HZ`) cho đường không có vạch rõ.

### 3.4. Phát hiện xe

**Lý thuyết.** Bộ phát hiện vật thể một giai đoạn (họ YOLO, SSD, NanoDet) dự đoán hộp và lớp trên lưới đặc trưng của CNN trong một lần chạy.

- **NanoDet‑Plus** không dùng anchor. Nó dùng Generalized Focal Loss: hộp được biểu diễn bằng phân bố rời rạc của khoảng cách tới 4 cạnh.
- Mô hình rất nhẹ (cỡ 1 triệu tham số, dưới 1 GFLOP ở 320×320), được thiết kế cho CPU di động.

**Cách làm:**

1. Ảnh 640×360 thu về 320×180, đặt vào ảnh vào 320×320 (letterbox). Ngưỡng tin cậy là 0,30 ban ngày và 0,20 ban đêm.
2. **Khung nhìn xa** (thêm 30/10).
   - Phần letterbox (~128 hàng trống) vốn bị lãng phí.
   - Dự án đặt vào đó một cửa sổ 320×128 cắt **ở độ phân giải gốc** quanh điểm tụ, là nơi xe ở xa xuất hiện.
   - Trong cửa sổ này xe xa to gấp đôi so với ảnh thu nhỏ. Model không cần sửa, ảnh vào không to thêm.
   - Box nằm trong khung xa được đổi về tọa độ ảnh; box bị mép khung cắt thì bỏ.
   - Khi khung xa và ảnh chính cùng thấy một xe (IoU > 0,4), ưu tiên box của khung xa vì chính xác hơn.
3. **Lọc hình học** (`detection_filter.hpp`): loại box trên chân trời, box trong vùng capô, box sai tỉ lệ, box có bề rộng thật vô lý ở khoảng cách đó.

**Vì sao NanoDet?** Trên Pi 4, NanoDet‑Plus INT8 chạy ~85 ms/lần (2 luồng, máy rảnh). Các mô hình YOLO nhỏ ở cùng độ phân giải chậm hơn vài lần trên CPU ARM. Với FCW, cần ≥ 5 lần phát hiện/giây; phần còn lại do tracker và optical flow bù.

### 3.5. Bám vết và bù trễ

**Lý thuyết:**

- **SORT** (Simple Online and Realtime Tracking): mỗi xe có một bộ lọc Kalman trên trạng thái hộp; ghép phát hiện với track theo IoU.
- **Optical flow Lucas‑Kanade**: ước lượng dịch chuyển của các điểm đặc trưng giữa hai ảnh, dựa trên giả thiết độ sáng không đổi trong lân cận nhỏ.

**Cách làm (`vehicle_tracker.hpp`, `box_flow.hpp`):**

- Trạng thái 8 chiều [cx, cy, w, h, vx, vy, vw, vh], dùng **dt thật** của từng khung.
- Track được xác nhận ở lần ghép thứ 2. Track bị xóa sau 3 lần phát hiện bị lỡ, hoặc sau 1,5 s.
- Ghép bằng IoU + khoảng cách tâm, lớp phải tương thích. Hai track trùng nhau trên cùng xe (IoU > 0,5) được gộp.
- **Bù trễ.** Khi NanoDet trả kết quả, khung hình nó nhìn đã cũ ~0,2 s. `FrameHistory` giữ ảnh xám 320 px của ~0,5 s gần nhất; box được dời bằng optical flow từ khung cũ tới khung hiện tại rồi mới đưa vào tracker. IoU so với đáp án trên cao tốc tăng từ 0,57 lên 0,67, chi phí ~2 ms/khung trên Pi.

**Lý do.** Detector chỉ chạy 5–6 Hz, nhưng HUD và cảnh báo cần 30 Hz. Tracker nội suy giữa hai lần phát hiện, còn optical flow sửa lỗi "box đi sau xe" khi xe chuyển động nhanh.

### 3.6. Khoảng cách, TTC và cảnh báo va chạm

**Lý thuyết:**

- TTC (time to collision) = *z* / (−ż) khi đang tiếp cận.
- Headway = *z* / v_ego (khoảng thời gian giữ cự ly).
- ISO 15623 mô tả hệ thống FCW với nhiều mức cảnh báo.

**Cách làm:**

- Mỗi track có bộ lọc Kalman riêng cho khoảng cách [z, ż]:
  - mô hình vận tốc không đổi;
  - nhiễu đo tỉ lệ với khoảng cách (vì sai số tăng theo z²);
  - cổng loại ngoại lai 4σ.
- v_rel lấy từ hồi quy tuyến tính khoảng cách trong 1,5 s; track non thì dùng Kalman.
- **TTC chỉ được tính khi** tất cả các điều kiện sau thỏa:
  1. đang tiếp cận có ý nghĩa thống kê: v_rel + 2·sai_số_chuẩn < 0;
  2. box **to ra theo cả hai chiều** trong 0,6 s. Box chỉ dịch đáy (do nhiễu) thì không tính;
  3. track đủ tuổi;
  4. xe không vừa sinh ra ở mép ảnh (xe đang vượt).

  Nhờ vậy cảnh báo "PHANH GẤP" giả bị loại.
- **Mức cảnh báo FCW:**
  - Mức 1: TTC ≤ 3,0 s hoặc d ≤ 18 m.
  - Mức 2: TTC ≤ 1,8 s hoặc d ≤ 10 m.
  - Cả hai mức chỉ áp dụng khi đang tiếp cận hoặc xe đang chạy. Có thêm cảnh báo headway < 0,8 s khi có tốc độ thật.
- **Xe trong làn mình.** Vị trí ngang lấy theo **mặt đuôi xe**: bề rộng đuôi = bề rộng lớp × f / z, neo ở mép ngoài của box. Lý do: box của xe ở chéo phía trước chứa cả hông xe, nên tâm box bị kéo vào làn mình.
  - Tâm đuôi phải nằm trong làn, cách vạch ≥ 0,15 m, **tại đúng khoảng cách của xe**, theo làn cong.
  - Có trễ: vào làn khi 7/10 khung gần nhất ở trong, ra khi 3/10.
- **Ngoài 40 m** (giới hạn của ảnh BEV làn): làn được kéo **thẳng theo hướng tại 40 m**, không ngoại suy đa thức bậc 2. Trước khi sửa, số hạng c2·z² đẩy biên làn lệch ~1 m ở 65 m, làm xe tải nằm giữa làn mình bị coi là xe làn khác.
- **Xe dẫn đầu** là xe gần nhất đã xác nhận và trong làn (hoặc đang tạt đầu). Chỉ đổi xe dẫn đầu khi xe khác gần hơn rõ trong 0,3 s; giữ 0,4 s qua các lần bị che ngắn.

### 3.7. Tự hiệu chuẩn camera

**Vấn đề.** Mỗi lần lắp camera, các thông số sau đều khác nhau: góc ngửa (→ chân trời), góc lệch (→ cột điểm tụ), chiều cao, vị trí capô. Mọi khoảng cách và vị trí vạch đều phụ thuộc chúng. Đo tay thì không thực tế với người dùng.

**Lý thuyết và cách làm (`calibration_manager.hpp`):**

- **Pha A — góc camera.** Khi xe chạy thẳng trên 30 km/h, không xi‑nhan, thấy cả hai vạch:
  - Hai vạch được khớp thành đường thẳng **trong không gian ảnh** bằng RANSAC; giao điểm của chúng là điểm tụ.
  - Lấy trung vị nhiều mẫu → chân trời và yaw.
  - Phép đo này không phụ thuộc hiệu chuẩn cũ, nên tự sửa được hiệu chuẩn sai.
- **Capô.** Là các hàng ảnh *không thay đổi* khi xe chạy: nằm ngay dưới vùng có chuyển động, lấy trung vị theo thời gian. Có phương án dự phòng (phân vị 75%) cho trường hợp taplô tối.
- **Pha B — thang khoảng cách f·h.** Mặt đường trong ảnh BEV phải trôi đúng `tốc độ × dt`. Dịch chuyển đo được bằng **tương quan pha** (phase correlation) trên ảnh xám mặt đường, bỏ phần không đổi dọc đường (vạch liền).
  - Kết quả mô phỏng: f·h đo 307,6 so với thật 306,9.
  - Không có tốc độ thật thì chiều cao camera suy từ bề rộng làn chuẩn 3,5 m.
- **Chế độ video nhanh.** Video thử không có tốc độ nên dùng chân trời từ xe và điểm tụ từ cặp vạch. Hiệu chuẩn xong trong 10–20 s.
- **Giám sát.** Nếu điểm tụ lệch > 2,5% chiều cao ảnh liên tục 60 s (camera bị va hoặc chỉnh lại), hệ thống tự hiệu chuẩn lại.

  > Bài học 30/10: ban đầu điều kiện "đủ tốt để đo" của bộ giám sát được tính bằng **chính hiệu chuẩn hiện tại**. Khi hiệu chuẩn đã sai, làn đo ra sai, điều kiện không bao giờ thỏa, nên hệ thống không bao giờ tự sửa. Một bộ giám sát phải đo bằng đại lượng **độc lập** với thứ nó giám sát.

**Lý do.** Hiệu chuẩn tại nhà máy (bảng ô bàn cờ, mục tiêu đặt trước xe) chính xác hơn, nhưng không áp dụng được cho thiết bị gắn thêm. Tự hiệu chuẩn bằng vạch làn và chuyển động là cách các hệ thống thương mại dùng camera đơn cũng áp dụng.

### 3.8. Nhận dạng biển báo và đọc số tốc độ

**Lý thuyết:**

- YOLO11 là thế hệ mới của họ YOLO (Ultralytics).
- Hệ hai tầng "phát hiện → phân loại" là cấu trúc phổ biến trong TSR: tầng 1 tìm vùng biển, tầng 2 nhận diện chi tiết trên ảnh cắt.

**Cách làm (`traffic_sign_engine.hpp`):**

1. **Tầng 1.** YOLO11s (32 loại biển Việt Nam) chạy trên **dải 640×224** ở độ phân giải gốc, đặt quanh chân trời đã hiệu chuẩn (65% nằm trên chân trời).
   - Biển báo trong khung 640×360 chỉ vài chục pixel. Thu cả khung về 320 hay 416 làm mất 75–85% số biển.
   - Dải này giữ 92% số biển so với chạy cả khung 640×640, với ít hơn 3 lần phép tính.
2. **Tầng 2.** CNN nhỏ (6 lớp tích chập, ≈ 206 nghìn tham số) đọc ảnh xám 32×32 cắt từ hộp "Giới hạn tốc độ".
   - 25 lớp: 5, 10, …, 120 km/h, cộng lớp "không phải biển tốc độ".
   - Chuẩn hóa độ sáng theo từng ảnh được đặt bên trong mô hình.
   - Đây thực chất là **OCR chuyên biệt**: tập ký tự đóng (24 giá trị) nên phân loại trực tiếp chính xác và nhẹ hơn OCR tổng quát (Tesseract, CRNN).
3. **Dữ liệu tổng hợp.** Không có tập biển tốc độ Việt Nam có nhãn, nên `tools/speed_sign_synth.py` vẽ biển P.127 theo QCVN 41:2019 với 10 font, rồi làm xấu như camera thật: 12–64 px, mờ, nghiêng, nén JPEG, tối hoặc chói.
   - Mẫu âm gồm biển đỏ khác (chiều cao, tải trọng, hết hạn chế), chữ, ký hiệu, ảnh cắt thật và nền.
4. **Bỏ phiếu theo track** (`SignTracker`).
   - Mỗi lần nhìn cộng xác suất × trọng số kích thước: clamp(min(w,h)/24; 0,25; 1,5).
   - Biển < 12 px không bỏ phiếu.
   - Một giá trị được nhận khi tổng phiếu ≥ 0,9 và gấp đôi giá trị đứng thứ hai.
   - Biển phải được thấy 2 lần trong 3 s mới hiển thị (hoặc 1 lần với điểm ≥ 0,75).

**Lý do.**

- Thêm 24 lớp vào detector thì phải train lại detector, và cần hàng nghìn ảnh biển thật cho mỗi giá trị.
- Tách tầng 2 cho phép train bằng dữ liệu tổng hợp, chạy < 1 ms/biển, và không làm hỏng tầng 1.
- Bỏ phiếu theo thời gian tận dụng việc biển to dần khi xe tiến lại.

### 3.9. Lượng tử hóa INT8

**Lý thuyết.** Thay số thực 32 bit bằng số nguyên 8 bit, x ≈ s·(q − z):

- giảm 4 lần bộ nhớ;
- tận dụng lệnh tích vô hướng 8 bit của NEON.

Lượng tử hóa **tĩnh** dùng tập hiệu chuẩn để xác định thang đo *s* của activation. Lượng tử hóa **theo kênh** cho mỗi kênh trọng số một thang đo riêng nên giữ được độ chính xác.

**Cách làm.** `tools/quant_int8.py` dùng định dạng QDQ theo kênh, hiệu chuẩn trên khung dashcam thật (không phải ảnh COCO). Lý do: phân bố activation phải giống dữ liệu lúc chạy.

**Kết quả trên Pi 4:**

| | FP32 | INT8 |
|---|---|---|
| NanoDet (thời gian/lần) | 151 ms | 85 ms |
| Biển báo (thời gian/lần) | 641 ms | 324 ms |
| NanoDet AP50 | 0,466 | 0,465 |
| Biển báo INT8 (ngưỡng 0,35) | — | giữ 92% số biển mà FP32 (ngưỡng 0,40) tìm được |

### 3.10. Kiến trúc thời gian thực đa nhịp

**Lý thuyết.** Trong hệ thống nhiều tầng có độ trễ khác nhau, nếu tầng nhanh chờ tầng chậm thì cả hệ thống chạy theo tầng chậm nhất. Cách giải quyết là **tách nhịp**: mỗi tầng chạy ở tần số riêng, trao đổi bằng cấu trúc "giá trị mới nhất" không khóa, chấp nhận bỏ dữ liệu cũ.

**Cách làm:**

- **Ghim nhân CPU.** Vòng chính ở nhân 1, NanoDet ở nhân 2, biển báo ở nhân 0+3. Hai mô hình AI không dùng chung nhân nào. Khi trước đây dùng chung nhân 3, nhân đó bận 98%.
- **Trao đổi dữ liệu không chờ:**
  - Vòng chính chỉ đưa khung cho AI khi AI rảnh (bộ đệm đôi).
  - Kết quả AI được công bố qua seqlock 3 bộ đệm.
- **Bộ đệm cấp phát trước.** Vòng chính hầu như không cấp phát bộ nhớ.
- **AI chết hoặc treo.** Sau 45 khung, `ai_alive = false`. Làn vẫn chạy bằng CV; các track xe chạy theo dự đoán rồi bị xóa.
- **Web.** Ảnh và telemetry được đẩy qua luồng HTTP multipart (`/api/live`).
  - Trước mỗi khung, server kiểm tra lượng dữ liệu còn nằm trong hàng đợi gửi của socket (`ioctl SIOCOUTQ`). Nếu > 16 KB thì **bỏ khung** đó.
  - Mạng chậm vì vậy chỉ làm giảm số khung, không làm tăng độ trễ.
  - Overlay được trình duyệt vẽ từ telemetry, nên Pi chỉ nén 1 JPEG mỗi khung.

### 3.11. Hệ điều hành nhúng và giao diện

**Yocto Project** tạo bản phân phối Linux may đo từ mã nguồn. Các layer: `poky`, `meta-openembedded`, `meta-raspberrypi`, `meta-qt5`, và layer riêng `meta-adas`.

| So với Raspberry Pi OS | Lợi ích |
|---|---|
| Không X11/Wayland, Qt vẽ thẳng vào framebuffer (`linuxfb`) | Tiết kiệm RAM/CPU, khởi động thẳng vào HUD |
| Driver LCD và cảm ứng dịch sẵn vào kernel, bỏ bluetooth/audio/avahi/python | Boot nhanh |
| Phiên bản layer ghim theo commit (`layers.lock`) | Build lặp lại được |
| udev đặt tên cố định (`/dev/fb-lcd`, `/dev/adas-cam`) | Thiết bị luôn đúng cổng |

**HUD** viết bằng QML, vẽ phần mềm, dùng khối vuông trên pixel nguyên và màu theo lưới RGB565 để không nhòe trên LCD 480×320.

- Thông điệp hiển thị theo ưu tiên: FCW > lệch làn > giữ cự ly > bám mép > lỗi hệ thống.
- Cảnh báo được giữ ≥ 1 s, nhấp nháy ở tần số khác nhau theo loại.

**Deploy nóng.** Build chéo trên PC, sau đó `scp` file chạy, QML và model qua Wi‑Fi rồi khởi động lại dịch vụ. Không cần flash lại thẻ nhớ.

---

## 4. Kết quả đánh giá

### 4.1. Hiệu năng trên Raspberry Pi 4 (chế độ lai, mặc định)

| Phần | Nhịp / thời gian |
|---|---|
| Vòng chính (làn, tracker, HUD) | 30 khung/s |
| Phát hiện xe NanoDet INT8 | ~5–6 lần/s (~160 ms/lần khi chạy trong app) |
| Biển báo YOLO11s INT8 | ~1–1,5 lần/s (~0,7 s/lần khi chạy trong app) |
| Đọc số tốc độ | < 1 ms/biển |
| Dashboard web | 29,5 ảnh/s qua Wi‑Fi |

### 4.2. Độ chính xác

| Hạng mục | Điều kiện thử | Kết quả |
|---|---|---|
| Lệch làn — vị trí vạch | Đường mô phỏng có đáp án, nhiều loại nhiễu | RMSE 0,37 → **0,08 m**; báo nhầm 222 → **0** khung |
| Lệch làn — sự kiện | Video WEBVISION 180 s, mốc là âm báo của chính camera đó | Báo đúng ở 29,5 s và 71,9 s, **0 báo nhầm** |
| Thấy làn | Video WEBVISION | 3% → 94–100% (sau khi sửa hiệu chuẩn capô) |
| Hiệu chuẩn | Mô phỏng, bắt đầu từ hiệu chuẩn sai | Chân trời, điểm tụ đúng tới 0,001; capô sai 0,003; f·h sai +0,2–2,4%; điểm 20 m đo được 19,7–20,6 m (trước khi hiệu chuẩn: 16,5 m) |
| Hiệu chuẩn lại | Mô phỏng camera bị va (chân trời 0,43 → 0,46) | Phát hiện sau ~70 s, hiệu chuẩn lại đúng |
| Bù trễ xe | 6 video | IoU trung bình tăng ở mọi video (cao tốc 0,57 → 0,67) |
| Cảnh báo va chạm giả | 5 video (ngày, đêm, cao tốc, phố, sa mạc) | Không còn "PHANH GẤP" giả |
| Tầm xa | Video cao tốc 03 | Xe bám xa nhất 40 → 85–101 m; xe dẫn đầu 40 → 62–72 m |
| Đọc số tốc độ | Dữ liệu tổng hợp | 95,2% (99,7% khi độ tin cậy ≥ 0,85) |
| Đọc số tốc độ | Ảnh thật | 26/26 |
| Đọc số tốc độ | Chèn biển vào video thật, chạy cả hệ thống | 98% đúng, 0% sai |

---

## 5. So sánh với các công nghệ tương đương

### 5.1. Với sản phẩm thương mại

| Tiêu chí | **Dự án này** | ADAS nguyên bản của hãng xe | Mobileye (camera + chip EyeQ) | openpilot (comma.ai) | Camera hành trình có ADAS |
|---|---|---|---|---|---|
| Cảm biến | 1 camera USB | Camera + radar (+ nhiều camera) | 1 camera chuyên dụng | Camera chuyên dụng, đọc CAN xe | 1 camera |
| Bộ xử lý | Pi 4, CPU ARM, không NPU | ECU chuyên dụng | SoC thị giác chuyên dụng | Chip di động Snapdragon (có DSP/GPU) | SoC camera giá rẻ |
| Chức năng | LDW, FCW, TSR có đọc số | LDW/LKA, AEB, ACC, TSR… | LDW, FCW, nhận diện người đi bộ, TSR | Giữ làn **và điều khiển** xe | LDW, FCW cơ bản |
| Đo khoảng cách | Hình học camera đơn + bề rộng xe | Radar: chính xác, đo trực tiếp vận tốc | Camera đơn, hiệu chỉnh nhiều năm, dữ liệu rất lớn | Mạng nơ‑ron end‑to‑end + radar của xe | Thô |
| Hiệu chuẩn | Tự động trên đường | Tại nhà máy | Lắp đặt có quy trình, có tự hiệu chuẩn | Tự hiệu chuẩn | Thường chỉnh tay |
| Mở / sửa được | Hoàn toàn | Không | Không | Mã nguồn mở | Không |
| Biển báo Việt Nam | Có (32 loại + số tốc độ) | Tùy thị trường | Tùy thị trường | Không phải trọng tâm | Thường không |
| Chứng nhận an toàn | Không | Có | Có | Không | Không |

**Nhận xét:**

- Dự án đi **cùng hướng với Mobileye**: chỉ một camera, hình học + học máy, tự hiệu chuẩn. Khác biệt lớn nhất là phần cứng: CPU đa dụng thay vì chip chuyên dụng. Vì vậy mạng nơ‑ron phải nhỏ và chạy ở nhịp thấp, còn phần nhanh dùng CV cổ điển.
- **Radar** cho khoảng cách và vận tốc tương đối chính xác hơn hẳn ở 60–150 m. Đây là điểm yếu tự nhiên của camera đơn (mục 3.1).
- **openpilot** dùng mô hình end‑to‑end lớn, train trên dữ liệu lái xe khổng lồ, và cần phần cứng mạnh hơn Pi 4 nhiều. Dự án chọn pipeline mô‑đun vì **dễ kiểm chứng từng phần** với lượng dữ liệu nhỏ.
- So với camera hành trình giá rẻ: dự án có tracker, TTC có kiểm định thống kê, tự hiệu chuẩn và dashboard để kiểm tra. Trên video WEBVISION, LDW cho kết quả khớp với cảnh báo của chính camera thương mại đó.

### 5.2. Với các phương pháp học thuật, theo từng mô‑đun

| Mô‑đun | Lựa chọn của dự án | Phương án khác | Vì sao chọn |
|---|---|---|---|
| Vạch làn | CV cổ điển: ridge filter, BEV, cửa sổ trượt, IRLS, Kalman | Phân đoạn (LaneNet, SCNN), row‑anchor (UFLD), anchor/đường cong (LaneATT, CLRNet), đa nhiệm (YOLOP, YOLOPv2, TwinLiteNet) | Mạng DL chính xác hơn ở đường phức tạp nhưng chậm trên CPU Pi (YOLOPv2 ~180 ms, TwinLiteNet chậm hơn nữa). CV chạy mỗi khung, giải thích được, đo cho kết quả ngang bằng trên cao tốc |
| Phát hiện xe | NanoDet‑Plus 320 INT8 + khung nhìn xa | YOLOv5n/v8n/YOLO11n, SSD‑MobileNet, EfficientDet‑Lite; phát hiện bằng bóng gầm (có trong chế độ `--cv`) | NanoDet nhẹ nhất trong nhóm có độ chính xác đủ dùng; DL chính xác hơn hẳn cách dò bóng gầm |
| Bám vết | SORT 8D + Kalman khoảng cách + optical flow | DeepSORT, ByteTrack, OC‑SORT | Không cần đặc trưng ngoại hình (tốn thêm một mạng). Xe ít bị che chéo nhau trong tầm FCW |
| Khoảng cách | Mặt đất + bề rộng, Kalman | Ước lượng độ sâu đơn ảnh (Monodepth, MiDaS), camera stereo, radar, LiDAR | Mạng ước lượng độ sâu quá chậm và cần hiệu chỉnh tỉ lệ. Stereo, radar, LiDAR cần thêm phần cứng |
| Biển báo | Detector + CNN đọc số + bỏ phiếu | Một detector nhiều lớp (mỗi giá trị một lớp); OCR tổng quát (Tesseract, CRNN) | Train được bằng dữ liệu tổng hợp, < 1 ms, không phải train lại detector |
| Runtime suy luận | ONNX Runtime CPU + INT8 | ncnn, TFLite (XNNPACK), OpenVINO, TensorRT (cần GPU NVIDIA), NPU (Hailo, Coral) | ORT có sẵn bản aarch64 và hỗ trợ QDQ tốt. Chưa so sánh ncnn (việc còn mở) |
| Hệ điều hành | Yocto | Raspberry Pi OS, Ubuntu Core, Buildroot, AGL, QNX | Yocto là chuẩn công nghiệp và may đo được; QNX/AUTOSAR dành cho sản phẩm có chứng nhận |

---

## 6. Hạn chế

1. **Khoảng cách xa kém chính xác.** Với camera đơn, sai số tăng theo z². Ở 60 m, 1 pixel ≈ 12 m theo mặt đất, hay vài mét theo bề rộng xe. Khung nhìn xa giúp *thấy* xe ở 60–100 m, nhưng giá trị khoảng cách ở đó chỉ nên dùng để biết có xe, không đủ để tính TTC chính xác. Đánh giá ở 40–60 m mới là sơ bộ, chưa có đáp án đo bằng thiết bị.
2. **Phụ thuộc hiệu chuẩn.** Sai chân trời 1% chiều cao ảnh làm lệch mọi khoảng cách. Các trường hợp còn sai:
   - đêm có thể làm ước lượng capô sai (đã thấy 0,934H);
   - đường dốc hoặc xe chở nặng làm thay đổi góc ngửa tức thời;
   - giả thiết mặt đường phẳng.
3. **Vạch làn cổ điển** yếu khi: không có vạch, vạch mòn nặng, mưa lớn, đường đô thị nhiều xe máy, ngã tư, giao cắt phức tạp. Giữ làn chỉ đỡ được 2,5 s.
4. **Phát hiện xe ở nhịp thấp** (5–6 Hz) và NanoDet nhỏ: hay lỡ xe máy, người đi bộ ở xa, ban đêm. Chưa có cảnh báo người đi bộ hay xe máy riêng.
5. **Biển báo** chạy ~0,7 s/lần trên Pi, nên biển chỉ được nhìn vài lần trước khi ra khỏi khung, và số tốc độ thường chưa đủ phiếu. Chưa có tập ảnh biển tốc độ Việt Nam thật để đánh giá. Mô hình biển báo dùng giấy phép AGPL‑3.0 (Ultralytics), cần chú ý nếu thương mại hóa.
6. **Chưa có tốc độ xe thật và xi‑nhan thật** (CAN/OBD/GPS chưa nối). Headway, pha B hiệu chuẩn và điều kiện "trên 30 km/h" vì vậy đang dựa vào giả định hoặc bị tắt.
7. **Đánh giá còn hạn chế.** Số video thử ít (khoảng 6–7 video), phần lớn là cao tốc và đường lớn. Chưa có bộ dữ liệu có nhãn đầy đủ để đo precision/recall của từng chức năng.
8. **Không phải hệ thống an toàn.** Chưa có phân tích ISO 26262 / SOTIF (ISO 21448), chưa thử nhiệt độ hay rung, thẻ SD có thể hỏng khi mất điện đột ngột. Đây là nguyên mẫu.
9. **Tồn tại nhỏ:**
   - video 60 fps đang phát ở nhịp 30 fps;
   - `adas-launch.sh` có thể nhận nhầm `/dev/video10` (bộ mã hóa của Pi) là camera.

---

## 7. Hướng phát triển

### Ngắn hạn (vài tuần)

- **Nối CAN/OBD‑II (ELM327) hoặc GPS** để lấy tốc độ và xi‑nhan thật. Việc này mở khóa headway, pha B hiệu chuẩn và loại cảnh báo khi chủ động đổi làn.
- **Thu và gắn nhãn dữ liệu Việt Nam**: video có tốc độ GPS, khoảng cách đo bằng laser hoặc xe đo. Mục tiêu là precision/recall của LDW, FCW, TSR, và đường cong sai số khoảng cách theo z.
- **Biển báo trên Pi:**
  - hạ ngưỡng bỏ phiếu hoặc tăng nhịp TSR (chỉ chạy khi dải có vùng đỏ/xanh, theo dõi biển bằng optical flow giữa hai lần chạy);
  - thu ảnh biển tốc độ thật để tinh chỉnh tầng 2.
- Sửa capô ban đêm, thêm nút "Hiệu chuẩn lại" trên web, điều nhịp video theo fps gốc.
- So sánh ncnn với ONNX Runtime (thường nhanh hơn trên ARM với mô hình nhỏ).

### Trung hạn

- **Phần cứng tăng tốc AI:** Raspberry Pi 5 + Hailo‑8L (AI Kit), hoặc Coral Edge TPU. Detector mạnh hơn có thể chạy 30 Hz; làn có thể dùng mạng nơ‑ron mỗi khung (UFLD/CLRNet) song song với CV làm kiểm tra chéo.
- **Thêm lớp đối tượng:** xe máy, người đi bộ (đặc thù Việt Nam), đèn giao thông.
- **Khoảng cách xa tốt hơn:**
  - hợp nhất thêm thay đổi tỉ lệ box theo thời gian (TTC từ tốc độ to ra, không cần biết khoảng cách);
  - học bề rộng riêng của từng xe khi nó ở gần;
  - radar mmWave giá rẻ (60/77 GHz).
- **Ước lượng góc ngửa tức thời** từ chuyển động mặt đường để bù dốc và phanh gấp.
- **Cảnh báo âm thanh** (buzzer/loa).
- Phân vùng rootfs chỉ đọc + phân vùng dữ liệu riêng, cập nhật OTA (RAUC/SWUpdate), watchdog phần cứng.

### Dài hạn

- **Điểm mù và phía sau:** thêm camera, theo dõi xe máy hai bên.
- **Giữ làn chủ động / AEB:** chỉ khi có phần cứng và quy trình an toàn phù hợp (ISO 26262, SOTIF, UNECE R130/R131).
- **Học từ đội xe:** thu tự động các tình huống khó (cảnh báo bị bỏ qua, tài xế phanh gấp) để train lại mô hình.

---

## 8. Kết luận

Dự án đã xây dựng được một hệ thống ADAS hoàn chỉnh **chỉ với một camera và một Raspberry Pi 4**, từ hệ điều hành tới giao diện. Hệ thống chạy 30 khung/giây, cảnh báo lệch làn, cảnh báo va chạm, nhận dạng biển báo Việt Nam kèm số tốc độ, và tự hiệu chuẩn trên đường.

Ý tưởng xuyên suốt là **chia việc theo đúng công cụ**:

- **Hình học và CV cổ điển** cho những gì cần nhanh và đo được: vạch làn, khoảng cách, hiệu chuẩn.
- **Mạng nơ‑ron nhỏ, lượng tử hóa** cho những gì cần nhận dạng: xe, biển báo, con số.
- **Lọc theo thời gian** (Kalman, optical flow, bỏ phiếu) để ghép các nhịp khác nhau và loại nhiễu.

Mỗi quyết định đều được kiểm chứng bằng số đo trên video thật hoặc mô phỏng có đáp án.

Giới hạn lớn nhất là bản chất của camera đơn trên CPU đa dụng: khoảng cách xa kém chính xác, mô hình phải nhỏ, và chưa có dữ liệu Việt Nam có nhãn để đánh giá toàn diện. Các hướng tiếp theo là nối tốc độ thật từ xe, thêm bộ tăng tốc AI, và xây dựng bộ dữ liệu kiểm định. Đó là các bước cần để đưa nguyên mẫu tới gần sản phẩm.

---

## 9. Phụ lục: lệnh build, deploy và biến cấu hình

```bash
# Build image Yocto
cd /home/hoang/demo/yocto-adas
./clone_layers.sh
source sources/poky/oe-init-build-env build && bitbake adas-image
sudo ./flash_sd.sh                       # ghi thẻ nhớ

# Deploy nóng ứng dụng qua Wi-Fi pi4
cd /home/hoang/demo/yocto-adas && ./pi_check_deploy.sh --force

# Chạy thử trên laptop
./run_laptop.sh <video.mp4>              # thêm --cv để chạy CV thuần
# Dashboard: http://192.168.4.1:8080 (Pi) hoặc http://localhost:8080 (laptop)
```

| Biến | Mặc định | Ý nghĩa |
|---|---|---|
| `ADAS_CV_ONLY` | 0 | 1 = chỉ CV cổ điển, không nạp mạng nơ‑ron |
| `ADAS_LANE_HZ` | 0 (Pi) | Nhịp TwinLiteNet; 0 = làn chỉ bằng CV |
| `ADAS_AI_CORES`, `ADAS_TSR_CORES` | 2 / 0,3 | Nhân CPU cho phát hiện xe / biển báo |
| `ADAS_INT8` | 1 | 0 = dùng model FP32 |
| `ADAS_DET_FAR` | 1 | Khung nhìn xa cho phát hiện xe |
| `ADAS_LANE_HOLD_S` | 2,5 | Thời gian giữ/đoán làn khi vạch mờ |
| `ADAS_TSR`, `ADAS_TSR_CONF` | 1 / 0,35 | Bật biển báo, ngưỡng tin cậy |
| `ADAS_WEB_FPS` | 30 | Số ảnh/s tối đa gửi lên web |
| `ADAS_CALIB_RESET` | 0 | 1 = bỏ hiệu chuẩn cũ, làm lại |
| `ADAS_LANE_WIDTH_REF` | 3,5 | Bề rộng làn chuẩn để suy chiều cao camera |

Chi tiết từng thay đổi: `TONG_KET_CONG_VIEC.md` và `README_VI.md`.
