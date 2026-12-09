# Trang 03 — Thuật Toán ADAS (Khi nào thì cảnh báo?)

[← Trang trước: Thị giác máy tính](02_THI_GIAC_MAY_TINH.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: C++ & Qt →](04_CPP_VA_QT.md)

> **Câu hỏi của trang này:** Đã biết vạch làn ở đâu, xe trước cách bao xa, biển báo là gì. Vậy **lúc nào** thì kêu, và làm sao để **không kêu bậy**?

---

## 1. Ý tưởng đời thường

Một người phụ lái tốt có hai phẩm chất:
1. **Nhắc đúng lúc** — khi thật sự nguy hiểm.
2. **Không lải nhải** — nếu cứ 5 giây kêu một lần vì chuyện vớ vẩn, tài xế sẽ phát cáu và… tắt luôn.

Phần lớn code ADAS trong dự án **không phải để phát hiện**, mà để **quyết định có nên báo hay không**. Đó là lý do bạn sẽ gặp rất nhiều "ngưỡng", "giữ trong bao lâu", "trễ" (hysteresis).

---

## 2. Khái niệm cốt lõi

### 2.1. Debounce (chống dội)
Chỉ báo khi điều kiện **kéo dài đủ lâu**; chỉ tắt khi điều kiện đã hết **đủ lâu**.
> Ví dụ: nút bấm cửa thang máy — chạm thoáng qua không tính, phải giữ một chút.

### 2.2. Hysteresis (trễ)
Ngưỡng **bật** và ngưỡng **tắt** khác nhau, để không bị bật-tắt-bật-tắt khi giá trị dao động quanh ngưỡng.
> Ví dụ: máy lạnh bật khi 27 °C, tắt khi 25 °C — chứ không bật/tắt liên tục quanh 26 °C.

### 2.3. Tracking (theo vết)
Gán **cùng một số hiệu** cho cùng một chiếc xe qua nhiều khung hình. Nhờ đó biết xe **đang lại gần hay ra xa**, chứ không chỉ "có một chiếc xe ở 15 m".

### 2.4. Xe dẫn đầu (Lead vehicle)
Chiếc xe **gần nhất, nằm trong làn của mình**. Chỉ xe này mới quan trọng cho cảnh báo va chạm — xe ở làn bên cạnh dù gần cũng không đâm vào mình.

### 2.5. Headway (khoảng thời gian bám đuôi)
`headway = khoảng cách / tốc độ của mình`. Ví dụ đang chạy 20 m/s (72 km/h), xe trước cách 10 m → headway 0.5 s: nếu xe trước dừng khựng, bạn chỉ có nửa giây.

### 2.6. TTC và TLC
- **TTC** (Time To Collision): bao lâu nữa đâm, nếu tốc độ giữ nguyên.
- **TLC** (Time to Line Crossing): bao lâu nữa bánh xe chạm vạch.
Cả hai nghe hay nhưng **rất nhạy nhiễu** — dự án có tính nhưng **không dùng để báo** (xem bên dưới).

---

## 3. Trong dự án của bạn

### 3.1. LDW — Cảnh báo lệch làn (`lane_detector.hpp`)

**Đầu vào:** vị trí xe trong làn tính bằng mét (trang 02), độ rộng làn (mặc định 3.5 m, chấp nhận 2.8–4.3 m), nửa bề rộng xe 0.92 m.

Từ đó tính **khoảng hở** giữa bánh xe và vạch mỗi bên (margin).

**Hai mức:**
| Mức | Khi nào |
|---|---|
| Vàng (trôi) | bánh xe **chạm** vạch (margin ≤ 0 m) |
| Đỏ (lệch làn) | bánh xe **vượt qua** vạch 0.30 m (theo chuẩn ISO 17361) và không quay lại |

**Những luật chống "lải nhải"** (mỗi cái sinh ra từ một lỗi thật đã gặp):
- **Debounce**: phải đúng trong **0.25 s** mới báo, phải hết **0.40 s** mới tắt.
- **Báo theo sự kiện**: mỗi lần vượt vạch chỉ báo **một lần**, giữ 2.5 s, rồi im cho đến khi bánh xe quay vào trong làn 0.30 m. Lý do ghi trong code: tài xế thật hay chạy hàng phút với bánh xe đè lên vạch đứt — nếu chỉ dùng ngưỡng thì app kêu 50–75 % thời gian.
- **Vẫn còn ra xa thêm** 0.40 m → báo lại.
- **Chuyển làn**: khi vị trí nhảy ≥ 1.2 m (xe đã sang làn mới), im lặng 2 s.
- **Chiều ngược lại**: sau khi báo lệch trái, không báo lệch phải trong 5 s.
- **TLC** được tính nhưng `tlc_warn_s = 0` → **tắt**, vì trước đây cứ xe lắc nhẹ là kêu.

### 3.2. FCW — Cảnh báo va chạm phía trước (`vehicle_tracker.hpp`)

**Bước 1 — Theo vết xe** (tracker kiểu SORT):
- Mỗi xe có trạng thái 8 số `[cx, cy, w, h, vx, vy, vw, vh]`: tâm hộp, kích thước hộp, và tốc độ thay đổi của chúng. Kalman dự đoán vị trí giữa hai lần AI trả kết quả.
- Ghép hộp mới với xe cũ bằng độ trùng (IoU) + khoảng cách tâm, phải cùng loại xe.
- Xe chỉ được **xác nhận** ở lần khớp thứ 2 (một hộp lẻ tẻ không tính).

**Bước 2 — Đo khoảng cách** (`RoadGeometry::estimateRange`), hai cách rồi trộn:
| Cách | Công thức | Mạnh khi |
|---|---|---|
| Theo bề rộng | `z = W_xe × f / w_px` (ô tô ~1.8 m) | Xe gần, hộp to |
| Theo điểm chạm đất | `z = h_cam × f / (y_đáy − v_h)` | Thấy rõ đáy xe |

Trộn theo **độ tin cậy** (cái nào ít nhiễu hơn có tiếng nói lớn hơn). Xe bị cắt ở mép ảnh → bề rộng sai → chỉ dùng điểm chạm đất. Kết quả kẹp trong 2–120 m.

Mỗi xe còn có một bộ lọc riêng `[z, vz]` (khoảng cách và tốc độ lại gần), nên khoảng cách **mượt** và biết **đang áp sát** hay không.

**Bước 3 — Chọn xe dẫn đầu:**
- "Trong làn" = bề rộng xe (mét) **chồng lên** hành lang làn của mình (từ LDW, hoặc hành lang cố định nếu không thấy vạch). Có trễ: vào khi 70 %, ra khi 30 %.
- Lead = xe gần nhất trong làn. Chỉ **đổi** lead khi xe khác gần hơn ≥ 3 m trong 0.3 s; bị che khuất ngắn vẫn giữ 0.4 s.
- **Tạt đầu (cut-in)**: xe bên cạnh lao ngang vào làn ≥ 0.7 m/s, kéo dài 0.4 s → thêm nhãn **"[TẠT ĐẦU!]"**.

**Bước 4 — Quyết định cảnh báo** — dùng **khoảng cách + headway, không dùng TTC** (code ghi: TTC từ tín hiệu đã trễ thì "muộn và nhiễu"):

| Mức | Điều kiện | HUD |
|---|---|---|
| 2 | đang chạy và xe trước ≤ **10 m**, hoặc đang áp sát và < **3.5 m** | "NGUY HIỂM: PHANH GẤP!" |
| 1 | đang chạy và ≤ **18 m**, hoặc headway < **0.8 s**, hoặc đang áp sát và < **6 m** | cảnh báo |

- "Đang chạy" = tốc độ > 2 m/s (~7 km/h), hoặc chưa biết tốc độ mà khoảng cách đang giảm. → Kẹt xe bò 5 km/h **không** bị kêu.
- Headway chỉ dùng khi biết tốc độ (có OBD).
- **Tăng mức ngay lập tức**, **giảm mức sau 0.5 s**.

### 3.3. TSR — Nhận dạng biển báo (`traffic_sign_engine.hpp`)

**17 lớp biển của tsr17:**
- Tốc độ: Giới hạn tốc độ, Hết hạn chế tốc độ, Hết mọi lệnh cấm
- Khu vực: Khu đông dân cư / Hết, Đường cao tốc / Hết
- Cấm: Cấm đi ngược chiều, Dừng lại (STOP)
- Nguy hiểm: Giao với đường ưu tiên, Giao với đường không ưu tiên, Người đi bộ cắt ngang, Trẻ em, Giao với đường sắt, Chỗ ngoặt nguy hiểm, Gờ giảm tốc
- "Biển báo" (loại khác) — bị bỏ qua, không hiện

**SignTracker — chống báo nhầm biển:**
- Một biển chỉ hiện sau **2 lần phát hiện khớp nhau trong 3 s**. Một lần rất chắc (≥ 0.75) thì đủ — trừ biển "Hết…", luôn cần 2 lần.
- Biển đã qua mặt vẫn **giữ trên HUD 5 s**.
- **Biển tốc độ** có hiệu lực tới biển tốc độ tiếp theo hoặc biển hết hạn chế → hiện mãi tới lúc đó.
- Con số trên biển: model `speed_value` đọc nhiều lần dọc theo vết của biển rồi **bỏ phiếu** (crop to được nhiều phiếu hơn; crop nhỏ hơn 12 px không được bỏ phiếu).

### 3.4. OBD-II — Lấy tốc độ xe (`obd_reader.hpp`)
- Mọi ô tô đời mới có **cổng OBD-II** dưới vô-lăng. Cắm adapter **ELM327** (USB hoặc Bluetooth) vào đó.
- App gửi lệnh `010D` (= "cho tôi tốc độ xe"), xe trả về 0–255 km/h. Hỏi tối đa **10 lần/s**.
- **Chỉ đọc tốc độ** — không đọc vòng tua, xi-nhan hay nhiệt độ.
- Xe tắt máy → thử lại mỗi 3 s. Adapter Bluetooth vắng mặt → thử lại 15 s trong 2 phút đầu, sau đó mỗi 45 s (thử dày hơn làm Wi-Fi của Pi chập chờn, vì Wi-Fi và Bluetooth dùng chung một chip).
- Tốc độ dùng cho: FCW (headway, "đang chạy"), hiển thị HUD.

---

## 4. Tự kiểm tra

1. Debounce và hysteresis khác nhau thế nào?
2. Vì sao LDW báo "một lần mỗi lần vượt vạch" thay vì báo liên tục khi bánh xe đè vạch?
3. Xe ở làn bên cạnh cách 5 m có kích hoạt FCW không? Vì sao?
4. Kẹt xe bò 5 km/h, xe trước cách 4 m nhưng không áp sát thêm — có báo không?
5. Vì sao một biển báo chỉ thấy trong 1 khung hình thường không hiện lên HUD?

<details><summary>Đáp án gợi ý</summary>

1. Debounce: phải kéo dài đủ lâu. Hysteresis: ngưỡng bật ≠ ngưỡng tắt.
2. Tài xế hay chạy đè vạch đứt rất lâu → báo liên tục gây phiền (50–75 % thời gian).
3. Không — chỉ xe dẫn đầu trong làn mới được xét.
4. Không — không "đang chạy" (≤ 2 m/s) và không áp sát.
5. SignTracker cần 2 lần khớp trong 3 s (trừ khi rất chắc ≥ 0.75).
</details>

---

[← Trang trước: Thị giác máy tính](02_THI_GIAC_MAY_TINH.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: C++ & Qt →](04_CPP_VA_QT.md)
