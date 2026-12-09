# Tổng kết công việc — ADAS trên Raspberry Pi 4 (Yocto)

Cập nhật: 30/10/2026. File này ghi lại **đã làm gì, gặp khó khăn gì và đã giải quyết thế nào**, theo trình tự thời gian.
Giải thích lý thuyết, so sánh công nghệ, hạn chế và hướng phát triển nằm trong `BAO_CAO_DU_AN.md`.
Chi tiết kỹ thuật từng phiên bản (tham số, biến môi trường, số đo) nằm trong
`sources/meta-adas/recipes-apps/adas-app/files/adas-app/README_VI.md`.

> `ADAS_PROJECT_SUMMARY.md` là báo cáo của giai đoạn đầu (YOLOPv2). Kiến trúc đó đã được thay thế; file được giữ lại làm lịch sử.

---

## 1. Hiện trạng hệ thống

| Thành phần | Hiện tại |
|---|---|
| Phần cứng | Raspberry Pi 4 (4 nhân Cortex‑A72), camera USB UVC, LCD SPI 3.5" 480×320 (ILI9486, `/dev/fb0`, RGB565) |
| Hệ điều hành | Yocto Scarthgap 5.0, systemd, Qt5 `linuxfb` (không X11/Wayland), Wi‑Fi AP `pi4` – 192.168.4.1 |
| Vạch làn | Computer vision cổ điển mỗi khung (ridge filter → BEV → cửa sổ trượt → Tukey IRLS → Kalman), giữ và đoán làn khi vạch mờ |
| Xe | NanoDet‑Plus INT8 320×320 trên nhân riêng (~5–6 lần/s), cửa sổ nhìn xa quanh điểm tụ, bù trễ bằng optical flow, tracker Kalman mỗi khung |
| Khoảng cách / FCW | Hợp nhất mặt đất + bề rộng xe, lọc Kalman [z, ż], TTC, headway; xe dẫn đầu tới ~60–70 m |
| Biển báo | YOLO11s 640×224 INT8 (32 loại biển VN) + CNN đọc số tốc độ 5–120 km/h, bỏ phiếu theo track |
| Hiệu chuẩn | Tự động: chân trời, điểm tụ, capô, f·h, chiều cao camera; giám sát lệch và tự hiệu chuẩn lại |
| Hiển thị | HUD QML trên LCD (30 FPS) + dashboard web (luồng đẩy `/api/live`, ~29,5 ảnh/s trên Pi) |

---

## 2. Các giai đoạn, khó khăn và cách giải quyết

### Giai đoạn 1 — Dựng hệ điều hành bằng Yocto (≈14/10)

| Khó khăn | Nguyên nhân | Giải quyết |
|---|---|---|
| `Could not inherit qt5-cmake.bbclass` | Thiếu layer `meta-qt5` | Thêm vào `clone_layers.sh` và `bblayers.conf` |
| `Nothing RPROVIDES qtbase-fonts` | Gói bị đổi tên ở Scarthgap | Dùng `ttf-dejavu-sans` + `fontconfig` |
| ONNX Runtime sai checksum, lỗi QA | Dùng bản prebuilt aarch64 | Cập nhật SHA256, `INSANE_SKIP`, `INHIBIT_PACKAGE_STRIP` |
| App crash khi tạo session ONNX | File model chỉ là con trỏ Git LFS (130 B) | `git lfs pull`; `adas-launch.sh` kiểm tra kích thước model |
| Dòng đăng nhập vẽ đè lên HUD | `getty@tty1` | `Conflicts=getty@tty1.service`, tắt con trỏ fbcon |
| Boot chậm | Kernel vẽ log lên LCD SPI, nhiều gói thừa | Bỏ `console=tty1`, driver LCD built‑in, bỏ bluetooth/audio/avahi/python, `adas.service` chạy ngay sau udev |

### Giai đoạn 2 — Web và video thử (≈19/10)

| Khó khăn | Giải quyết |
|---|---|
| Upload video nhưng không xử lý AI | `switchSource()` đồng bộ bằng `std::promise`, ghi file nguyên tử (tạm → rename) |
| Video phát giật | Điều nhịp theo `steady_clock`, bù trễ |
| SSH hỏi fingerprint mỗi lần deploy | `StrictHostKeyChecking=no` trong `deploy_to_pi.sh` |

### Giai đoạn 3 — Từ YOLOPv2 sang kiến trúc lai (20–28/10)

| Khó khăn | Nguyên nhân | Giải quyết |
|---|---|---|
| YOLOPv2 ~180 ms/lần trên Pi, khung hình giật | Một mạng lớn làm 3 việc | Bỏ YOLOPv2; tách: TwinLiteNet (làn) + NanoDet (xe), sau đó làn chuyển hẳn sang CV cổ điển |
| `NO_LANE` vĩnh viễn trên đường có vạch | Tên I/O của model bị cố định trong code | Engine tự đọc tên/kích thước I/O, tự phát hiện output bị đảo |
| Làn bám sai mãi sau một lần khởi tạo sai, "luôn thẳng" | Tracker cũ gán điểm theo dự đoán | `LaneDetector` mới: BEV theo mét, histogram + cửa sổ trượt, kiểm tra bề rộng/song song |
| Lan can, bó vỉa, thân xe bị nhận là vạch | Mask chỉ dựa trên độ sáng | 4 lớp lọc: hai bên vạch phải là mặt đường, vạch mảnh trong BEV, thành phần liên thông dài, hành lang làn của mình |
| Nhiễu: bóng cây, vết nứt, lóa, mũi tên | — | Median dọc, tương phản tương đối, Tukey IRLS, fit chung hai vạch song song, Kalman theo hiệp phương sai thật của phép fit. RMSE 0,37 → 0,08 m; báo nhầm 222 → 0 khung |
| Box phủ capô → "LEAD 2,8 m" | Detector nhận capô là xe | `detection_filter.hpp`: loại box trên chân trời, trong capô, sai tỉ lệ, sai bề rộng |
| Xe làn bên bị chọn làm xe dẫn đầu | "Trong làn" = 35% bề rộng chồng lấn | Tâm **mặt đuôi** xe phải nằm trong làn tại đúng khoảng cách, theo làn cong x(z) |
| CUT‑IN giả khi đánh lái | Vận tốc ngang tính trong hệ camera | Vận tốc ngang so với tâm làn, điều kiện thời gian/khoảng hở |
| Khoảng cách nhảy, horizon giằng co | Hai nguồn horizon | Một nguồn duy nhất: hiệu chuẩn |
| File hiệu chuẩn đọc sai | Locale vi_VN: `strtod("0.4500")` = 0 | `LC_NUMERIC=C` |

### Giai đoạn 4 — Tự hiệu chuẩn (v3.3 → 29/10)

| Khó khăn | Giải quyết |
|---|---|
| Mỗi camera/xe lắp một kiểu, đo tay không thực tế | Pha A: điểm tụ (RANSAC trong ảnh), capô; pha B: f·h từ dòng chuyển động mặt đường so với tốc độ thật |
| Video thử không có tốc độ | Chế độ video nhanh 10–20 s: capô, chân trời từ xe, điểm tụ từ cặp vạch, chiều cao từ bề rộng làn 3,5 m |
| Taplô tối → capô nhận ở 0,73H thay vì 0,88H, chỉ thấy làn 3% thời gian | Phân vị 75% độ thay đổi theo hàng; ước lượng "yếu" không được dời capô đã áp dụng. Thấy làn 3% → 94% |
| Chân lan can làm làn rộng gấp 1,4 lần → chiều cao camera 0,84 m | Chọn vạch **gần nhất** đủ mạnh, không phải mạnh nhất |
| Vệt phản chiếu trên kính bị nhận là vạch | `StaticMaskFilter`: loại vùng sáng đứng yên |

### Giai đoạn 5 — Giảm cảnh báo giả (29/10)

| Khó khăn | Giải quyết |
|---|---|
| Báo đỏ lệch làn 30–75% thời gian (tài xế hay đè vạch đứt) | Cảnh báo thành **sự kiện**: bánh vượt vạch 0,3 m (đường cảnh báo muộn nhất ISO 17361), giữ 2,5 s, chỉ báo lại khi đã quay vào |
| Vị trí vạch sai 0,6 m khi lệch góc 0,1 rad | Đo vạch ở khoảng gần nhất nhìn thấy (`ldw_ref_z_max = 8 m`), không ngoại suy về z = 0 |
| "PHANH GẤP" giả | TTC chỉ khi tiếp cận có ý nghĩa thống kê **và** box to ra theo cả hai chiều; xe sinh ở mép ảnh phải ổn định 1 s |
| Kết quả: video WEBVISION 3 phút | Báo đỏ đúng 29,5 s và 71,9 s, 0 báo nhầm (CV thuần) |

### Giai đoạn 6 — 30 FPS trên Pi: chế độ lai và INT8 (29–30/10)

| Khó khăn | Giải quyết |
|---|---|
| AI chặn vòng chính | Vòng chính (làn CV, tracker, HUD) ở nhân 1; NanoDet nhân 2; biển báo nhân 0+3 |
| Box xe trễ ~0,2 s so với khung hiện tại | `box_flow.hpp`: Lucas‑Kanade dời box về khung hiện tại. IoU cao tốc 0,57 → 0,67 |
| Model FP32 chậm | INT8 tĩnh QDQ theo kênh, hiệu chuẩn trên khung dashcam thật: NanoDet 151 → 85 ms, biển báo 641 → 324 ms; AP50 0,466 → 0,465 |
| Hai mô hình tranh nhân 3 (98% tải) | Tách nhân: xe nhân 2, biển báo nhân 0+3 |

### Giai đoạn 7 — Biển báo và đọc số tốc độ (29–30/10)

| Khó khăn | Giải quyết |
|---|---|
| Biển quá nhỏ khi thu cả khung về 320/416 (mất 75–85% biển) | Chỉ cho model nhìn **dải 640×224** quanh chân trời ở độ phân giải gốc: giữ 92% số biển |
| Lớp "Giới hạn tốc độ" không có con số | Tầng 2: CNN 25 lớp trên ảnh xám 32×32 (≈206 nghìn tham số, < 1 ms/biển) |
| Không có dữ liệu biển tốc độ VN có nhãn | Sinh ảnh tổng hợp theo QCVN 41:2019, 10 font, làm xấu như camera thật; mẫu âm từ biển khác và nền |
| Bản v1 sai trên ảnh thật | Mẫu âm lỡ chứa biển 70/90 thật → loại bỏ, train lại v2: 26/26 ảnh thật đúng |
| Biển hạn chế chiều cao 9 px bị đọc thành 70 | Biển < 12 px không bỏ phiếu; bỏ phiếu theo track có trọng số kích thước |
| Trên Pi TSR ~0,7 s/lần → ít lượt nhìn, giá trị thường chưa quyết | Còn mở: có thể hạ ngưỡng bỏ phiếu cho Pi |

### Giai đoạn 8 — Các sửa đổi 30/10 (phiên này)

| Yêu cầu / khó khăn | Giải quyết | Kết quả |
|---|---|---|
| Web không mượt, không thời gian thực (kéo `/api/frame.jpg` theo kiểu polling) | Luồng đẩy `/api/live` (multipart, kèm telemetry trong header); **bỏ khung** khi hàng đợi socket > 16 KB (`SIOCOUTQ`) để không dồn trễ; tự quay về polling nếu lỗi | 29,5 ảnh/s trên Pi |
| Icon camera không đỏ khi mất camera | Mất video → đỏ, AI lỗi → cam, bình thường → xanh | — |
| Vạch mờ → mất làn đột ngột | **Giữ và đoán làn** 2,5 s: dịch làn theo tốc độ ngang cuối cùng (giảm dần theo hàm mũ, giới hạn 0,4 m), trạng thái `HOLD`, không cảnh báo khi đang đoán, bám lại ngay khi thấy vạch | Làn liên tục qua đoạn vạch mờ |
| Pi chạy lâu, camera xê dịch nhưng **không bao giờ hiệu chuẩn lại**; chân trời sai làm vạch bắt sai | Bộ giám sát dùng cổng điều kiện tính bằng hình học hiệu chuẩn hiện tại — khi hiệu chuẩn đã sai thì cổng không bao giờ mở. Đổi sang cổng trong không gian ảnh (không phụ thuộc hiệu chuẩn) và loại khung đang HOLD | Trên desktop: phát hiện lệch và hiệu chuẩn lại đúng |
| Đo xe phía trước tới 60 m | (1) Ghép **khung nhìn xa** 320×128 ở độ phân giải gốc quanh điểm tụ vào phần viền trống của ảnh vào NanoDet (gần như miễn phí: 8 → 10 ms trên x86). (2) Làn sau 40 m kéo thẳng theo hướng tại 40 m thay vì ngoại suy đa thức bậc 2 | Xe bám xa nhất 40 → 85–101 m; xe dẫn đầu 40 → 62–72 m |

### Các lỗi nhỏ khi làm công cụ

- Script đo ping treo ở `wait` (chờ cả process substitution) → `wait $PING_PID`.
- `pkill -f` trúng chính shell của nó → mẫu `'mine_ne[g].py'`.
- Pillow 7 không có `getbbox` → `getsize`.
- `#define private public` làm hỏng header chuẩn → include header chuẩn trước.
- Script kiểm tra deploy báo "chưa thấy bản mới" giả do canh thời gian.

---

## 3. Việc còn mở

| Việc | Ghi chú |
|---|---|
| Deploy các bản sửa 30/10 (giám sát hiệu chuẩn, nhìn xa 60 m) | `cd /home/hoang/demo/yocto-adas && ./pi_check_deploy.sh --force` |
| Đọc số tốc độ trên Pi ít khi quyết | Đã cải thiện (bám biển + bỏ phiếu theo thời gian, 08/11), cần thử lại trên Pi |
| Capô bị ước lượng lại 0,934H trong đoạn đêm | Chưa sửa |
| So sánh ncnn với ONNX Runtime | Cần tải ncnn |
| Khoảng cách ở 40–60 m mới kiểm tra sơ bộ | Cần video có đáp án (GPS/radar/laser) |

## 4. Bản sao lưu trước mỗi lần sửa

Thư mục `/tmp/claude-1000/-home-hoang/dc087953-9c0d-4bdc-910f-015dcfbdd3d6/scratchpad/` chứa `*.before_live`, `*.before_value`, `*.before_hold`,
`*.before_monitor`, `*.before_far`. Thư mục này là tạm, có thể bị xóa khi khởi động lại máy. Nên chép ra chỗ khác nếu cần giữ lâu.

Bản sao lưu trước lần sửa 08/11 (video 60 fps, đọc số biển tốc độ): `/home/hoang/claude_scratch/before_fps60/`. Công cụ đo biển báo: `/home/hoang/claude_scratch/tsrsim/` (`matrix.sh`, `tsr_video.cpp`).
