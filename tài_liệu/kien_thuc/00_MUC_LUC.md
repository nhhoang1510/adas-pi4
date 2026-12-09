# Kiến Thức Dự Án ADAS — Giải Thích Cho Người Mới Bắt Đầu

Bộ tài liệu này giải thích **từng lĩnh vực** trong dự án ADAS, viết cho người **chưa biết gì**.
Mỗi lĩnh vực là một trang riêng. Mỗi trang đi theo cùng một khuôn:

1. **Ý tưởng đời thường** — so sánh với thứ quen thuộc.
2. **Khái niệm cốt lõi** — giải thích từng từ chuyên môn.
3. **Trong dự án của bạn** — nó nằm ở file nào, làm gì, con số thật.
4. **Tự kiểm tra** — vài câu hỏi để biết mình đã hiểu chưa.

> Mọi con số "trong dự án" đều lấy từ mã nguồn `sources/meta-adas` hoặc log trong repo.
> Bản tóm tắt ngắn gọn (dành cho người đã biết) nằm ở `../KIEN_THUC_ADAS.md`.

---

## Dự án này làm gì? (đọc trước tiên)

Hãy tưởng tượng bạn có một **người phụ lái** ngồi cạnh, mắt luôn nhìn đường và nhắc bạn:

- "Xe đang lệch khỏi làn!" → **LDW** (Lane Departure Warning)
- "Xe phía trước gần quá, phanh đi!" → **FCW** (Forward Collision Warning)
- "Phía trước có biển giới hạn 50 km/h" → **TSR** (Traffic Sign Recognition)

Dự án của bạn chế tạo người phụ lái đó bằng:
- một **camera** gắn trên xe (đôi mắt),
- một máy tính nhỏ **Raspberry Pi 4** (bộ não),
- một **màn hình 3.5 inch** (miệng — để báo cho tài xế),
- một **bộ đọc OBD-II** cắm vào xe (để biết xe đang chạy bao nhiêu km/h).

```mermaid
flowchart LR
    A["Camera<br/>(đôi mắt)"] --> B["Raspberry Pi 4<br/>(bộ não)"]
    C["OBD-II<br/>(đồng hồ tốc độ xe)"] --> B
    B --> D["Màn hình HUD<br/>(cảnh báo tài xế)"]
    B --> E["Điện thoại xem qua Wi-Fi"]
```

---

## Danh sách các trang

| Trang | Lĩnh vực | Trả lời câu hỏi |
|---|---|---|
| [01](01_AI_DEEP_LEARNING.md) | AI & Deep Learning | Máy "nhìn thấy" xe và biển báo bằng cách nào? |
| [02](02_THI_GIAC_MAY_TINH.md) | Thị giác máy tính | Làm sao tìm vạch kẻ đường và đo khoảng cách từ một bức ảnh? |
| [03](03_THUAT_TOAN_ADAS.md) | Thuật toán ADAS | Khi nào thì cảnh báo? Dựa vào đâu? |
| [04](04_CPP_VA_QT.md) | Lập trình C++ & Qt | Phần mềm được viết thế nào để chạy nhanh và vẽ lên màn hình? |
| [05](05_YOCTO_EMBEDDED_LINUX.md) | Embedded Linux & Yocto | Hệ điều hành trên Pi được "may đo" ra sao? |
| [06](06_PHAN_CUNG.md) | Phần cứng | Các linh kiện là gì, nối với nhau thế nào? |
| [07](07_MANG_VA_TRIEN_KHAI.md) | Mạng & Triển khai | Làm sao đưa phần mềm mới lên Pi và xem từ điện thoại? |
| [08](08_CONG_CU.md) | Công cụ & Quy trình | Các script trong repo dùng để làm gì? |

**Thứ tự đọc gợi ý:** 06 (phần cứng — dễ hình dung nhất) → 01 → 02 → 03 → 04 → 05 → 07 → 08.

---

## Từ điển siêu ngắn (gặp là tra)

| Từ | Nghĩa nôm na |
|---|---|
| ADAS | Hệ thống hỗ trợ người lái |
| Model / mô hình | "Bộ não nhân tạo" đã được dạy để nhận ra thứ gì đó |
| Frame / khung hình | Một bức ảnh trong video (video = nhiều ảnh liên tiếp) |
| FPS | Số khung hình xử lý mỗi giây |
| Pixel (px) | Một điểm ảnh — ảnh 640×360 có 640 cột và 360 hàng điểm |
| Thread / luồng | Một "công nhân" trong chương trình; nhiều luồng = nhiều việc song song |
| Core / nhân | Một bộ xử lý trong CPU; Pi 4 có 4 nhân |
| Recipe | "Công thức nấu" để Yocto build một gói phần mềm |
| Service | Chương trình tự chạy nền khi máy bật |
