# Trang 07 — Mạng & Triển Khai

[← Trang trước: Phần cứng](06_PHAN_CUNG.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Công cụ →](08_CONG_CU.md)

> **Câu hỏi của trang này:** Pi nằm trong xe, không có bàn phím, không có Internet. Làm sao **xem** nó đang thấy gì, và làm sao **đưa phần mềm mới** lên mà không phải tháo thẻ nhớ?

---

## 1. Ý tưởng đời thường

Pi tự **phát Wi-Fi riêng**, giống một chiếc điện thoại bật điểm phát sóng (hotspot).
- Điện thoại / laptop nối vào Wi-Fi đó → mở trình duyệt → xem camera và trạng thái ADAS trực tiếp.
- Laptop nối vào Wi-Fi đó → "ném" file chương trình mới sang → bảo Pi chạy lại. Mất vài chục giây thay vì build lại cả hệ điều hành và ghi lại thẻ SD.

---

## 2. Khái niệm cốt lõi

### 2.1. Địa chỉ IP và mạng con
Mỗi máy trong mạng có một **địa chỉ IP**, như số nhà. `192.168.4.1/24` nghĩa là: Pi ở số nhà `.1`, cả "con phố" gồm các số `192.168.4.0` – `192.168.4.255`.

### 2.2. Access Point (AP) và hostapd
Bình thường Wi-Fi của Pi **đi bắt** sóng nhà bạn (chế độ client). Ở chế độ **AP**, Pi **phát** sóng cho máy khác bắt vào. Chương trình làm việc này trên Linux là **hostapd**.

### 2.3. DHCP
Máy mới vào mạng cần được **cấp số nhà**. **DHCP server** là "bác tổ trưởng" phát số tự động. **DHCP client** là máy xin số.

### 2.4. systemd-networkd
Phần của systemd quản lý mạng. Cấu hình bằng file `.network`: card mạng nào, IP gì, có làm DHCP server không.

### 2.5. SSH và SCP
- **SSH**: điều khiển máy khác từ xa bằng dòng lệnh, có mã hoá. `ssh root@192.168.4.1 "systemctl restart adas"` = "chạy lệnh này trên Pi".
- **SCP**: chép file qua SSH. `scp adas_pi4 root@192.168.4.1:/usr/bin/` = "chép file này sang Pi".

### 2.6. HTTP và MJPEG
- **HTTP**: cách trình duyệt nói chuyện với web server.
- **MJPEG**: server gửi liên tục từng ảnh JPEG trong **một** kết nối, trình duyệt hiển thị nối tiếp như video. Đơn giản, trình duyệt nào cũng xem được.

---

## 3. Trong dự án của bạn

### 3.1. Wi-Fi do Pi phát — `hostapd.conf` + `25-wlan0.network`
| Thông số | Giá trị |
|---|---|
| Tên Wi-Fi (SSID) | **`pi4`** |
| Băng tần / kênh | 2.4 GHz (`hw_mode=g`), kênh 7 |
| Bảo mật | WPA2-PSK, `country_code=VN` |
| IP của Pi | **`192.168.4.1/24`** |
| Cấp IP cho máy khác | DHCP server của systemd-networkd, 20 địa chỉ (`PoolOffset=10`, `PoolSize=20`), DNS trỏ về Pi |

### 3.2. Cổng mạng dây — `20-eth0.network`
`eth0` dùng **DHCP client**: cắm vào router nhà thì tự xin IP. `RequiredForOnline=no` → Pi **không chờ** có mạng dây mới khởi động xong.

### 3.3. Xem trực tiếp — `MjpegServer.hpp`
Nối vào Wi-Fi `pi4` → mở **`http://192.168.4.1:8080`**: trang dashboard "ADAS AI Studio" với video có vẽ kết quả (vạch làn, hộp xe, biển báo) và thông số.

### 3.4. Đưa phần mềm mới lên Pi
Image có `ssh-server-openssh` và cho đăng nhập `root` (bản phát triển), nên deploy bằng SSH/SCP.

**`deploy_to_pi.sh [IP]`** (mặc định `192.168.4.1`):
1. Đồng bộ mã nguồn mới vào thư mục build của Yocto và biên dịch lại `adas_pi4` (bỏ qua nếu `SKIP_BUILD=1`).
2. `ssh` dừng service `adas`.
3. `scp` binary sang `/usr/bin/adas_pi4.tmp`, rồi đổi tên thành `adas_pi4` — đổi tên là thao tác **nguyên tử**, không bao giờ có file chép dở.
4. Chép `adas-launch.sh`, ảnh splash, file service; `systemctl daemon-reload`.
5. Bật lại service.

**`deploy_fast.sh ['<lệnh trên Pi>']`** — bản tiện hơn:
- **Build trên mạng nhà** (cần Internet), **chỉ sang Wi-Fi Pi** lúc chép file, rồi **tự về mạng nhà**.
- In trạng thái service và số lần đã restart sau 6 s, để biết app có chạy ổn không.
- Có thể kèm một lệnh chạy trên Pi sau khi deploy.

**`pi_net.sh`** — chuyển laptop qua lại giữa hai mạng:
```
./pi_net.sh on            # vào Wi-Fi pi4
./pi_net.sh off           # về mạng nhà
./pi_net.sh run <lệnh>    # vào pi4, chạy lệnh, LUÔN về mạng nhà (kể cả lỗi / Ctrl+C)
./pi_net.sh ssh '<lệnh>'  # = run ssh root@192.168.4.1 '<lệnh>'
```
Trong lúc ở mạng Pi, script **tắt tự-kết-nối** các Wi-Fi đã lưu. Lý do ghi trong script: Wi-Fi của Pi không có Internet, nên NetworkManager hay tự nhảy sang mạng khác giữa chừng, làm `scp`/`ssh` bị treo.

### 3.5. Khi nào phải ghi lại thẻ SD?
| Thay đổi | Cách đưa lên |
|---|---|
| Code C++ / QML của app, script launch, service | `deploy_fast.sh` (vài chục giây) |
| Model trong `/opt/adas/models` | chép bằng `scp` |
| Kernel, driver, thư viện hệ thống, gói mới | build lại image bằng BitBake + `flash_sd.sh` |

> Nhắc lại: chỉ rút thẻ SD khi **Pi đã tắt điện**.

---

## 4. Tự kiểm tra

1. Muốn xem camera của Pi trên điện thoại, làm những bước nào?
2. Vì sao chép sang `adas_pi4.tmp` rồi mới đổi tên?
3. Vì sao `deploy_fast.sh` build trên mạng nhà chứ không build khi đang nối Wi-Fi Pi?
4. Sửa ngưỡng FCW trong `vehicle_tracker.hpp` thì có cần ghi lại thẻ SD không?

<details><summary>Đáp án gợi ý</summary>

1. Nối Wi-Fi `pi4` → mở `http://192.168.4.1:8080`.
2. Đổi tên là nguyên tử → không bao giờ chạy phải file chép dở.
3. Build có thể cần Internet; Wi-Fi Pi không có Internet. Ở mạng Pi càng ngắn càng tốt.
4. Không — chỉ là code app, dùng `deploy_fast.sh`.
</details>

---

[← Trang trước: Phần cứng](06_PHAN_CUNG.md) · [Mục lục](00_MUC_LUC.md) · [Trang sau: Công cụ →](08_CONG_CU.md)
