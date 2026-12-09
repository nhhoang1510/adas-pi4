# Trang 08 — Công Cụ & Quy Trình Làm Việc

[← Trang trước: Mạng & Triển khai](07_MANG_VA_TRIEN_KHAI.md) · [Mục lục](00_MUC_LUC.md)

> **Câu hỏi của trang này:** Repo có rất nhiều script `.sh` và `.py`. Cái nào để làm gì, và chúng ghép lại thành một **quy trình** thế nào?

---

## 1. Ý tưởng đời thường

Một xưởng sửa xe không chỉ có chiếc xe — còn có **đồ nghề**: máy đo, kích, máy chẩn đoán. Dự án cũng vậy: app ADAS là chiếc xe, còn các script là đồ nghề để **thử trên laptop, đo trên Pi, dạy model, kiểm tra**.

Quy tắc vàng của dự án: **mọi thay đổi đều phải đo được**. Gần như mỗi script đều in ra con số (FPS, ms, % CPU, độ chính xác) và lưu thành file `.log`.

---

## 2. Khái niệm cốt lõi

### 2.1. Script shell (`.sh`)
Một danh sách lệnh Linux chạy tuần tự, như "công thức" để không phải gõ tay mỗi lần. Chạy bằng `./ten_script.sh`.

### 2.2. Script Python (`.py`)
Python dễ viết, nhiều thư viện (OpenCV, ONNX Runtime, PyTorch) → hợp để thử nghiệm, dạy model, đánh giá. **Không chạy trên Pi** trong sản phẩm; chỉ dùng trên laptop.

### 2.3. Benchmark và profile
- **Benchmark**: đo **tốc độ** (một model chạy mất bao nhiêu ms).
- **Profile**: đo **ai tốn** tài nguyên (luồng nào chiếm bao nhiêu % CPU).

### 2.4. Telemetry
Số liệu app tự báo ra trong lúc chạy (FPS, biển đang thấy, trạng thái OBD…). Các script đọc telemetry qua trang web của app.

### 2.5. Dữ liệu tổng hợp (synthetic data)
Thay vì chụp hàng nghìn ảnh thật, **vẽ ra bằng máy tính** ảnh có đáp án sẵn. Rẻ và có thể tạo đủ mọi trường hợp hiếm (nắng gắt, mờ, nghiêng…).

### 2.6. Thiết bị giả (mock / fake)
Giả lập một thiết bị không có trong tay (ví dụ adapter OBD) để kiểm tra code mà không cần ra xe.

---

## 3. Trong dự án của bạn

### 3.1. Công cụ Python — `sources/meta-adas/recipes-apps/adas-app/files/adas-app/tools/`
| File | Làm gì |
|---|---|
| `adas_lab.py` | Chạy pipeline nhận thức của Pi **trên laptop**, từng khung — bản chép Python từng dòng của code C++ (`lane_detector.hpp`…) để thử nghiệm và vẽ ra xem |
| `quant_int8.py` | Lượng tử hoá INT8 cho NanoDet hoặc tsr17, hiệu chỉnh trên ảnh dashcam thật (trang 01) |
| `speed_sign_synth.py` | Vẽ biển P.127 (theo QCVN 41:2019: viền đỏ, nền trắng, số đen) cho mọi giá trị 5–120 km/h, kích thước 12–64 px, nghiêng, mờ, nén JPEG, nắng/bóng râm… |
| `train_speed_value.py` | Dạy model `speed_value.onnx` từ ảnh tổng hợp ở trên |
| `eval_speed_value.py` | Kiểm tra **trọn đường**: dán biển giả vào video thật → tsr17 phát hiện → đọc số → bỏ phiếu như `SignTracker` |
| `fake_elm.py` | Giả lập adapter ELM327 v1.5 trên một cổng ảo (pty). Có thể giả "xe tắt máy" vài giây đầu, hoặc "rút adapter" giữa chừng rồi cắm lại |

### 3.2. Test C++ — `tools/cpp_test/` và `tests/`
Biên dịch cùng các file `.hpp` thật của app, nên kiểm tra đúng thuật toán sẽ chạy trên Pi:
`test_lane` (vạch làn), `test_noise` (video nhiễu tổng hợp có đáp án), `test_flow` (box flow), `test_calib` (tự hiệu chỉnh), `test_barrier`, `test_engine`, `test_pipeline`, `test_full`, `test_adas_pipeline`, `test_ab_comparison` (so sánh hai phiên bản A/B).

### 3.3. Chạy trên laptop
| Script | Làm gì |
|---|---|
| `setup_laptop_build.sh` | Cài thư viện và build app cho laptop x86 (Ubuntu 20.04+) |
| `run_laptop.sh` | Chạy app trên laptop: xem cả HUD QML lẫn luồng video AI, không cần Pi |

### 3.4. Script làm việc với Pi (qua Wi-Fi `pi4`)
Đặc điểm chung: laptop chỉ có một Wi-Fi, nên mỗi script **tự sang mạng Pi, làm xong việc, rồi tự nối lại Wi-Fi cũ**.

**Triển khai** (trang 07)
| Script | Làm gì |
|---|---|
| `deploy_fast.sh` | Build trên mạng nhà → sang Pi chép file → restart → về nhà |
| `deploy_to_pi.sh` | Build + chép binary, script, splash, service sang Pi |
| `pi_check_deploy.sh` | Kiểm tra (và nếu muốn thì nạp) bản mới lên Pi |
| `pi_net.sh` | Chuyển laptop qua lại mạng Pi / mạng nhà |
| `flash_sd.sh` | Ghi image Yocto lên thẻ SD |

**Đo đạc**
| Script | Đo gì | Kết quả |
|---|---|---|
| `pi_bench_models.sh` | Tốc độ từng model trên Pi (tạm dừng app để khỏi tranh CPU) | `pi_bench_models.log` |
| `pi_bench_hybrid.sh` | FPS của từng **cấu hình** app (mỗi cấu hình = một dòng biến môi trường, ví dụ `ADAS_CV_ONLY=1`) trên cùng một video | `pi_bench_hybrid.log` |
| `pi_cpu_profile.sh` | % CPU của **từng luồng** trong app, gộp theo tên luồng | `pi_cpu_profile.log` |
| `pi_web_smooth.sh` | Độ mượt trang web: khoảng cách giữa các ảnh + độ trễ Wi-Fi | `pi_web_smooth*.log` |
| `pi_test_tsr.sh` | Chạy một video ~60 s, ghi biển nhận được, tốc độ TSR, FPS | `pi_test_tsr.log` |

**Chẩn đoán & cấu hình**
| Script | Làm gì |
|---|---|
| `pi_diag.sh` | Lấy thông tin chẩn đoán (**chỉ đọc**, không sửa gì) |
| `pi_set_mode.sh` | Đổi chế độ app, ví dụ `cv` = chỉ thị giác cổ điển (`ADAS_CV_ONLY=1`) |
| `pi_fix_videocalib.sh` | Nạp file hiệu chỉnh mới (sao lưu bản cũ thành `.bak`) và hiệu chỉnh lại |
| `pi_obd_pair.sh` | Ghép đôi ELM327 Bluetooth **một lần**: tự tìm thiết bị tên OBD/ELM/V-LINK/Vgate, hoặc chỉ định MAC |
| `pi_sign_demo.sh` | Cho HUD lần lượt hiện từng biển (đổi mỗi 3 s) và **chụp màn hình LCD thật** (`pi_sign_demo/fb_*.raw`) |

### 3.5. Quy trình làm việc điển hình

```mermaid
flowchart TD
    A["Ý tưởng / lỗi thấy trên video"] --> B["Thử bằng adas_lab.py<br/>hoặc test C++ trên laptop"]
    B --> C{"Đo tốt hơn?"}
    C -- "Không" --> A
    C -- "Có" --> D["Sửa .hpp thật<br/>chạy run_laptop.sh"]
    D --> E["deploy_fast.sh lên Pi"]
    E --> F["Đo trên Pi:<br/>pi_bench_hybrid / pi_cpu_profile / pi_test_tsr"]
    F --> G{"Pi chạy ổn,<br/>đủ nhanh?"}
    G -- "Không" --> D
    G -- "Có" --> H["Ghi số liệu vào log / tài liệu"]
```

Với **model mới** (ví dụ tsr21 đang làm):
dữ liệu (thật + tổng hợp) → train trên GPU laptop → export ONNX `imgsz=(224, 640)` → `quant_int8.py` → so với model cũ → cập nhật bảng lớp biển trong `traffic_sign_engine.hpp` và HUD → deploy.

### 3.6. Tài liệu có sẵn trong repo
`ADAS_PROJECT_SUMMARY.md`, `ADAS_V3_README.md`, `BAO_CAO_DU_AN.md`, `TONG_KET_CONG_VIEC.md`, `README_VI.md` (trong thư mục app), và `KIEN_THUC_ADAS.md` (bản tóm tắt của bộ tài liệu này).

---

## 4. Tự kiểm tra

1. Muốn biết luồng nào trong app ngốn CPU nhất trên Pi, chạy script nào?
2. Không có adapter OBD trong tay, làm sao kiểm tra `obd_reader.hpp`?
3. Vì sao model đọc số tốc độ được dạy bằng ảnh tổng hợp?
4. Vì sao hầu hết script `pi_*.sh` đều tự nối lại Wi-Fi cũ?
5. `adas_lab.py` khác `run_laptop.sh` ở điểm nào?

<details><summary>Đáp án gợi ý</summary>

1. `pi_cpu_profile.sh`.
2. `fake_elm.py` giả lập ELM327 trên cổng ảo.
3. Tạo được đủ 24 giá trị tốc độ ở mọi điều kiện, có sẵn đáp án, không cần chụp ảnh thật.
4. Laptop chỉ có một Wi-Fi; mạng Pi không có Internet.
5. `adas_lab.py` là bản Python để thử thuật toán từng khung; `run_laptop.sh` chạy chính app C++ thật trên laptop.
</details>

---

[← Trang trước: Mạng & Triển khai](07_MANG_VA_TRIEN_KHAI.md) · [Mục lục](00_MUC_LUC.md)
