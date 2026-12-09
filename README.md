# ADAS — mã nguồn chia theo phần kiến thức

Bản SAO CHÉP tạo ngày 2026-12-09 từ `~/demo/yocto-adas` (và `~/demo/file/adas`).
Bản gốc vẫn nằm nguyên chỗ cũ; Yocto và `deploy_to_pi.sh` build từ bản gốc, không phải từ thư mục này.

| Thư mục | Phần kiến thức | File chính |
|---|---|---|
| `vạch_làn/` | Phát hiện vạch làn, biến đổi góc nhìn chim (BEV), hình học mặt đường | `lane_detector.hpp`, `bev_transformer.hpp`, `road_geometry.hpp` |
| `nhận_diện_xe_AI/` | Mạng NanoDet, ONNX Runtime / ncnn, lượng tử hoá INT8, lọc kết quả | `nanodet_engine.hpp`, `dual_engine_pipeline.hpp`, `fast_vehicle_detector.hpp`, `detection_filter.hpp`, `models/`, `công_cụ/` |
| `theo_dõi_và_cảnh_báo/` | Theo dõi xe, ước lượng khoảng cách/TTC, cảnh báo va chạm, còi | `vehicle_tracker.hpp`, `box_flow.hpp`, `beeper.hpp` |
| `hiệu_chỉnh_camera/` | Hiệu chỉnh camera, tự tìm đường chân trời/nắp capo, chuyển động của xe | `calibration_manager.hpp`, `auto_calibrator.hpp`, `ego_motion.hpp`, `calib/` |
| `OBD_tốc_độ_xe/` | Đọc tốc độ qua OBD-II (ELM327 Bluetooth) | `obd_reader.hpp`, `fake_elm.py`, `pi_obd_pair.sh` |
| `giao_diện_Qt_QML/` | Màn hình HUD: Qt, QML, cầu nối C++ ↔ QML | `qml/`, `AdasController.h`, `FrameProvider.h`, `main_qt.cpp` |
| `web_MJPEG/` | Máy chủ web xem hình và chỉnh thông số | `MjpegServer.hpp`, `pi_web_smooth.sh` |
| `luồng_xử_lý_chính/` | Vòng lặp camera, đa luồng, ghép các khối lại | `CameraWorker.h`, `adas_pipeline.hpp`, `adas_main.cpp` |
| `linux_yocto/` | Linux nhúng: layer `meta-adas`, recipe, systemd service, kernel, mạng, ghi thẻ SD | `meta-adas/`, `build-conf/`, `flash_sd.sh` |
| `triển_khai_và_đo_trên_Pi/` | Nạp lên Pi, chia nhân CPU, đo thời gian, chẩn đoán | `deploy_to_pi.sh`, `pi_net.sh`, `pi_set_mode.sh`, `pi_bench_*.sh` |
| `build_trên_laptop/` | Cài thư viện và chạy thử trên laptop | `setup_laptop_build.sh`, `run_laptop.sh` |
| `tài_liệu/` | Báo cáo, lộ trình học, `kien_thuc/`, `README_VI.md` của ứng dụng | |
| `bản_thử_python/` | Bản thử nghiệm Python cũ (YOLOP) | |

Mỗi thư mục code có thư mục con `kiểm_thử/` chứa các bài test của phần đó.

## Build trong thư mục này

`CMakeLists.txt` ở gốc đã được sửa theo bố cục mới:

```
cmake -S . -B build -DONNXRUNTIME_DIR=/usr/local -Dncnn_DIR=$HOME/claude_scratch/ncnn/install-x86/lib/cmake/ncnn
cmake --build build -j6
```

Các file `.sh` vẫn trỏ tới đường dẫn của bản gốc (`sources/meta-adas/...`), chưa sửa theo bố cục này.
