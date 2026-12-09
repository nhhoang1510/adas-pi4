
#pragma once
#include "yolopv2_inference.hpp"
#include <stdexcept>
#include <cstring>

class YOLOPv2Engine {
public:
    struct Config {
        std::string  weights_path;
        std::string  device     = "cpu"; 
        float        conf_thres = 0.30f;
        float        iou_thres  = 0.45f;
        int          imgsz      = 640;    // mặc định 640x640
        int          stride     = 32;
        int          intra_threads = 4;   // Số thread intra-op (2 cho hybrid, 4 cho standalone)
        int          inter_threads = 2;   // Số thread inter-op
    };

    explicit YOLOPv2Engine(const Config& cfg)
        : cfg_(cfg)
    {
        Ort::SessionOptions so;
        so.SetGraphOptimizationLevel(ORT_ENABLE_ALL);
        so.SetIntraOpNumThreads(cfg_.intra_threads);
        so.SetInterOpNumThreads(cfg_.inter_threads);
        printf("[YOLOPv2 C++] ORT threads: intra=%d, inter=%d\n", cfg_.intra_threads, cfg_.inter_threads);

        // Thêm Execution Provider theo ưu tiên: CUDA > DML > CPU
        bool provider_set = false;

#ifdef ORT_HAS_CUDA
        if (cfg_.device != "cpu") {
            OrtCUDAProviderOptions cuda_opts{};
            cuda_opts.device_id = 0;
            try {
                so.AppendExecutionProvider_CUDA(cuda_opts);
                provider_set = true;
                printf("[YOLOPv2 C++] CUDA EP activated.\n");
            } catch (...) {
                printf("[YOLOPv2 C++] CUDA EP not available, fallback.\n");
            }
        }
#endif

#ifdef ORT_HAS_DML
        if (!provider_set && cfg_.device != "cpu") {
            try {
                so.AppendExecutionProvider_DML(0);
                provider_set = true;
                printf("[YOLOPv2 C++] DirectML EP activated.\n");
            } catch (...) {
                printf("[YOLOPv2 C++] DML EP not available, fallback to CPU.\n");
            }
        }
#endif
        if (!provider_set)
            printf("[YOLOPv2 C++] CPU EP.\n");

        // Load session
        session_ = std::make_unique<Ort::Session>(env_,
            cfg_.weights_path.c_str(), so); 

        // Lấy input info
        auto input_info = session_->GetInputTypeInfo(0);
        auto shape = input_info.GetTensorTypeAndShapeInfo().GetShape();
        if (shape.size() == 4 && shape[2] > 0 && shape[3] > 0) {
            fixed_h_ = (int)shape[2];
            fixed_w_ = (int)shape[3];
        } else if (cfg_.weights_path.find("192") != std::string::npos) {
            fixed_h_ = 192;
            fixed_w_ = 320;
        } else if (cfg_.imgsz > 0) {
            fixed_h_ = fixed_w_ = cfg_.imgsz;
        } else {
            fixed_h_ = 192;
            fixed_w_ = 320;
        }
        is_int8_model_ = (cfg_.weights_path.find("int8") != std::string::npos);

        // Lấy tên input/output
        Ort::AllocatorWithDefaultOptions alloc;
        input_name_str_  = session_->GetInputNameAllocated(0, alloc).get();
        // YOLOPv2 ONNX có 6 output hoặc 5 output
        for (size_t i = 0; i < session_->GetOutputCount(); ++i)
            output_name_strs_.push_back(session_->GetOutputNameAllocated(i, alloc).get());

        // Pre-alloc input tensor buffer
        input_buf_.resize(1 * 3 * fixed_h_ * fixed_w_, 0.0f);

        // Warm-up
        _run_dummy();
        printf("[YOLOPv2 C++] Sẵn sàng! Kích thước infer: %dx%d (INT8 raw-scale: %s)\n",
               fixed_h_, fixed_w_, is_int8_model_ ? "CÓ [0..255]" : "KHÔNG [0..1]");
    }

    /**
     * Inference một frame BGR.
     * Trả về (ll_mask, da_mask, vehicles)
     * Được gọi từ inference thread, thread-safe với result
     */
    InferenceResult infer(const cv::Mat& bgr_orig, bool infer_lane = true) {
        InferenceResult res;
        auto t0 = std::chrono::high_resolution_clock::now();

        int H0 = bgr_orig.rows, W0 = bgr_orig.cols;

        // 1. letterbox
        float ratio, dw, dh;
        cv::Mat lb = letterbox(bgr_orig, fixed_h_, fixed_w_,
                               {114, 114, 114}, &ratio, &dw, &dh);

        // 2. BGR -> RGB, HWC -> CHW (0..1 chuẩn YOLOPv2 FP32)
        _bgr_to_chw_float(lb, input_buf_.data());

        // 3. OrtValue input
        std::array<int64_t, 4> shape_in = {1, 3, fixed_h_, fixed_w_};
        auto mem_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        Ort::Value input_tensor = Ort::Value::CreateTensor<float>(
            mem_info,
            input_buf_.data(), input_buf_.size(),
            shape_in.data(), shape_in.size()
        );

        // 4. Run session
        const char* inp_names[] = { input_name_str_.c_str() };
        std::vector<const char*> out_names;
        for (auto& n : output_name_strs_) out_names.push_back(n.c_str());

        auto outputs = session_->Run(Ort::RunOptions{nullptr},
                                     inp_names, &input_tensor, 1,
                                     out_names.data(), out_names.size());

        // 5. Parse detection heads
        std::vector<BoundingBox> raw_boxes;
        _parse_detection_heads(outputs, fixed_h_, fixed_w_, raw_boxes);

        // NMS
        auto keep = nms(raw_boxes, cfg_.iou_thres);

        // Scale về ảnh gốc
        for (int ki : keep) {
            auto& b = raw_boxes[ki];
            scale_coords(ratio, dw, dh, b, H0, W0);

            VehicleDetection vd;
            vd.box = b;
            int x1 = std::max(0, (int)b.x1);
            int y1 = std::max(0, (int)b.y1);
            int x2 = std::min(W0, (int)b.x2);
            int y2 = std::min(H0, (int)b.y2);
            if (x2 > x1 && y2 > y1) {
                cv::Mat crop = bgr_orig(cv::Rect(x1, y1, x2-x1, y2-y1)).clone();
                cv::resize(crop, vd.crop_bgr, {96, 76}, 0, 0, cv::INTER_AREA);
            }
            res.vehicles.push_back(std::move(vd));
        }

        // Lane mask từ ll_seg output (index 4 trong model 5-outputs)
        if (infer_lane && outputs.size() >= 5) {
            res.ll_mask = _extract_lane_mask(outputs[4], H0, W0, ratio, dw, dh);
        }
        // DA mask từ da_seg output (index 3 trong model 5-outputs)
        if (outputs.size() >= 4) {
            res.da_mask = _extract_da_mask(outputs[3], H0, W0, ratio, dw, dh);
        }

        auto t1 = std::chrono::high_resolution_clock::now();
        res.t_yolop_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();
        return res;
    }

    // Getter để TSR engine và render thread dùng
    int get_fixed_h() const { return fixed_h_; }
    int get_fixed_w() const { return fixed_w_; }
    Config cfg_;

private:
    Ort::Env     env_{ ORT_LOGGING_LEVEL_WARNING, "YOLOPv2" };
    std::unique_ptr<Ort::Session> session_;
    std::string  input_name_str_;
    std::vector<std::string> output_name_strs_;
    std::vector<float>       input_buf_;
    int fixed_h_ = 640, fixed_w_ = 640;
    bool is_int8_model_ = false;

    // BGR -> RGB/255 CHW float32, dùng pointer math (không alloc)
    // Model YOLOPv2 chuẩn hóa: pixel float [0.0f .. 1.0f]
    static void _bgr_to_chw_float(const cv::Mat& bgr, float* out) {
        int H = bgr.rows, W = bgr.cols;
        int plane = H * W;
        float* r_plane = out + 0 * plane; // R (channel 0)
        float* g_plane = out + 1 * plane; // G (channel 1)
        float* b_plane = out + 2 * plane; // B (channel 2)
        const float norm = 1.0f / 255.0f;

        cv::parallel_for_(cv::Range(0, H), [&](const cv::Range& rng) {
            for (int y = rng.start; y < rng.end; ++y) {
                const uint8_t* row = bgr.ptr<uint8_t>(y);
                int off = y * W;
                for (int x = 0; x < W; ++x) {
                    b_plane[off + x] = static_cast<float>(row[x * 3 + 0]) * norm;
                    g_plane[off + x] = static_cast<float>(row[x * 3 + 1]) * norm;
                    r_plane[off + x] = static_cast<float>(row[x * 3 + 2]) * norm;
                }
            }
        });
    }

    // Parse 3 detection heads (stride 8, 16, 32) -> raw boxes
    static void _parse_detection_heads(
        const std::vector<Ort::Value>& outputs,
        int infer_h, int infer_w,
        std::vector<BoundingBox>& boxes)
    {
        // Standard YOLOPv2 anchors (từ repo chuẩn yolopv2-opencv-onnxrun-cpp-py)
        static const float ANCHORS[3][3][2] = {
            {{12, 16}, {19, 36}, {40, 28}},     // stride 8
            {{36, 75}, {76, 55}, {72, 146}},    // stride 16
            {{142, 110}, {192, 243}, {459, 401}} // stride 32
        };
        static const int STRIDES[3] = {8, 16, 32};
        const int NC = 80; // COCO classes (3=car, 5=bus, 7=truck, etc)

        for (int hi = 0; hi < 3 && hi < (int)outputs.size(); ++hi) {
            auto shape = outputs[hi].GetTensorTypeAndShapeInfo().GetShape();
            if (shape.size() < 4) continue;

            int stride = STRIDES[hi];
            bool is_5d = (shape.size() == 5);
            int ny = (int)shape[shape.size()-2];
            int nx = (int)shape[shape.size()-1];
            int spatial_size = ny * nx;

            const float* data = outputs[hi].GetTensorData<float>();
            int NA = 3; // 3 anchors per level

            for (int a = 0; a < NA; ++a) {
                int ch_base = a * (NC + 5);
                for (int gy = 0; gy < ny; ++gy) {
                    for (int gx = 0; gx < nx; ++gx) {
                        int sp = gy * nx + gx;
                        float obj;
                        if (is_5d) {
                            int idx = (a * spatial_size + sp) * (NC + 5);
                            obj = _sigmoid(data[idx + 4]);
                        } else {
                            obj = _sigmoid(data[(ch_base + 4) * spatial_size + sp]);
                        }
                        if (obj < 0.25f) continue; // pre-filter low confidence

                        // class conf: tìm max class
                        float max_cls = -1e9f;
                        int best_cls = 0;
                        for (int c = 0; c < NC; ++c) {
                            float v;
                            if (is_5d) {
                                int idx = (a * spatial_size + sp) * (NC + 5);
                                v = data[idx + 5 + c];
                            } else {
                                v = data[(ch_base + 5 + c) * spatial_size + sp];
                            }
                            if (v > max_cls) {
                                max_cls = v;
                                best_cls = c;
                            }
                        }
                        // Lọc nghiêm ngặt: Chỉ chấp nhận các class phương tiện giao thông (xe hơi, xe buýt, xe tải, xe máy, người/xe đạp)
                        bool is_traffic_cls = (best_cls == 0 || best_cls == 1 || best_cls == 2 || 
                                               best_cls == 3 || best_cls == 5 || best_cls == 7);
                        if (!is_traffic_cls) continue;

                        float conf = obj * _sigmoid(max_cls);
                        if (conf < 0.38f) continue; // Loại bỏ các phát hiện yếu/nhiễu

                        // Decode box (xywh -> xyxy)
                        float bx_raw, by_raw, bw_raw, bh_raw;
                        if (is_5d) {
                            int idx = (a * spatial_size + sp) * (NC + 5);
                            bx_raw = data[idx + 0];
                            by_raw = data[idx + 1];
                            bw_raw = data[idx + 2];
                            bh_raw = data[idx + 3];
                        } else {
                            bx_raw = data[(ch_base + 0) * spatial_size + sp];
                            by_raw = data[(ch_base + 1) * spatial_size + sp];
                            bw_raw = data[(ch_base + 2) * spatial_size + sp];
                            bh_raw = data[(ch_base + 3) * spatial_size + sp];
                        }

                        float bx = (_sigmoid(bx_raw) * 2.0f - 0.5f + gx) * stride;
                        float by = (_sigmoid(by_raw) * 2.0f - 0.5f + gy) * stride;
                        float bw = std::pow(_sigmoid(bw_raw) * 2.0f, 2) * ANCHORS[hi][a][0];
                        float bh = std::pow(_sigmoid(bh_raw) * 2.0f, 2) * ANCHORS[hi][a][1];

                        // Lọc nhiễu kích thước và tỷ lệ dị dạng
                        if (bw < 10.0f || bh < 10.0f) continue;
                        float aspect = bw / bh;
                        if (aspect < 0.30f || aspect > 4.0f) continue;

                        BoundingBox box;
                        box.x1   = bx - bw * 0.5f;
                        box.y1   = by - bh * 0.5f;
                        box.x2   = bx + bw * 0.5f;
                        box.y2   = by + bh * 0.5f;
                        box.conf = conf;
                        box.cls  = best_cls;
                        boxes.push_back(box);
                    }
                }
            }
        }
    }

    // Trích xuất lane mask từ ll_seg tensor -> binary Mat uint8 (bỏ letterbox padding)
    static cv::Mat _extract_lane_mask(const Ort::Value& ll_seg, int dst_h, int dst_w,
                                      float ratio, float dw, float dh) {
        auto shape = ll_seg.GetTensorTypeAndShapeInfo().GetShape();
        if (shape.size() < 3) return {};

        int sh = (int)shape[shape.size()-2];
        int sw = (int)shape[shape.size()-1];
        const float* data = ll_seg.GetTensorData<float>();

        bool two_ch = (shape.size() == 4 && shape[1] == 2);
        int stride = sh * sw;

        cv::Mat mask(sh, sw, CV_8UC1);
        for (int y = 0; y < sh; ++y) {
            uint8_t* row = mask.ptr<uint8_t>(y);
            for (int x = 0; x < sw; ++x) {
                float score;
                if (two_ch) {
                    score = data[stride + y * sw + x] - data[y * sw + x];
                    row[x] = (score > 0.0f) ? 255 : 0;
                } else {
                    score = data[y * sw + x];
                    row[x] = (score > 0.35f) ? 255 : 0;
                }
            }
        }

        // Un-letterbox: cắt bỏ viền padding trước khi resize về ảnh gốc
        int crop_x = std::max(0, (int)std::round(dw));
        int crop_y = std::max(0, (int)std::round(dh));
        int crop_w = std::min(sw - crop_x, (int)std::round(dst_w * ratio));
        int crop_h = std::min(sh - crop_y, (int)std::round(dst_h * ratio));
        if (crop_w > 0 && crop_h > 0) {
            cv::Mat cropped = mask(cv::Rect(crop_x, crop_y, crop_w, crop_h));
            cv::Mat out;
            cv::resize(cropped, out, {dst_w, dst_h}, 0, 0, cv::INTER_NEAREST);
            return out;
        }

        if (sh != dst_h || sw != dst_w)
            cv::resize(mask, mask, {dst_w, dst_h}, 0, 0, cv::INTER_NEAREST);

        return mask;
    }

    // Trích xuất drivable area mask
    static cv::Mat _extract_da_mask(const Ort::Value& da_seg, int dst_h, int dst_w,
                                    float ratio, float dw, float dh) {
        auto shape = da_seg.GetTensorTypeAndShapeInfo().GetShape();
        if (shape.size() < 3) return {};

        int sh = (int)shape[shape.size()-2];
        int sw = (int)shape[shape.size()-1];
        const float* data = da_seg.GetTensorData<float>();

        bool two_ch = (shape.size() == 4 && shape[1] == 2);
        int stride = sh * sw;

        cv::Mat mask(sh, sw, CV_8UC1);
        for (int y = 0; y < sh; ++y) {
            uint8_t* row = mask.ptr<uint8_t>(y);
            for (int x = 0; x < sw; ++x) {
                float score;
                if (two_ch) {
                    score = data[stride + y * sw + x] - data[y * sw + x];
                    row[x] = (score > 0.0f) ? 255 : 0;
                } else {
                    score = data[y * sw + x];
                    row[x] = (score > 0.5f) ? 255 : 0;
                }
            }
        }

        int crop_x = std::max(0, (int)std::round(dw));
        int crop_y = std::max(0, (int)std::round(dh));
        int crop_w = std::min(sw - crop_x, (int)std::round(dst_w * ratio));
        int crop_h = std::min(sh - crop_y, (int)std::round(dst_h * ratio));
        if (crop_w > 0 && crop_h > 0) {
            cv::Mat cropped = mask(cv::Rect(crop_x, crop_y, crop_w, crop_h));
            cv::Mat out;
            cv::resize(cropped, out, {dst_w, dst_h}, 0, 0, cv::INTER_NEAREST);
            return out;
        }

        if (sh != dst_h || sw != dst_w)
            cv::resize(mask, mask, {dst_w, dst_h}, 0, 0, cv::INTER_NEAREST);

        return mask;
    }

    static inline float _sigmoid(float x) {
        return 1.0f / (1.0f + std::exp(-x));
    }

    void _run_dummy() {
        std::fill(input_buf_.begin(), input_buf_.end(), 0.0f);
        std::array<int64_t, 4> shape = {1, 3, fixed_h_, fixed_w_};
        auto mem = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
        Ort::Value inp = Ort::Value::CreateTensor<float>(
            mem, input_buf_.data(), input_buf_.size(), shape.data(), shape.size());
        const char* inp_names[] = { input_name_str_.c_str() };
        std::vector<const char*> out_names;
        for (auto& n : output_name_strs_) out_names.push_back(n.c_str());
        try {
            session_->Run(Ort::RunOptions{nullptr}, inp_names, &inp, 1,
                          out_names.data(), out_names.size());
        } catch (...) {}
    }
};
