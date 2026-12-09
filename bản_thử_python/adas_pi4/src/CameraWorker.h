#ifndef CAMERAWORKER_H
#define CAMERAWORKER_H

#include <QThread>
#include <QString>
#include <QMetaObject>
#include <opencv2/opencv.hpp>
#include <vector>
#include <string>
#include <sstream>
#include <iomanip>
#include <cmath>
#include <random>
#include <algorithm>
#include <deque>
#include <mutex>
#include <atomic>
#include <future>
#include <memory>
#include <thread>
#include <queue>
#include <condition_variable>
#include <unistd.h>
#include <fcntl.h>
#include <sched.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include "AdasController.h"
#include "FrameProvider.h"
#include "MjpegServer.hpp"
#include "yolopv2_engine.hpp"
#include "horizon_detector.hpp"
#include "fast_vehicle_detector.hpp"

// =========================================================================
// THREAD AFFINITY HELPERS (pin thread vào core cụ thể trên RPi4)
// =========================================================================
inline void adas_pin_to_cores(const std::vector<int>& cores) {
#if defined(__arm__) || defined(__aarch64__)
    cpu_set_t cpuset;
    CPU_ZERO(&cpuset);
    for (int c : cores) CPU_SET(c, &cpuset);
    pthread_setaffinity_np(pthread_self(), sizeof(cpu_set_t), &cpuset);
#else
    // Tren laptop x86: Khong ep cung vao core 0-3 de tan dung toi da suc manh CPU da nhan
    (void)cores;
#endif
}

inline void adas_pin_to_core(int core) {
    adas_pin_to_cores({core});
}

struct DetectedVehicle {
    cv::Rect box;
    float conf = 0.0f;
    int cls = 0;
    double dist = -1.0;
    bool isLead = false;
    int trackId = 0;
    std::string lanePos = "IN_LANE"; // "IN_LANE", "RIGHT_LANE", "LEFT_LANE", "CUT_IN"
    double ttc = -1.0;
    double vRel = 0.0;
    bool isCutIn = false;
    std::vector<cv::Point> trail;
};

// =========================================================================
// THUẬT TOÁN BỘ THEO VẾT PHƯƠNG TIỆN (VEHICLE MULTI-OBJECT TRACKER - SORT / KALMAN)
// =========================================================================
class SingleVehicleTrackerCpp {
public:
    inline static int s_counter = 0;
    int track_id;
    cv::Rect2f bbox;
    float conf;
    int hits = 1;
    int time_since_update = 0;
    cv::KalmanFilter kf;

    double dist_m = 0.0;
    double smooth_dist_m = -1.0;
    double v_rel_mps = 0.0;
    double ttc = -1.0;
    std::vector<std::pair<double, double>> dist_hist; // [(timestamp, smooth_dist)]

    std::string raw_lane_pos = "UNKNOWN";
    std::string confirmed_lane_pos = "UNKNOWN";
    std::vector<std::string> lane_history;
    double lateral_velocity_px = 0.0;
    bool is_cut_in = false;
    int cut_cnt = 0;
    float lead_prob = 0.0f; // Openpilot-derived Asymmetric Lead Probability
    std::vector<cv::Point> trail;

    SingleVehicleTrackerCpp(const cv::Rect2f& box, float c)
        : track_id(++s_counter)
        , bbox(box)
        , conf(c)
        , kf(8, 4)
    {
        kf.transitionMatrix = cv::Mat::eye(8, 8, CV_32F);
        for (int i = 0; i < 4; ++i) kf.transitionMatrix.at<float>(i, i + 4) = 1.0f;

        kf.measurementMatrix = cv::Mat::zeros(4, 8, CV_32F);
        for (int i = 0; i < 4; ++i) kf.measurementMatrix.at<float>(i, i) = 1.0f;

        cv::setIdentity(kf.processNoiseCov, cv::Scalar::all(1e-2));
        for (int i = 4; i < 8; ++i) kf.processNoiseCov.at<float>(i, i) = 5e-2f;

        cv::setIdentity(kf.measurementNoiseCov, cv::Scalar::all(1e-1));
        cv::setIdentity(kf.errorCovPost, cv::Scalar::all(0.1));

        kf.statePost = (cv::Mat_<float>(8, 1) << box.x, box.y, box.x + box.width, box.y + box.height, 0, 0, 0, 0);
        kf.statePre = kf.statePost.clone();
        kf.errorCovPre = kf.errorCovPost.clone();
    }

    cv::Rect2f predict(double dt = 0.033) {
        cv::Mat pred = kf.predict();
        time_since_update++;
        float x1 = pred.at<float>(0, 0);
        float y1 = pred.at<float>(1, 0);
        float x2 = pred.at<float>(2, 0);
        float y2 = pred.at<float>(3, 0);
        bbox = cv::Rect2f(x1, y1, std::max(2.0f, x2 - x1), std::max(2.0f, y2 - y1));

        // Ngoại suy cự ly trong giai đoạn Coasting dựa trên vận tốc tương đối
        if (smooth_dist_m > 0 && std::abs(v_rel_mps) > 0.05 && time_since_update <= 10) {
            smooth_dist_m = std::max(1.5, smooth_dist_m - v_rel_mps * dt);
        }
        return bbox;
    }

    void update(const cv::Rect2f& det_box, float c, const std::string& raw_lane, double gap, double dist, double now_time) {
        time_since_update = 0;
        hits++;
        conf = c;

        cv::Mat meas = (cv::Mat_<float>(4, 1) << det_box.x, det_box.y, det_box.x + det_box.width, det_box.y + det_box.height);
        cv::Mat corr = kf.correct(meas);
        float x1 = corr.at<float>(0, 0);
        float y1 = corr.at<float>(1, 0);
        float x2 = corr.at<float>(2, 0);
        float y2 = corr.at<float>(3, 0);
        float new_w = std::max(2.0f, x2 - x1);
        float new_h = std::max(2.0f, y2 - y1);

        // Làm mượt Bounding Box EMA alpha = 0.70 để triệt tiêu rung giật pixel
        if (hits <= 2) {
            bbox = cv::Rect2f(x1, y1, new_w, new_h);
        } else {
            bbox = cv::Rect2f(
                0.70f * x1 + 0.30f * bbox.x,
                0.70f * y1 + 0.30f * bbox.y,
                0.70f * new_w + 0.30f * bbox.width,
                0.70f * new_h + 0.30f * bbox.height
            );
        }

        // 1. Cự ly từ bbox ĐÃ LỌC, chặn outlier [0.75 .. 1.30], làm mượt EMA alpha = 0.80
        dist_m = dist;
        if (smooth_dist_m < 0) {
            smooth_dist_m = dist;
        } else {
            double d = std::min(std::max(dist, smooth_dist_m * 0.75), smooth_dist_m * 1.30);
            smooth_dist_m = 0.20 * d + 0.80 * smooth_dist_m;
        }

        // 2. Hồi quy tuyến tính tính relative velocity (v_rel) và TTC
        if (dist_hist.empty() || now_time > dist_hist.back().first) {
            dist_hist.push_back({now_time, smooth_dist_m});
            while (!dist_hist.empty() && now_time - dist_hist.front().first > 1.5) {
                dist_hist.erase(dist_hist.begin());
            }
            if (dist_hist.size() >= 4 && dist_hist.back().first - dist_hist.front().first >= 0.5) {
                double t0 = dist_hist.front().first;
                double sum_t = 0, sum_d = 0, sum_tt = 0, sum_td = 0;
                int N = static_cast<int>(dist_hist.size());
                for (const auto& p : dist_hist) {
                    double dt = p.first - t0;
                    sum_t += dt;
                    sum_d += p.second;
                    sum_tt += dt * dt;
                    sum_td += dt * p.second;
                }
                double denom = N * sum_tt - sum_t * sum_t;
                if (std::abs(denom) > 1e-5) {
                    double slope = (N * sum_td - sum_t * sum_d) / denom; // m/s, negative = closing in
                    v_rel_mps = 0.5 * (-slope) + 0.5 * v_rel_mps;
                    if (v_rel_mps > 1.0 && smooth_dist_m < 90.0) {
                        ttc = smooth_dist_m / v_rel_mps;
                    } else {
                        ttc = -1.0;
                    }
                }
            }
        }

        // 3. Hysteresis bộ nhớ trạng thái làn & phát hiện hành vi tạt đầu (Cut-in Detection chuẩn hóa)
        raw_lane_pos = raw_lane;
        lane_history.push_back(raw_lane);
        if (lane_history.size() > 10) lane_history.erase(lane_history.begin());

        int in_lane_cnt = 0, right_cnt = 0, left_cnt = 0;
        for (const auto& s : lane_history) {
            if (s == "IN_LANE") in_lane_cnt++;
            else if (s == "RIGHT_LANE") right_cnt++;
            else if (s == "LEFT_LANE") left_cnt++;
        }

        lateral_velocity_px = (corr.at<float>(4, 0) + corr.at<float>(6, 0)) / 2.0f;
        float bw = std::max(1.0f, bbox.width);
        float vx_norm = lateral_velocity_px / bw;
        bool toward = ((raw_lane == "RIGHT_LANE" && vx_norm < -0.02f) ||
                       (raw_lane == "LEFT_LANE" && vx_norm > 0.02f));
        if (toward && gap <= 0.6) {
            cut_cnt++;
        } else {
            cut_cnt = 0;
        }
        is_cut_in = (cut_cnt >= 3);

        if (confirmed_lane_pos == "UNKNOWN" || lane_history.size() < 3) {
            confirmed_lane_pos = raw_lane;
        } else if (confirmed_lane_pos == "IN_LANE") {
            if (right_cnt >= 4) confirmed_lane_pos = "RIGHT_LANE";
            else if (left_cnt >= 4) confirmed_lane_pos = "LEFT_LANE";
        } else {
            if (in_lane_cnt >= 3 || (is_cut_in && in_lane_cnt >= 1)) confirmed_lane_pos = "IN_LANE";
            else if (right_cnt > left_cnt) confirmed_lane_pos = "RIGHT_LANE";
            else if (left_cnt > right_cnt) confirmed_lane_pos = "LEFT_LANE";
        }

        // 3.1. Openpilot Asymmetric Lead Probability Filter
        float target_lead_prob = (confirmed_lane_pos == "IN_LANE" || is_cut_in) ? 1.0f : 0.0f;
        if (target_lead_prob > lead_prob) {
            lead_prob = target_lead_prob; // Bắt nhanh xe cùng làn (Fast Acquisition)
        } else {
            lead_prob = 0.85f * lead_prob + 0.15f * target_lead_prob; // Giảm từ từ tránh chớp tắt khi dao động
        }

        // 4. Motion trail
        int cx = static_cast<int>(bbox.x + bbox.width / 2.0f);
        int cy = static_cast<int>(bbox.y + bbox.height);
        trail.push_back(cv::Point(cx, cy));
        if (trail.size() > 25) trail.erase(trail.begin());
    }
};

class MultiVehicleTrackerCpp {
public:
    int max_age = 45;
    int min_hits = 1;
    int max_coast = 35;
    float iou_threshold = 0.25f;
    std::vector<SingleVehicleTrackerCpp> trackers;

    void reset() {
        trackers.clear();
    }

    static float bbox_iou(const cv::Rect2f& b1, const cv::Rect2f& b2) {
        float x1 = std::max(b1.x, b2.x);
        float y1 = std::max(b1.y, b2.y);
        float x2 = std::min(b1.x + b1.width, b2.x + b2.width);
        float y2 = std::min(b1.y + b1.height, b2.y + b2.height);
        float inter = std::max(0.0f, x2 - x1) * std::max(0.0f, y2 - y1);
        float area1 = b1.width * b1.height;
        float area2 = b2.width * b2.height;
        float u = area1 + area2 - inter;
        return (u > 0.0f) ? (inter / u) : 0.0f;
    }

    static float affinity(const cv::Rect2f& trk, const cv::Rect2f& det) {
        float iou = bbox_iou(trk, det);
        float tcx = trk.x + trk.width / 2.0f;
        float tcy = trk.y + trk.height / 2.0f;
        float dcx = det.x + det.width / 2.0f;
        float dcy = det.y + det.height / 2.0f;
        float sz = std::max({trk.width, trk.height, det.width, det.height, 8.0f});
        float dist = std::hypot(tcx - dcx, tcy - dcy);
        float prox = std::max(0.0f, 1.0f - dist / sz);
        return std::max(iou, 0.5f * prox);
    }

    std::vector<SingleVehicleTrackerCpp*> update(
        const std::vector<VehicleDetection>& detections,
        std::function<std::pair<std::string, double>(const cv::Rect2f&)> classify_fn,
        std::function<double(const cv::Rect2f&)> dist_fn,
        int H, int W, double now_time)
    {
        for (auto& t : trackers) t.predict();

        int N = static_cast<int>(trackers.size());
        int M = static_cast<int>(detections.size());
        std::vector<bool> matched_trks(N, false);
        std::vector<bool> matched_dets(M, false);

        if (N > 0 && M > 0) {
            std::vector<std::tuple<float, int, int>> pairs;
            pairs.reserve(N * M);
            for (int i = 0; i < N; ++i) {
                for (int j = 0; j < M; ++j) {
                    cv::Rect2f det_box(detections[j].box.x1, detections[j].box.y1,
                                       detections[j].box.x2 - detections[j].box.x1,
                                       detections[j].box.y2 - detections[j].box.y1);
                    float aff = affinity(trackers[i].bbox, det_box);
                    if (aff >= iou_threshold) {
                        pairs.push_back({aff, i, j});
                    }
                }
            }
            std::sort(pairs.begin(), pairs.end(), [](const auto& a, const auto& b) {
                return std::get<0>(a) > std::get<0>(b);
            });
            for (const auto& item : pairs) {
                int i = std::get<1>(item);
                int j = std::get<2>(item);
                if (!matched_trks[i] && !matched_dets[j]) {
                    matched_trks[i] = true;
                    matched_dets[j] = true;
                    cv::Rect2f det_box(detections[j].box.x1, detections[j].box.y1,
                                       detections[j].box.x2 - detections[j].box.x1,
                                       detections[j].box.y2 - detections[j].box.y1);
                    auto lane_info = classify_fn(det_box);
                    trackers[i].update(det_box, detections[j].box.conf, lane_info.first, lane_info.second, dist_fn(det_box), now_time);
                }
            }
        }

        for (int j = 0; j < M; ++j) {
            if (!matched_dets[j]) {
                cv::Rect2f det_box(detections[j].box.x1, detections[j].box.y1,
                                   detections[j].box.x2 - detections[j].box.x1,
                                   detections[j].box.y2 - detections[j].box.y1);
                SingleVehicleTrackerCpp trk(det_box, detections[j].box.conf);
                auto lane_info = classify_fn(det_box);
                trk.update(det_box, detections[j].box.conf, lane_info.first, lane_info.second, dist_fn(det_box), now_time);
                trackers.push_back(std::move(trk));
            }
        }

        std::vector<SingleVehicleTrackerCpp> alive;
        for (auto& t : trackers) {
            if (t.time_since_update > max_age) continue;
            if (t.bbox.x + t.bbox.width <= 0 || t.bbox.y + t.bbox.height <= 0 ||
                t.bbox.x >= W || t.bbox.y >= H || t.bbox.width < 3 || t.bbox.height < 3) continue;
            alive.push_back(std::move(t));
        }
        trackers = std::move(alive);

        std::vector<SingleVehicleTrackerCpp*> res;
        for (auto& t : trackers) {
            if (t.hits >= min_hits && t.time_since_update <= max_coast) {
                res.push_back(&t);
            }
        }
        return res;
    }
};

// =========================================================================
// THUẬT TOÁN CẢNH BÁO LỆCH LÀN (LANE DEPARTURE WARNING - LDW RANSAC & CORRIDOR)
// =========================================================================
struct LaneLineFit {
    double a = 0.0; // x = a * y + b
    double b = 0.0;
    double xb = 0.0; // x at y_bottom
    int count = 0;
};

class LaneProcessorCpp {
public:
    double standard_lane_width_m = 3.5;
    double car_width_m = 1.85;
    double car_half_width_m = 0.925;
    double warning_threshold_m = 0.92;
    double drift_threshold_m = 0.70;
    double depart_margin_m = 0.05;
    double camera_height_m = 1.35;
    double alpha = 0.25;

    double tlc_warn_s = 0.5;
    double tlc_margin_m = 0.30;
    double debounce_up_s = 0.25;
    double debounce_down_s = 0.20;

    double smooth_horizon = -1.0;
    double smooth_vp_x = -1.0;
    bool has_left = false;
    bool has_right = false;
    LaneLineFit smooth_left;
    LaneLineFit smooth_right;
    double smooth_offset_m = 0.0;
    int lost_frames = 0;

    // TLC & Rate
    double prev_off_t = -1.0;
    double prev_off_m = 0.0;
    double offset_rate_mps = 0.0;

    // Debounce state
    int conf_level = 0;
    std::string conf_status = "NORMAL";
    std::string conf_text = "GIU LAN TOT";
    int pending_up = 0;
    int pending_down = 0;
    int cand_level = -1;
    double cand_t = 0.0;
    std::vector<std::pair<double, double>> last_lines_ab;

    void reset() {
        smooth_horizon = -1.0;
        smooth_vp_x = -1.0;
        has_left = false;
        has_right = false;
        last_lines_ab.clear();
        smooth_offset_m = 0.0;
        lost_frames = 0;
        prev_off_t = -1.0;
        prev_off_m = 0.0;
        offset_rate_mps = 0.0;
        conf_level = 0;
        conf_status = "NORMAL";
        conf_text = "GIU LAN TOT";
        pending_up = 0;
        pending_down = 0;
        cand_level = -1;
        cand_t = 0.0;
    }

    void process(const cv::Mat& lane_mask, int H, int W,
                 double& out_offset_m, int& out_alert_level,
                 std::string& out_status, std::string& out_text,
                 std::vector<cv::Point>& out_poly,
                 std::vector<cv::Point>& out_left_line,
                 std::vector<cv::Point>& out_right_line,
                 double& out_y_horizon, double& out_y_bottom,
                 double now_time = -1.0)
    {
        double center_x = W * 0.5;
        double y_h = (out_y_horizon > 0) ? out_y_horizon : ((smooth_horizon > 0) ? smooth_horizon : (0.50 * H));
        double y_bottom = 0.85 * H; // Cắt bỏ 15% nắp ca-pô/taplo ở đáy ảnh

        double dy = std::max(y_bottom - y_h, 0.10 * H);
        double expected_w = standard_lane_width_m * dy / camera_height_m;

        std::vector<cv::Point2f> pts;
        if (!lane_mask.empty()) {
            int y0 = static_cast<int>(std::min(y_h + 0.06 * H, y_bottom - 30));
            int y1 = static_cast<int>(y_bottom);
            for (int y = y0; y < y1; y += 4) {
                const uchar* row = lane_mask.ptr<uchar>(y);
                int run_start = -1;
                for (int x = 10; x < W - 10; ++x) {
                    if (row[x] > 0) {
                        if (run_start < 0) run_start = x;
                    } else if (run_start >= 0) {
                        int run_len = x - run_start;
                        if (run_len < W * 0.08) {
                            pts.push_back(cv::Point2f((run_start + x - 1) / 2.0f, static_cast<float>(y)));
                        }
                        run_start = -1;
                    }
                }
            }
        }

        std::vector<LaneLineFit> detected_lines;
        if (pts.size() >= 12) {
            std::mt19937 rng(12345);
            std::vector<cv::Point2f> rem_pts = pts;
            for (int line_idx = 0; line_idx < 6 && rem_pts.size() >= 10; ++line_idx) {
                int best_cnt = 0;
                double best_a = 0, best_b = 0;
                std::vector<int> best_inliers;
                int n_pts = static_cast<int>(rem_pts.size());
                int iters = std::min(80, n_pts * (n_pts - 1) / 2);

                for (int it = 0; it < iters; ++it) {
                    int i1 = rng() % n_pts;
                    int i2 = rng() % n_pts;
                    if (i1 == i2) continue;
                    float y_diff = rem_pts[i2].y - rem_pts[i1].y;
                    if (std::abs(y_diff) < 15.0f) continue;
                    double a = (rem_pts[i2].x - rem_pts[i1].x) / y_diff;
                    if (std::abs(a) < 0.15 || std::abs(a) > 8.0) continue;
                    double b = rem_pts[i1].x - a * rem_pts[i1].y;

                    std::vector<int> inl;
                    for (int k = 0; k < n_pts; ++k) {
                        double dist = std::abs(rem_pts[k].x - (a * rem_pts[k].y + b));
                        if (dist < 6.0) inl.push_back(k);
                    }
                    if (static_cast<int>(inl.size()) > best_cnt) {
                        best_cnt = static_cast<int>(inl.size());
                        best_a = a;
                        best_b = b;
                        best_inliers = inl;
                    }
                }

                if (best_cnt >= 10) {
                    LaneLineFit lf;
                    lf.a = best_a;
                    lf.b = best_b;
                    lf.xb = best_a * y_bottom + best_b;
                    lf.count = best_cnt;
                    detected_lines.push_back(lf);

                    std::vector<bool> isInlier(n_pts, false);
                    for (int idx : best_inliers) isInlier[idx] = true;
                    std::vector<cv::Point2f> next_rem;
                    for (int k = 0; k < n_pts; ++k) {
                        if (!isInlier[k]) next_rem.push_back(rem_pts[k]);
                    }
                    rem_pts = std::move(next_rem);
                } else {
                    break;
                }
            }
        }

        last_lines_ab.clear();
        for (const auto& lf : detected_lines) {
            last_lines_ab.push_back({lf.a, lf.b});
        }

        if (detected_lines.size() >= 2) {
            std::vector<double> v_ys, v_xs;
            for (size_t i = 0; i < detected_lines.size(); ++i) {
                for (size_t j = i + 1; j < detected_lines.size(); ++j) {
                    double da = detected_lines[i].a - detected_lines[j].a;
                    if (std::abs(da) < 0.30) continue;
                    double vy = (detected_lines[j].b - detected_lines[i].b) / da;
                    if (vy >= 0.20 * H && vy <= 0.80 * H) {
                        v_ys.push_back(vy);
                        v_xs.push_back(detected_lines[i].a * vy + detected_lines[i].b);
                    }
                }
            }
            if (!v_ys.empty()) {
                std::sort(v_ys.begin(), v_ys.end());
                std::sort(v_xs.begin(), v_xs.end());
                double median_y = v_ys[v_ys.size() / 2];
                double median_x = v_xs[v_xs.size() / 2];
                if (smooth_horizon < 0) {
                    smooth_horizon = median_y;
                    smooth_vp_x = median_x;
                } else if (std::abs(median_y - smooth_horizon) < 0.15 * H) {
                    smooth_horizon = 0.08 * median_y + 0.92 * smooth_horizon;
                    smooth_vp_x = 0.08 * median_x + 0.92 * smooth_vp_x;
                }
                y_h = smooth_horizon;
                dy = std::max(y_bottom - y_h, 0.10 * H);
                expected_w = standard_lane_width_m * dy / camera_height_m;
            }
        }

        double vp_x = (smooth_vp_x > 0) ? smooth_vp_x : center_x;

        LaneLineFit best_left, best_right;
        bool found_left = false, found_right = false;
        double max_left_x = -1e9;
        double min_right_x = 1e9;

        // Vạch trái: L.xb <= center_x && L.a < 0.15; Vạch phải: L.xb > center_x && L.a > -0.15
        for (const auto& L : detected_lines) {
            if (L.xb <= center_x && L.a < 0.15 && L.xb > max_left_x) {
                max_left_x = L.xb;
                best_left = L;
                found_left = true;
            } else if (L.xb > center_x && L.a > -0.15 && L.xb < min_right_x) {
                min_right_x = L.xb;
                best_right = L;
                found_right = true;
            }
        }

        std::string mode = "NONE";
        if (found_left && found_right) {
            double w = best_right.xb - best_left.xb;
            double ratio = w / expected_w;
            if (ratio >= 0.65 && ratio <= 1.45) {
                mode = "BOTH";
            } else {
                if ((center_x - best_left.xb) <= (best_right.xb - center_x)) {
                    mode = "NEAREST_LEFT";
                    best_right.xb = best_left.xb + expected_w;
                    best_right.a = (best_right.xb - vp_x) / std::max(1.0, y_bottom - y_h);
                    best_right.b = best_right.xb - best_right.a * y_bottom;
                } else {
                    mode = "NEAREST_RIGHT";
                    best_left.xb = best_right.xb - expected_w;
                    best_left.a = (best_left.xb - vp_x) / std::max(1.0, y_bottom - y_h);
                    best_left.b = best_left.xb - best_left.a * y_bottom;
                }
            }
        } else if (found_left) {
            mode = "LEFT_ONLY";
            best_right.xb = best_left.xb + expected_w;
            best_right.a = (best_right.xb - vp_x) / std::max(1.0, y_bottom - y_h);
            best_right.b = best_right.xb - best_right.a * y_bottom;
            found_right = true;
        } else if (found_right) {
            mode = "RIGHT_ONLY";
            best_left.xb = best_right.xb - expected_w;
            best_left.a = (best_left.xb - vp_x) / std::max(1.0, y_bottom - y_h);
            best_left.b = best_left.xb - best_left.a * y_bottom;
            found_left = true;
        }

        if (mode != "NONE") {
            lost_frames = 0;
            if (!has_left) smooth_left = best_left;
            else {
                smooth_left.xb = alpha * best_left.xb + (1 - alpha) * smooth_left.xb;
                smooth_left.a = alpha * best_left.a + (1 - alpha) * smooth_left.a;
            }
            if (!has_right) smooth_right = best_right;
            else {
                smooth_right.xb = alpha * best_right.xb + (1 - alpha) * smooth_right.xb;
                smooth_right.a = alpha * best_right.a + (1 - alpha) * smooth_right.a;
            }
            has_left = true;
            has_right = true;
        } else {
            lost_frames++;
            if (!has_left || lost_frames > 15) {
                double half = expected_w / 2.0;
                smooth_left.xb = center_x - half;
                smooth_left.a = (smooth_left.xb - vp_x) / std::max(1.0, y_bottom - y_h);
                smooth_right.xb = center_x + half;
                smooth_right.a = (smooth_right.xb - vp_x) / std::max(1.0, y_bottom - y_h);
                has_left = false;
                has_right = false;
            }
        }

        smooth_left.b = smooth_left.xb - smooth_left.a * y_bottom;
        smooth_right.b = smooth_right.xb - smooth_right.a * y_bottom;

        double measured_w = std::max(20.0, smooth_right.xb - smooth_left.xb);
        double m_per_px = standard_lane_width_m / measured_w;
        double lane_center_bot = (smooth_left.xb + smooth_right.xb) / 2.0;
        double raw_offset_m = (center_x - lane_center_bot) * m_per_px;

        smooth_offset_m = alpha * raw_offset_m + (1.0 - alpha) * smooth_offset_m;
        out_offset_m = smooth_offset_m;

        double dist_left_m = (center_x - smooth_left.xb) * m_per_px;
        double dist_right_m = (smooth_right.xb - center_x) * m_per_px;
        double wheel_margin_left = dist_left_m - car_half_width_m;
        double wheel_margin_right = dist_right_m - car_half_width_m;

        // TLC (Time-to-line-crossing) & Vận tốc dịch ngang
        double tlc = -1.0;
        std::string tlc_side = "";
        if (mode != "NONE") {
            if (now_time > 0.0 && prev_off_t > 0.0) {
                double dt = now_time - prev_off_t;
                if (dt > 0.02 && dt < 1.0) {
                    double rate = std::min(3.0, std::max(-3.0, (out_offset_m - prev_off_m) / dt));
                    offset_rate_mps = 0.3 * rate + 0.7 * offset_rate_mps;
                }
            }
            if (now_time > 0.0) prev_off_t = now_time;
            prev_off_m = out_offset_m;

            if (offset_rate_mps > 0.05) {
                tlc = std::max(0.0, wheel_margin_right) / offset_rate_mps;
                tlc_side = "RIGHT";
            } else if (offset_rate_mps < -0.05) {
                tlc = std::max(0.0, wheel_margin_left) / (-offset_rate_mps);
                tlc_side = "LEFT";
            }
        } else {
            prev_off_t = -1.0;
            offset_rate_mps = 0.0;
        }

        int raw_level = 0;
        std::string raw_status = "NORMAL";
        std::string raw_text = "GIU LAN TOT";

        if (!has_left && !has_right) {
            raw_status = "NO_LANE";
            raw_text = "KHONG THAY VACH LAN";
            raw_level = 0;
        } else {
            bool is_excessive_left = (out_offset_m < -warning_threshold_m) || (wheel_margin_left <= depart_margin_m);
            bool is_excessive_right = (out_offset_m > warning_threshold_m) || (wheel_margin_right <= depart_margin_m);
            bool pred_left = (tlc_side == "LEFT" && tlc >= 0.0 && tlc < tlc_warn_s && wheel_margin_left < tlc_margin_m);
            bool pred_right = (tlc_side == "RIGHT" && tlc >= 0.0 && tlc < tlc_warn_s && wheel_margin_right < tlc_margin_m);

            if (is_excessive_left) {
                raw_status = "DEPARTURE_LEFT";
                raw_text = "◄ LECH LAN TRAI!";
                raw_level = 2;
            } else if (is_excessive_right) {
                raw_status = "DEPARTURE_RIGHT";
                raw_text = "LECH LAN PHAI ►!";
                raw_level = 2;
            } else if (pred_left) {
                raw_status = "DEPARTURE_LEFT";
                raw_text = "◄ SAP LAN VACH TRAI!";
                raw_level = 2;
            } else if (pred_right) {
                raw_status = "DEPARTURE_RIGHT";
                raw_text = "SAP LAN VACH PHAI ►!";
                raw_level = 2;
            } else if (std::abs(out_offset_m) >= drift_threshold_m) {
                if (out_offset_m < 0) {
                    raw_status = "DRIFT_LEFT";
                    raw_text = "Bam mep trai";
                } else {
                    raw_status = "DRIFT_RIGHT";
                    raw_text = "Bam mep phai";
                }
                raw_level = 1;
            }
        }

        // Debounce theo thời gian (nếu có now_time) hoặc frame-count
        if (now_time > 0.0) {
            if (raw_level == conf_level) {
                cand_level = -1;
                conf_status = raw_status;
                conf_text = raw_text;
            } else {
                if (cand_level != raw_level) {
                    cand_level = raw_level;
                    cand_t = now_time;
                }
                double need = (raw_level > conf_level) ? debounce_up_s : debounce_down_s;
                if (now_time - cand_t >= need) {
                    conf_level = raw_level;
                    conf_status = raw_status;
                    conf_text = raw_text;
                    cand_level = -1;
                }
            }
        } else {
            if (raw_level > conf_level) {
                pending_up++;
                if (pending_up >= 4) {
                    conf_level = raw_level;
                    conf_status = raw_status;
                    conf_text = raw_text;
                    pending_up = 0;
                    pending_down = 0;
                }
            } else if (raw_level < conf_level) {
                pending_down++;
                if (pending_down >= 2) {
                    conf_level = raw_level;
                    conf_status = raw_status;
                    conf_text = raw_text;
                    pending_up = 0;
                    pending_down = 0;
                }
            } else {
                pending_up = 0;
                pending_down = 0;
                conf_status = raw_status;
                conf_text = raw_text;
            }
        }

        out_alert_level = conf_level;
        out_status = conf_status;
        out_text = conf_text;
        out_y_horizon = y_h;
        out_y_bottom = y_bottom;

        double y_top = std::min(y_h + 0.05 * H, y_bottom - 20);
        double xl_top = smooth_left.a * y_top + smooth_left.b;
        double xr_top = smooth_right.a * y_top + smooth_right.b;

        out_left_line = { cv::Point(static_cast<int>(xl_top), static_cast<int>(y_top)),
                          cv::Point(static_cast<int>(smooth_left.xb), static_cast<int>(y_bottom)) };
        out_right_line = { cv::Point(static_cast<int>(xr_top), static_cast<int>(y_top)),
                           cv::Point(static_cast<int>(smooth_right.xb), static_cast<int>(y_bottom)) };

        out_poly = {
            cv::Point(static_cast<int>(xl_top), static_cast<int>(y_top)),
            cv::Point(static_cast<int>(xr_top), static_cast<int>(y_top)),
            cv::Point(static_cast<int>(smooth_right.xb), static_cast<int>(y_bottom)),
            cv::Point(static_cast<int>(smooth_left.xb), static_cast<int>(y_bottom))
        };
    }
};

// =========================================================================
// PERCEPTION OUTPUT (kết quả xử lý mỗi frame, gửi cho Qt HUD + Web Stream)
// =========================================================================
struct PerceptionOutput {
    double fps = 0.0;
    int speed = 0;
    std::string laneStatus = "NORMAL";
    std::string laneOffset = "+0.00m";
    std::string laneText = "GIU LAN TOT";
    int threatLevel = 0; // 0: safe, 1: caution, 2: danger
    std::string warningText = "AN TOAN";
    bool hasLead = false;
    double leadDist = -1.0;
    std::string leadTtc = "--";
    double leadConf = 0.0;
    int inLaneVehicles = 0;
    int speedLimit = 60;
    int leadTrackId = 0;

    // Visual geometry for live stream overlay
    std::vector<cv::Point> drivablePoly;
    std::vector<cv::Point> leftLaneLine;
    std::vector<cv::Point> rightLaneLine;
    int alertLevel = 0;
    bool hasLeadBox = false;
    cv::Rect leadBox;
    std::vector<DetectedVehicle> allVehicles;

    // Dynamic Horizon & Vanishing Point
    double horizonY = 240.0;
    double vanishingPointX = 320.0;
    double pitchDeg = 0.0;
    bool hasHorizon = false;
    std::string horizonSource = "CALIBRATED";

    // Môi trường ánh sáng & OSD
    std::string envLighting = "Ban ngay (Chuan)";
    int envBrightness = 135;

    // Nguồn kết quả (để OSD hiển thị)
    bool onnxActive = false;
    int onnxAge = 999;
};


// =========================================================================
// BOUNDED QUEUE (cho ONNX deep path - drop oldest khi đầy)
// =========================================================================
template<typename T, int CAP = 2>
class OnnxFrameQueue {
public:
    void push(T&& item) {
        std::lock_guard<std::mutex> lk(mtx_);
        if ((int)q_.size() >= CAP) q_.pop();
        q_.push(std::move(item));
        cv_.notify_one();
    }
    bool pop(T& out, int timeout_ms = 300) {
        std::unique_lock<std::mutex> lk(mtx_);
        if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms),
                          [this]{ return !q_.empty() || done_; }))
            return false;
        if (q_.empty()) return false;
        out = std::move(q_.front());
        q_.pop();
        return true;
    }
    void set_done() {
        std::lock_guard<std::mutex> lk(mtx_);
        done_ = true;
        cv_.notify_all();
    }
    void reset() {
        std::lock_guard<std::mutex> lk(mtx_);
        done_ = false;
        while (!q_.empty()) q_.pop();
    }
private:
    std::queue<T> q_;
    std::mutex mtx_;
    std::condition_variable cv_;
    bool done_ = false;
};

// =========================================================================
// CAMERA WORKER - HYBRID DUAL-CADENCE PIPELINE
// =========================================================================
// Kiến trúc:
//   Core 0: Qt Main + GStreamer (main_qt.cpp)
//   Core 1: CameraWorker thread - Fast Path (OpenCV LDW+FCW mỗi frame)
//   Core 2+3: ONNX thread - Deep Path (YOLOPv2 mỗi N frame, cache kết quả)
//   Fusion: Merge kết quả ONNX cache vào fast path output mỗi frame
// =========================================================================
class CameraWorker : public QThread {
    Q_OBJECT

signals:
    void frame_ready(int frameId);

public:
    CameraWorker(AdasController* ctrl, FrameProvider* provider,
                 const std::string& source = "0",
                 const std::string& modelPath = "",
                 int onnxCadence = 5,
                 QObject* parent = nullptr)
        : QThread(parent)
        , m_ctrl(ctrl)
        , m_provider(provider)
        , m_source(source)
        , m_modelPath(modelPath)
        , m_onnxCadence(onnxCadence)
        , m_running(true)
        , m_frameCounter(0)
        , m_sourceChanged(false)
        , m_isTestVideo(false)
        , m_onnxReady(false)
        , m_onnxBusy(false)
        , m_smoothLeftX(-1.0)
        , m_smoothRightX(-1.0)
        , m_smoothLeadDist(-1.0)
        , m_lastDisplayedDist(-1.0)
        , m_lockedLeadTrackId(-1)
        , m_lockedLeadLostFrames(999)
        , m_leadCandidateId(-1)
        , m_leadCandidateFrames(0)
        , m_smoothLeadBox2f(0, 0, 0, 0)
        , m_stableLeadDist(-1.0)
        , m_displayedLeadDist(-1.0)
    {}

    void stop() {
        m_running = false;
        // Dừng ONNX thread
        m_onnxQueue.set_done();
        if (m_onnxThread.joinable()) {
            m_onnxThread.join();
        }
        m_mjpegServer.stop();
    }

    bool switchSource(const std::string& newSource) {
        auto prom = std::make_shared<std::promise<bool>>();
        auto fut = prom->get_future();
        {
            std::lock_guard<std::mutex> lock(m_srcMtx);
            m_pendingSource = newSource;
            m_pendingPromise = prom;
            m_sourceChanged = true;
        }
        // Chờ luồng worker mở video tối đa 8 giây
        if (fut.wait_for(std::chrono::milliseconds(8000)) == std::future_status::ready) {
            return fut.get();
        }
        qWarning("[CameraWorker] switchSource timeout sau 8s!");
        return false;
    }

protected:
    void run() override {
        // =====================================================================
        // CORE 1: Fast Path thread (LDW + FCW mỗi frame, 25 FPS target)
        // =====================================================================
        adas_pin_to_core(1);
        qInfo("[CameraWorker] Fast Path pinned to Core 1");

        // Khởi động ONNX Deep Path trên thread riêng (Core 2+3)
        startOnnxThread();

        // Kết nối callback chuyển nguồn từ Web Dashboard
        m_mjpegServer.setSwitchSourceCallback([this](const std::string& src) {
            return this->switchSource(src);
        });

        // Khởi động HTTP Live Streamer & Video Test Studio trên cổng 8080
        m_mjpegServer.start(8080);

        cv::VideoCapture cap;
        std::string active_pipeline;
        bool has_cam = false;

        if (m_source == "0" || m_source == "webcam") {
            has_cam = autoFindAndOpenGStreamer(cap, active_pipeline);
            m_mjpegServer.setCurrentSource("camera");
        } else {
            has_cam = cap.open(m_source, cv::CAP_GSTREAMER);
            if (!has_cam) has_cam = cap.open(m_source);
            if (has_cam) {
                active_pipeline = m_source;
                m_isTestVideo = true;
                m_currentVideoPath = m_source;
                m_mjpegServer.setCurrentSource("video");
            }
        }

        if (!has_cam) {
            qWarning("[CameraWorker] Khong tim thay camera qua GStreamer! Chuyen sang che do Live Simulation & Auto-Reconnect.");
        }

        cv::Mat frame;
        cv::Mat prev_gray;
        int64 t_prev = cv::getTickCount();
        int fps_frames = 0;
        double current_fps = 30.0;
        double estimated_speed = 0.0;
        int fail_count = 0;
        int sim_tick = 0;
        auto next_video_frame_time = std::chrono::steady_clock::now();

        while (m_running.load()) {
            // Kiểm tra yêu cầu chuyển đổi nguồn phát (Webcam <-> Video Test)
            if (m_sourceChanged.exchange(false)) {
                std::string targetSrc;
                std::shared_ptr<std::promise<bool>> targetProm;
                {
                    std::lock_guard<std::mutex> lock(m_srcMtx);
                    targetSrc = m_pendingSource;
                    targetProm = m_pendingPromise;
                    m_pendingPromise.reset();
                }

                bool switch_ok = false;
                if (targetSrc == "camera" || targetSrc.empty()) {
                    cap.release();
                    m_isTestVideo = false;
                    has_cam = autoFindAndOpenGStreamer(cap, active_pipeline);
                    m_mjpegServer.setCurrentSource("camera");
                    prev_gray.release();
                    estimated_speed = 0.0;
                    resetSmoothState();
                    switch_ok = has_cam;
                    qInfo("[CameraWorker] Da chuyen sang Webcam GStreamer (status: %d)", switch_ok);
                } else {
                    cap.release();
                    std::string vpath = targetSrc;
                    if (vpath.rfind("video:", 0) == 0) vpath = vpath.substr(6);
                    if (tryOpenVideoFile(cap, vpath)) {
                        m_isTestVideo = true;
                        has_cam = true;
                        active_pipeline = "Test Video (" + vpath + ")";
                        m_mjpegServer.setCurrentSource("video");
                        prev_gray.release();
                        estimated_speed = 0.0;
                        resetSmoothState();
                        switch_ok = true;
                        qInfo("[CameraWorker] Da mo video test AI thanh cong: %s", vpath.c_str());
                    } else {
                        qWarning("[CameraWorker] Khong the mo video: %s -> Quay ve camera/simulation", vpath.c_str());
                        m_isTestVideo = false;
                        has_cam = autoFindAndOpenGStreamer(cap, active_pipeline);
                        m_mjpegServer.setCurrentSource("camera");
                        switch_ok = false;
                    }
                }

                if (targetProm) {
                    try { targetProm->set_value(switch_ok); } catch (...) {}
                }
            }

            int64 t_frame_start = cv::getTickCount();

            if (has_cam) {
                cv::Mat raw_frame;
                if (!cap.read(raw_frame) || raw_frame.empty()) {
                    if (m_isTestVideo) {
                        cap.set(cv::CAP_PROP_POS_FRAMES, 0);
                        if (!cap.read(raw_frame) || raw_frame.empty()) {
                            cap.release();
                            if (!m_currentVideoPath.empty() && tryOpenVideoFile(cap, m_currentVideoPath)) {
                                cap.read(raw_frame);
                            }
                        }
                        // Giữ nguyên trạng thái tracking & lane khi video loop để triệt tiêu việc giật nhấp nháy
                        next_video_frame_time = std::chrono::steady_clock::now();
                        if (raw_frame.empty()) {
                            raw_frame = generateVideoNoticeFrame();
                            msleep(33);
                        }
                    } else {
                        fail_count++;
                        if (fail_count > 15) {
                            qWarning("[CameraWorker] Mat tin hieu camera GStreamer, do lai camera...");
                            cap.release();
                            has_cam = false;
                            fail_count = 0;
                        }
                        msleep(10);
                        continue;
                    }
                }
                fail_count = 0;

                // Tự động resize chuẩn chất lượng cao (INTER_LINEAR ~1.9ms) để triệt tiêu nhiễu pixel shimmer
                if (!raw_frame.empty() && raw_frame.cols > 640) {
                    int target_w = 640;
                    int target_h = static_cast<int>(std::round(raw_frame.rows * (640.0 / raw_frame.cols)));
                    if (target_h % 2 != 0) target_h--;
                    cv::Mat resized;
                    cv::resize(raw_frame, resized, cv::Size(target_w, target_h), 0, 0, cv::INTER_LINEAR);
                    frame = resized;
                } else {
                    frame = raw_frame;
                }

            } else {
                frame = generateSimulationFrame(sim_tick++, 52.0, 4.0);

                // Điều tiết nhịp phát simulation chuẩn xác 30 FPS không giật lag
                auto now_sim = std::chrono::steady_clock::now();
                if (now_sim < next_video_frame_time) {
                    std::this_thread::sleep_until(next_video_frame_time);
                } else if (now_sim - next_video_frame_time > std::chrono::milliseconds(100)) {
                    next_video_frame_time = now_sim;
                }
                next_video_frame_time += std::chrono::milliseconds(33);

                // Dò tìm camera nền bất đồng bộ (trên thread riêng để KHÔNG BAO GIỜ làm đơ video)
                if (sim_tick % 600 == 0 && !m_probingCamera.load()) {
                    m_probingCamera.store(true);
                    std::thread([this]() {
                        cv::VideoCapture probeCap;
                        std::string probePipe;
                        if (autoFindAndOpenGStreamer(probeCap, probePipe)) {
                            std::lock_guard<std::mutex> lk(m_srcMtx);
                            m_pendingSource = probePipe;
                            m_sourceChanged.store(true);
                        }
                        m_probingCamera.store(false);
                    }).detach();
                }
            }

            m_frameCounter++;
            fps_frames++;

            int64 t_now = cv::getTickCount();
            double elapsed_sec = (t_now - t_prev) / cv::getTickFrequency();
            if (elapsed_sec >= 0.5) {
                current_fps = fps_frames / elapsed_sec;
                fps_frames = 0;
                t_prev = t_now;
            }

            // =================================================================
            // HYBRID DUAL-CADENCE PIPELINE
            // =================================================================

            // 1. FAST PATH: OpenCV LDW + FCW mỗi frame (~8-12ms trên Pi4)
            std::vector<VehicleDetection> fast_dets;
            PerceptionOutput perc = processFrameFastPath(frame, current_fps,
                                                         prev_gray, estimated_speed,
                                                         fast_dets);

            // 2. DEEP PATH: Đẩy frame vào ONNX nền khi ONNX thread sẵn sàng (Non-blocking, không bao giờ nghẽn Fast Path)
            if (m_onnxReady.load(std::memory_order_relaxed) && !m_onnxBusy.load(std::memory_order_relaxed)) {
                m_onnxBusy.store(true, std::memory_order_relaxed);
                m_onnxQueue.push(frame.clone());
            }

            // 3. FUSION: Gộp kết quả ONNX cache và Fast Path vào perception output
            applyOnnxFusion(perc, frame, fast_dets);

            // =================================================================
            // CẬP NHẬT KẾT QUẢ RA OUTPUT (giữ nguyên logic cũ)
            // =================================================================
            cv::Mat crop_sample;
            if (perc.hasLeadBox && perc.leadBox.area() > 100) {
                cv::Rect safeRect = perc.leadBox & cv::Rect(0, 0, frame.cols, frame.rows);
                if (safeRect.width > 10 && safeRect.height > 10) {
                    crop_sample = frame(safeRect).clone();
                }
            }

            // 1. Cập nhật frame vào ImageProvider cho Qt
            if (m_provider) {
                m_provider->updateFrame(frame, crop_sample);
            }

            // 2. Cung cấp frame sạch và Telemetry JSON cho Live Stream / Web Debugger (Kiến trúc Openpilot)
            if (m_mjpegServer.hasClients()) {
                static auto lastWebTime = std::chrono::steady_clock::now();
                auto nowWeb = std::chrono::steady_clock::now();
                auto webElapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(nowWeb - lastWebTime).count();
                if (webElapsedMs >= 35) { // Tối đa ~28 FPS cho web stream: cực mượt, không bao giờ nghẽn Wi-Fi
                    lastWebTime = nowWeb;
                    std::string telemJson = formatTelemetryJson(perc, frame.cols, frame.rows);
                    // Truyền thẳng frame sạch + telemetry JSON (Zero CPU drawing overhead trên Pi4)
                    m_mjpegServer.setFrame(frame, telemJson, perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                } else {
                    m_mjpegServer.updateStatusOnly(perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                }
            } else {
                m_mjpegServer.updateStatusOnly(perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
            }

            // 3. Cập nhật dữ liệu vào AdasController (Qt backend → Main.qml HUD)
            QMetaObject::invokeMethod(m_ctrl, "setFps", Q_ARG(double, perc.fps));
            QMetaObject::invokeMethod(m_ctrl, "setSpeed", Q_ARG(int, perc.speed));
            QMetaObject::invokeMethod(m_ctrl, "setLaneStatus", Q_ARG(QString, QString::fromStdString(perc.laneStatus)));
            QMetaObject::invokeMethod(m_ctrl, "setLaneOffset", Q_ARG(QString, QString::fromStdString(perc.laneOffset)));
            QMetaObject::invokeMethod(m_ctrl, "setLaneText", Q_ARG(QString, QString::fromStdString(perc.laneText)));
            QMetaObject::invokeMethod(m_ctrl, "setThreatLevel", Q_ARG(int, perc.threatLevel));
            QMetaObject::invokeMethod(m_ctrl, "setWarningText", Q_ARG(QString, QString::fromStdString(perc.warningText)));
            QMetaObject::invokeMethod(m_ctrl, "setHasLead", Q_ARG(bool, perc.hasLead));
            QMetaObject::invokeMethod(m_ctrl, "setLeadDist", Q_ARG(double, perc.leadDist));
            QMetaObject::invokeMethod(m_ctrl, "setLeadTtc", Q_ARG(QString, QString::fromStdString(perc.leadTtc)));
            QMetaObject::invokeMethod(m_ctrl, "setLeadConf", Q_ARG(double, perc.leadConf));
            QMetaObject::invokeMethod(m_ctrl, "setInLaneVehicles", Q_ARG(int, perc.inLaneVehicles));
            QMetaObject::invokeMethod(m_ctrl, "setHorizonY", Q_ARG(double, perc.horizonY));
            QMetaObject::invokeMethod(m_ctrl, "setPitchDeg", Q_ARG(double, perc.pitchDeg));

            emit frame_ready(m_frameCounter);

            // Điều tiết nhịp phát video test chuẩn tốc độ thực (Phase-locked RateKeeper 30.000 FPS chuẩn Openpilot)
            if (m_isTestVideo) {
                auto now_t = std::chrono::steady_clock::now();
                if (next_video_frame_time == std::chrono::steady_clock::time_point{}) {
                    next_video_frame_time = now_t;
                }
                next_video_frame_time += std::chrono::microseconds(33333);
                if (now_t < next_video_frame_time) {
                    std::this_thread::sleep_until(next_video_frame_time);
                } else if (now_t - next_video_frame_time > std::chrono::milliseconds(100)) {
                    // Nếu hệ thống bị nghẽn > 100ms thì reset nhịp để không bị burst dồn dập
                    next_video_frame_time = now_t;
                }
            }
        }

        m_mjpegServer.stop();
        if (cap.isOpened()) cap.release();
    }

private:
    // =====================================================================
    // CAMERA HELPERS (giữ nguyên logic cũ)
    // =====================================================================
    bool tryGStreamerPipeline(cv::VideoCapture& cap, const std::string& pipeline, std::string& out_name, const std::string& desc) {
        if (cap.open(pipeline, cv::CAP_GSTREAMER)) {
            cv::Mat test;
            for (int i = 0; i < 6; ++i) {
                if (cap.read(test) && !test.empty()) {
                    out_name = desc;
                    return true;
                }
                msleep(20);
            }
            cap.release();
        }
        return false;
    }

    bool isRealCaptureCamera(const std::string& dev) {
        int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) return false;
        struct v4l2_capability cap_info;
        memset(&cap_info, 0, sizeof(cap_info));
        bool ok = false;
        if (::ioctl(fd, VIDIOC_QUERYCAP, &cap_info) == 0) {
            uint32_t caps = cap_info.capabilities;
            if (caps & V4L2_CAP_DEVICE_CAPS) {
                caps = cap_info.device_caps;
            }
            if ((caps & V4L2_CAP_VIDEO_CAPTURE) && !(caps & V4L2_CAP_VIDEO_M2M)) {
                ok = true;
            }
        }
        ::close(fd);
        return ok;
    }

    bool autoFindAndOpenGStreamer(cv::VideoCapture& cap, std::string& activePipeline) {
        std::vector<std::string> devices;
        const char* env_cam = getenv("ADAS_CAMERA_DEVICE");
        if (env_cam && strlen(env_cam) > 0) devices.push_back(env_cam);
        devices.push_back("/dev/adas-cam");

        // Chỉ quét video0 -> video3. TUYỆT ĐỐI KHÔNG quét video10-16 (M2M codec gây timeout 60s trên RPi4)
        for (int i = 0; i < 4; ++i) {
            devices.push_back("/dev/video" + std::to_string(i));
        }

        for (const auto& dev : devices) {
            if (access(dev.c_str(), R_OK) != 0) continue;
            if (!isRealCaptureCamera(dev)) continue;

            // Pipeline 1: MJPEG qua GStreamer (nhanh nhất, tối ưu CPU RPi4)
            std::string pipe1 = "v4l2src device=" + dev + " do-timestamp=true ! "
                                "image/jpeg,width=640,height=480,framerate=30/1 ! "
                                "jpegdec ! videoconvert ! "
                                "video/x-raw,format=BGR ! "
                                "appsink drop=true max-buffers=1 sync=false";
            if (tryGStreamerPipeline(cap, pipe1, activePipeline, dev + " [GStreamer MJPEG]")) {
                qInfo("[CameraWorker] GStreamer MJPEG pipeline opened on %s", dev.c_str());
                return true;
            }

            // Pipeline 2: Raw YUYV qua GStreamer
            std::string pipe2 = "v4l2src device=" + dev + " do-timestamp=true ! "
                                "video/x-raw,width=640,height=480,framerate=30/1 ! "
                                "videoconvert ! video/x-raw,format=BGR ! "
                                "appsink drop=true max-buffers=1 sync=false";
            if (tryGStreamerPipeline(cap, pipe2, activePipeline, dev + " [GStreamer YUYV]")) {
                qInfo("[CameraWorker] GStreamer YUYV pipeline opened on %s", dev.c_str());
                return true;
            }

            // Pipeline 3: Auto-convert qua GStreamer
            std::string pipe3 = "v4l2src device=" + dev + " ! videoconvert ! video/x-raw,format=BGR ! "
                                "appsink drop=true max-buffers=1 sync=false";
            if (tryGStreamerPipeline(cap, pipe3, activePipeline, dev + " [GStreamer Auto]")) {
                qInfo("[CameraWorker] GStreamer Auto pipeline opened on %s", dev.c_str());
                return true;
            }

            // Pipeline 4: Fallback V4L2
            if (cap.open(dev, cv::CAP_V4L2)) {
                cap.set(cv::CAP_PROP_FRAME_WIDTH, 640);
                cap.set(cv::CAP_PROP_FRAME_HEIGHT, 480);
                cv::Mat test;
                if (cap.read(test) && !test.empty()) {
                    activePipeline = dev + " [V4L2]";
                    return true;
                }
                cap.release();
            }
        }
        return false;
    }

    bool tryGstVideoPipeline(cv::VideoCapture& cap, const std::string& pipe, const std::string& desc) {
        if (cap.open(pipe, cv::CAP_GSTREAMER)) {
            cv::Mat test;
            for (int retry = 0; retry < 10; ++retry) {
                if (cap.read(test) && !test.empty() && test.cols > 0 && test.rows > 0) {
                    qInfo("[CameraWorker] Da mo video thanh cong qua %s: %dx%d", desc.c_str(), test.cols, test.rows);
                    return true;
                }
                msleep(20);
            }
            cap.release();
        }
        return false;
    }

    bool tryOpenVideoFile(cv::VideoCapture& cap, const std::string& vpath) {
        if (access(vpath.c_str(), R_OK) != 0) {
            qWarning("[CameraWorker] File video khong ton tai hoac khong the doc: %s", vpath.c_str());
            return false;
        }

        m_currentVideoPath = vpath;

        std::string p_hw = "filesrc location=\"" + vpath + "\" ! qtdemux name=d d.video_0 ! h264parse ! v4l2slh264dec ! videoscale ! video/x-raw,width=640,height=360 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=false max-buffers=2 sync=false";
        if (tryGstVideoPipeline(cap, p_hw, "GStreamer RPi4 HW (v4l2slh264dec)")) return true;

        std::string p_sw = "filesrc location=\"" + vpath + "\" ! qtdemux name=d d.video_0 ! h264parse ! avdec_h264 ! videoscale ! video/x-raw,width=640,height=360 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=false max-buffers=2 sync=false";
        if (tryGstVideoPipeline(cap, p_sw, "GStreamer SW (avdec_h264)")) return true;

        std::string p_uri = "uridecodebin uri=\"file://" + vpath + "\" ! videoscale ! video/x-raw,width=640,height=360 ! videoconvert ! video/x-raw,format=BGR ! appsink drop=false max-buffers=2 sync=false";
        if (tryGstVideoPipeline(cap, p_uri, "GStreamer uridecodebin")) return true;

        if (cap.open(vpath)) {
            cv::Mat test;
            for (int retry = 0; retry < 5; ++retry) {
                if (cap.read(test) && !test.empty() && test.cols > 0 && test.rows > 0) {
                    qInfo("[CameraWorker] Da mo video qua OpenCV native backend: %s (%dx%d)", vpath.c_str(), test.cols, test.rows);
                    return true;
                }
                msleep(20);
            }
            cap.release();
        }

        qWarning("[CameraWorker] Khong the decode duoc video qua bat ky backend nao: %s", vpath.c_str());
        return false;
    }

    // =====================================================================
    // ONNX DEEP PATH - Background Inference Thread (Core 2+3)
    // =====================================================================
    void startOnnxThread() {
        if (m_modelPath.empty()) {
            // Tự động tìm model trong các đường dẫn phổ biến
            std::vector<std::string> searchPaths = {
                "../models/yolopv2_192x320_int8.onnx",
                "./models/yolopv2_192x320_int8.onnx",
                "models/yolopv2_192x320_int8.onnx",
                "/home/hoang/demo/yocto-adas/sources/meta-adas/recipes-apps/adas-app/files/adas-app/models/yolopv2_192x320_int8.onnx",
                "/opt/adas/models/yolopv2_192x320_int8.onnx",
                "/opt/adas/yolopv2_192x320_int8.onnx",
                "./yolopv2_192x320_int8.onnx"
            };
            for (const auto& p : searchPaths) {
                if (access(p.c_str(), R_OK) == 0) {
                    m_modelPath = p;
                    break;
                }
            }
        }

        // Kiểm tra biến môi trường
        if (m_modelPath.empty()) {
            const char* env_model = getenv("ADAS_MODEL_PATH");
            if (env_model && access(env_model, R_OK) == 0) {
                m_modelPath = env_model;
            }
        }

        if (m_modelPath.empty()) {
            qWarning("[ONNX] Khong tim thay model ONNX. Chi chay OpenCV Fast Path.");
            return;
        }

        qInfo("[ONNX] Tim thay model: %s. Khoi dong Deep Path thread...", m_modelPath.c_str());

        m_onnxQueue.reset();
        m_onnxThread = std::thread([this] { onnxInferLoop(); });
    }

    void onnxInferLoop() {
        // Pin ONNX thread vào Core 2+3 (throughput, không cần latency thấp)
        adas_pin_to_cores({2, 3});

        // Đặt priority thấp hơn fast path (nice +5)
        nice(5);

        qInfo("[ONNX] Deep Path thread started on Core 2+3");

        // Khởi tạo YOLOPv2 Engine
        std::unique_ptr<YOLOPv2Engine> engine;
        try {
            YOLOPv2Engine::Config cfg;
            cfg.weights_path = m_modelPath;
            cfg.device = "cpu";
            cfg.conf_thres = 0.35f;
            cfg.iou_thres = 0.45f;
            cfg.imgsz = 320; // Sẽ tự detect từ ONNX file
            cfg.intra_threads = 2; // Chỉ dùng 2 thread cho 2 core
            cfg.inter_threads = 1;
            engine = std::make_unique<YOLOPv2Engine>(cfg);
            m_onnxReady.store(true);
            qInfo("[ONNX] YOLOPv2 Engine sẵn sàng! Model: %s", m_modelPath.c_str());
        } catch (const std::exception& e) {
            qWarning("[ONNX] Loi khoi tao YOLOPv2: %s. Chi chay OpenCV Fast Path.", e.what());
            return;
        }

        // Inference loop: chờ frame từ queue, infer, cập nhật cache
        while (m_running.load()) {
            cv::Mat frame;
            if (!m_onnxQueue.pop(frame, 500)) continue;

            try {
                auto result = engine->infer(frame, true);

                // Atomic update fusion cache
                {
                    std::lock_guard<std::mutex> lk(m_fusionMtx);
                    m_cachedLaneMask = result.ll_mask;
                    m_cachedDaMask = result.da_mask;
                    m_cachedVehicles = result.vehicles;
                    m_cachedOnnxAge = 0;
                    m_cachedOnnxMs = result.t_yolop_ms;
                    m_cachedOnnxSeq++;
                }
            } catch (const std::exception& e) {
                qWarning("[ONNX] Infer error: %s", e.what());
            }
            m_onnxBusy.store(false, std::memory_order_relaxed);
        }

        qInfo("[ONNX] Deep Path thread stopped.");
    }

    // =====================================================================
    // FAST PATH: OpenCV LDW + FCW (chạy MỖI frame, ~8-12ms trên Cortex-A72)
    // =====================================================================
    PerceptionOutput processFrameFastPath(const cv::Mat& frame, double fps,
                                          cv::Mat& prev_gray, double& est_speed,
                                          std::vector<VehicleDetection>& out_fast_dets) {
        PerceptionOutput out;
        out.fps = fps;
        int w = frame.cols;
        int h = frame.rows;

        cv::Mat gray;
        cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);

        // 0. Ước lượng môi trường ánh sáng (Lighting Environment)
        int lightMean = 135;
        cv::Mat smallL;
        cv::resize(frame, smallL, cv::Size(64, 36), 0, 0, cv::INTER_NEAREST);
        cv::Mat grayL;
        cv::cvtColor(smallL, grayL, cv::COLOR_BGR2GRAY);
        lightMean = static_cast<int>(cv::mean(grayL)[0]);
        if (lightMean < 65) out.envLighting = "Ban dem / Thieu sang";
        else if (lightMean > 185) out.envLighting = "Nang gat / Choi sang";
        else out.envLighting = "Ban ngay (Chuan)";
        out.envBrightness = lightMean;

        // =================================================================
        // 1. Ước lượng vận tốc di chuyển (Adaptive Cruise Speed / Optical Flow)
        // =================================================================
        if (m_isTestVideo) {
            // Chế độ mô phỏng / video test: Vận tốc bám theo xe dẫn đầu (45 - 65 km/h) hoặc hành trình cruise
            double target_speed = 49.0;
            if (m_hasTrackedLead && m_smoothLeadDist > 0) {
                target_speed = std::max(25.0, std::min(75.0, 49.0 + (m_smoothLeadDist - 10.0) * 0.4));
            }
            est_speed = est_speed * 0.88 + target_speed * 0.12;
            out.speed = static_cast<int>(std::round(est_speed));
        } else if (!prev_gray.empty() && prev_gray.size() == gray.size()) {
            cv::Rect speedRoi(w * 0.2, h * 0.6, w * 0.6, h * 0.35);
            speedRoi &= cv::Rect(0, 0, w, h);
            cv::Mat currRoi = gray(speedRoi);
            cv::Mat prevRoi = prev_gray(speedRoi);

            cv::Scalar meanDiff = cv::mean(cv::abs(currRoi - prevRoi));
            double motion = meanDiff[0];
            double target_speed = (motion > 2.5) ? std::min(95.0, motion * 4.8) : 0.0;
            est_speed = est_speed * 0.85 + target_speed * 0.15;
            out.speed = static_cast<int>(std::round(est_speed));
        } else {
            out.speed = 0;
        }
        prev_gray = gray;

        // =================================================================
        // 2. LDW: Làn đường dựa trên AI YOLOPv2 + Fast Corridor
        // =================================================================
        int mid_x = w / 2;
        int left_x = (m_smoothLeftX > 0) ? static_cast<int>(m_smoothLeftX) : static_cast<int>(w * 0.20);
        int right_x = (m_smoothRightX > m_smoothLeftX) ? static_cast<int>(m_smoothRightX) : static_cast<int>(w * 0.80);

        // Tính lane offset từ vị trí làn AI đã làm mượt
        double lane_width_px = std::max(100.0, static_cast<double>(right_x - left_x));
        double lane_center_px = (left_x + right_x) / 2.0;
        double offset_px = (mid_x - lane_center_px);
        double offset_m = offset_px * (3.6 / lane_width_px);

        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2);
        if (offset_m >= 0) oss << "+";
        oss << offset_m << "m";
        out.laneOffset = oss.str();

        if (!m_lastPoly.empty()) {
            out.drivablePoly = m_lastPoly;
            out.leftLaneLine = m_lastLeftLine;
            out.rightLaneLine = m_lastRightLine;
            out.laneStatus = m_lastStatus;
            out.laneText = m_lastText;
            out.alertLevel = m_lastAlertLevel;
            std::ostringstream oss_f;
            oss_f << std::fixed << std::setprecision(2);
            if (m_lastOffsetM >= 0) oss_f << "+";
            oss_f << m_lastOffsetM << "m";
            out.laneOffset = oss_f.str();
        } else {
            out.laneStatus = "NORMAL";
            out.laneText = "GIU LAN TOT";
            out.laneOffset = "+0.00m";
            double yh_fast = m_horizonDetector.getHorizonY(h);
            double top_y = std::min(yh_fast + 0.05 * h, h * 0.85 - 20);
            out.drivablePoly = {
                cv::Point(static_cast<int>(w * 0.46), static_cast<int>(top_y)),
                cv::Point(static_cast<int>(w * 0.54), static_cast<int>(top_y)),
                cv::Point(static_cast<int>(w * 0.78), h),
                cv::Point(static_cast<int>(w * 0.22), h)
            };
            out.leftLaneLine = { cv::Point(static_cast<int>(w * 0.46), static_cast<int>(top_y)), cv::Point(static_cast<int>(w * 0.22), h) };
            out.rightLaneLine = { cv::Point(static_cast<int>(w * 0.54), static_cast<int>(top_y)), cv::Point(static_cast<int>(w * 0.78), h) };
        }

        // Cập nhật đường chân trời: Lấy kết quả mượt từ HorizonDetector (O(1), không tốn CPU)
        // Chỉ chạy Fast Edge Hough lines khi hoàn toàn chưa có fix (vừa bật app) và chỉ mỗi 30 frame
        if (!m_horizonDetector.hasFix() && (m_frameCounter % 30 == 0)) {
            m_horizonDetector.update({}, cv::Mat(), gray, h, w);
        }
        out.horizonY = m_horizonDetector.getHorizonY(h);
        out.vanishingPointX = m_horizonDetector.getVpX(w);
        out.pitchDeg = m_horizonDetector.getPitchDeg();
        out.hasHorizon = m_horizonDetector.hasFix();
        out.horizonSource = m_horizonDetector.hasFix() ? "FUSED" : "CALIBRATED";

        // =================================================================
        // 3. FCW: Fast Vehicle Detection (Bóng gầm xe & Đối xứng gương)
        // Chạy trên mọi frame (~2-3ms trên Pi4) để duy trì tracking liên tục
        // =================================================================
        // Chỉ chạy Fast Vehicle Detector khi không có model ONNX (giải phóng CPU cho Core 1)
        if (!m_onnxReady.load()) {
            out_fast_dets = m_fastVehicleDetector.detect(gray, out.horizonY, left_x, right_x);
        }
        if (m_hasTrackedLead && m_lastDisplayedDist > 0) {
            out.hasLead = true;
            out.hasLeadBox = true;
            out.leadBox = m_trackedLeadBox;
            out.leadDist = m_lastDisplayedDist;
            out.leadConf = 85.0;
            out.inLaneVehicles = 1;

            if (out.leadDist < 2.0) {
                out.threatLevel = 2;
                out.warningText = "⚠ FCW PHANH!";
            } else if (out.leadDist < 3.5 || out.leadDist < 15.0) {
                out.threatLevel = 1;
                out.warningText = (out.leadDist < 3.5) ? "CHU Y KHOANG CACH" : "GIU KHOANG CACH";
            } else {
                out.threatLevel = 0;
                out.warningText = "AN TOAN";
            }

            if (out.speed > 10) {
                double ttc = out.leadDist / (out.speed * 0.2778);
                if (ttc < 2.5) {
                    out.threatLevel = 2;
                    out.warningText = "⚠ FCW PHANH!";
                }
                std::ostringstream ttc_oss;
                ttc_oss << std::fixed << std::setprecision(1) << ttc << "s";
                out.leadTtc = ttc_oss.str();
            } else {
                out.leadTtc = "--";
            }
        } else {
            out.hasLead = false;
            out.hasLeadBox = false;
            out.leadDist = -1.0;
            out.threatLevel = (out.laneStatus == "NORMAL") ? 0 : 2;
            out.warningText = (out.laneStatus == "NORMAL") ? "AN TOAN" :
                              ((out.laneStatus == "DEPARTURE_LEFT") ? "◄ LECH LAN TRAI!" : "LECH LAN PHAI ►!");
            out.leadTtc = "--";
            out.leadConf = 0.0;
            out.inLaneVehicles = 0;
        }

        return out;
    }

    // =====================================================================
    // SENSOR FUSION: Gộp kết quả ONNX cache vào fast path output
    // =====================================================================
    void applyOnnxFusion(PerceptionOutput& perc, const cv::Mat& frame, const std::vector<VehicleDetection>& fast_dets = {}) {
        std::lock_guard<std::mutex> lk(m_fusionMtx);
        m_cachedOnnxAge++;

        perc.onnxAge = m_cachedOnnxAge;
        perc.onnxActive = m_onnxReady.load() && m_cachedOnnxAge < 15;

        int w = frame.cols;
        int h = frame.rows;

        double out_offset_m = 0.0;
        int out_alert_level = 0;
        std::string out_status = "NORMAL";
        std::string out_text = "GIU LAN TOT";
        std::vector<cv::Point> out_poly;
        std::vector<cv::Point> out_left_line;
        std::vector<cv::Point> out_right_line;
        double y_horizon = m_horizonDetector.getHorizonY(h);
        double y_bottom = 0.85 * h;

        bool isFreshOnnx = (m_cachedOnnxSeq != m_lastProcessedOnnxSeq);
        if (isFreshOnnx) {
            m_lastProcessedOnnxSeq = m_cachedOnnxSeq;
        }

        // 1. LDW RANSAC & Lane Corridor (Persistent Cache, khong drop theo age de chong chop tat)
        if (!m_cachedLaneMask.empty()) {
            double now_sec = static_cast<double>(cv::getTickCount()) / cv::getTickFrequency();
            if (isFreshOnnx) {
                cv::Mat mask = m_cachedLaneMask;
                if (mask.rows != h || mask.cols != w) {
                    cv::resize(mask, mask, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
                }
                m_laneProcessor.process(mask, h, w, m_lastOffsetM, m_lastAlertLevel,
                                        m_lastStatus, m_lastText, m_lastPoly,
                                        m_lastLeftLine, m_lastRightLine,
                                        y_horizon, y_bottom, now_sec);

                // Cập nhật HorizonDetector từ Lane RANSAC lines + Drivable Area Mask
                cv::Mat da_mask = m_cachedDaMask;
                if (!da_mask.empty() && (da_mask.rows != h || da_mask.cols != w)) {
                    cv::resize(da_mask, da_mask, cv::Size(w, h), 0, 0, cv::INTER_NEAREST);
                }
                auto hz = m_horizonDetector.update(m_laneProcessor.last_lines_ab, da_mask, cv::Mat(), h, w);
                y_horizon = hz.horizon_y;
            }
            perc.drivablePoly = m_lastPoly;
            perc.leftLaneLine = m_lastLeftLine;
            perc.rightLaneLine = m_lastRightLine;
            perc.laneStatus = m_lastStatus;
            perc.laneText = m_lastText;
            perc.alertLevel = m_lastAlertLevel;

            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2);
            if (m_lastOffsetM >= 0) oss << "+";
            oss << m_lastOffsetM << "m";
            perc.laneOffset = oss.str();
        }

        perc.horizonY = y_horizon;
        perc.vanishingPointX = m_horizonDetector.getVpX(w);
        perc.pitchDeg = m_horizonDetector.getPitchDeg();
        perc.hasHorizon = m_horizonDetector.hasFix();

        // 2. MULTI-VEHICLE SORT TRACKER & FCW (Hỗ trợ Dual-Rate Fast Path + Deep Path)
        if (!m_cachedVehicles.empty() || !fast_dets.empty() || !m_vehicleTracker.trackers.empty()) {
            double now_sec = static_cast<double>(cv::getTickCount()) / cv::getTickFrequency();

            auto classify_pos = [&](const cv::Rect2f& box) -> std::pair<std::string, double> {
                float cx = box.x + box.width / 2.0f;
                float by = box.y + box.height;
                double vp_x = m_horizonDetector.hasFix() ? m_horizonDetector.getVpX(w) : (w / 2.0);
                double y_h = y_horizon;

                // 1. Khi có cả 2 vạch kẻ làn (Left & Right lines detected)
                if (m_laneProcessor.has_left && m_laneProcessor.has_right) {
                    double yy = std::max((double)by, y_h + 6.0);
                    double left_x = m_laneProcessor.smooth_left.a * yy + m_laneProcessor.smooth_left.b;
                    double right_x = m_laneProcessor.smooth_right.a * yy + m_laneProcessor.smooth_right.b;
                    if (right_x > left_x + 10.0) {
                        double lane_w = right_x - left_x;
                        double bw = std::max(1.0f, box.width);
                        double overlap = std::max(0.0, std::min((double)(box.x + box.width), right_x) - std::max((double)box.x, left_x));
                        double overlap_ratio = overlap / bw;

                        // Xe trong làn: Tâm xe cx phải nằm giữa [left_x, right_x] hoặc diện tích tiếp đất trong làn >= 60%
                        if ((left_x <= cx && cx <= right_x) || overlap_ratio >= 0.60) {
                            return {"IN_LANE", 0.0};
                        }
                        if (cx > right_x) {
                            return {"RIGHT_LANE", std::max(0.0, (double)box.x - right_x) / lane_w};
                        }
                        return {"LEFT_LANE", std::max(0.0, left_x - (double)(box.x + box.width)) / lane_w};
                    }
                }

                // 2. Phối cảnh hình thang Openpilot (Perspective Trapezoid Ego-Lane Corridor)
                // Thu hẹp làn dần từ đáy frame về điểm tụ VP theo luật chiếu pinhole
                double t_lane = std::max(0.05, std::min(1.0, ((double)by - y_h) / std::max(10.0, (double)h - y_h)));
                double expected_lane_w = (w * 0.48) * t_lane;

                if (m_laneProcessor.has_left && !m_laneProcessor.has_right) {
                    double yy = std::max((double)by, y_h + 6.0);
                    double left_x = m_laneProcessor.smooth_left.a * yy + m_laneProcessor.smooth_left.b;
                    double right_x = left_x + expected_lane_w;
                    double bw = std::max(1.0f, box.width);
                    double overlap = std::max(0.0, std::min((double)(box.x + box.width), right_x) - std::max((double)box.x, left_x));
                    if ((left_x <= cx && cx <= right_x) || (overlap / bw >= 0.60)) return {"IN_LANE", 0.0};
                    if (cx > right_x) return {"RIGHT_LANE", std::max(0.0, (double)box.x - right_x) / expected_lane_w};
                    return {"LEFT_LANE", std::max(0.0, left_x - (double)(box.x + box.width)) / expected_lane_w};
                }
                if (!m_laneProcessor.has_left && m_laneProcessor.has_right) {
                    double yy = std::max((double)by, y_h + 6.0);
                    double right_x = m_laneProcessor.smooth_right.a * yy + m_laneProcessor.smooth_right.b;
                    double left_x = right_x - expected_lane_w;
                    double bw = std::max(1.0f, box.width);
                    double overlap = std::max(0.0, std::min((double)(box.x + box.width), right_x) - std::max((double)box.x, left_x));
                    if ((left_x <= cx && cx <= right_x) || (overlap / bw >= 0.60)) return {"IN_LANE", 0.0};
                    if (cx > right_x) return {"RIGHT_LANE", std::max(0.0, (double)box.x - right_x) / expected_lane_w};
                    return {"LEFT_LANE", std::max(0.0, left_x - (double)(box.x + box.width)) / expected_lane_w};
                }

                // 3. Fallback khi không có vạch kẻ làn: Hành lang phối cảnh đối xứng qua điểm tụ VP
                double lane_center_x = vp_x + ((w / 2.0) - vp_x) * std::pow(t_lane, 1.2);
                double half_w = expected_lane_w / 2.0;
                double lo = lane_center_x - half_w;
                double hi = lane_center_x + half_w;

                double bw = std::max(1.0f, box.width);
                double overlap = std::max(0.0, std::min((double)(box.x + box.width), hi) - std::max((double)box.x, lo));
                if ((lo <= cx && cx <= hi) || (overlap / bw >= 0.60)) {
                    return {"IN_LANE", 0.0};
                }
                if (cx > hi) {
                    return {"RIGHT_LANE", std::max(0.0, (double)box.x - hi) / expected_lane_w};
                }
                return {"LEFT_LANE", std::max(0.0, lo - (double)(box.x + box.width)) / expected_lane_w};
            };

            auto estimate_dist = [&](const cv::Rect2f& box) -> double {
                double bw = std::max(1.0f, box.width);
                double by = box.y + box.height;
                double f_eff = 850.0 * (w / 1280.0);
                double z_w = (1.82 * f_eff) / bw;
                double dy = by - y_horizon;
                if (dy >= 3.0 && by < h - 2) {
                    double z_g = (1.35 * f_eff) / dy;
                    double rel_w = std::sqrt(std::pow(1.5 / bw, 2) + 0.01);
                    double rel_g = 5.0 / dy;
                    double ww = 1.0 / (rel_w * rel_w);
                    double wg = 1.0 / (rel_g * rel_g);
                    return std::max(2.0, std::min(120.0, (wg * z_g + ww * z_w) / (wg + ww)));
                }
                return std::max(2.0, std::min(120.0, z_w));
            };

            std::vector<VehicleDetection> filtered_dets;
            bool onnx_active = m_onnxReady.load();

            if (onnx_active) {
                // Khi Deep Path ONNX (YOLOPv2) đang hoạt động: CHỈ nhận diện xe từ mô hình Deep Learning khi có frame mới.
                // Tuyệt đối không đưa bóng gầm xe vào tracker để triệt tiêu 100% việc sinh track xe ảo gây nhảy số!
                if (isFreshOnnx) {
                    for (const auto& vd : m_cachedVehicles) {
                        if (vd.box.conf >= 0.35f && (vd.box.x2 - vd.box.x1) >= 6) {
                            filtered_dets.push_back(vd);
                        }
                    }
                }
            } else {
                // Khi không có ONNX (OpenCV Fallback mode): Dùng Fast Vehicle Detector
                if (!fast_dets.empty()) {
                    for (const auto& fd : fast_dets) {
                        filtered_dets.push_back(fd);
                    }
                }
            }

            auto active_tracks = m_vehicleTracker.update(filtered_dets, classify_pos, estimate_dist, h, w, now_sec);

            perc.allVehicles.clear();
            std::vector<SingleVehicleTrackerCpp*> in_lane_vehicles;
            SingleVehicleTrackerCpp* locked_lead_trk = nullptr;

            for (auto* trk : active_tracks) {
                DetectedVehicle dv;
                dv.box = cv::Rect(static_cast<int>(trk->bbox.x), static_cast<int>(trk->bbox.y),
                                  static_cast<int>(trk->bbox.width), static_cast<int>(trk->bbox.height));
                dv.conf = trk->conf * 100.0f;
                dv.dist = (trk->smooth_dist_m > 0) ? trk->smooth_dist_m : trk->dist_m;
                dv.trackId = trk->track_id;
                dv.lanePos = trk->is_cut_in ? "CUT_IN" : trk->confirmed_lane_pos;
                dv.ttc = trk->ttc;
                dv.vRel = trk->v_rel_mps * 3.6;
                dv.isCutIn = trk->is_cut_in;
                dv.trail = trk->trail;
                dv.isLead = false;

                bool is_current_lead = (m_lockedLeadTrackId > 0 && trk->track_id == m_lockedLeadTrackId);
                // Xe CHỈ ĐƯỢC COI LÀ TRONG LÀN khi:
                // 1. confirmed_lane_pos == "IN_LANE" VÀ lead_prob >= 0.35f
                // 2. Hoặc tạt đầu (is_cut_in) và đã tiến vào làn (lead_prob >= 0.50f)
                bool in_lane = (trk->confirmed_lane_pos == "IN_LANE" && trk->lead_prob >= 0.35f) ||
                               (trk->is_cut_in && trk->lead_prob >= 0.50f);

                if (in_lane) {
                    in_lane_vehicles.push_back(trk);
                    if (is_current_lead) {
                        locked_lead_trk = trk; // Chỉ giữ locked_lead_trk nếu nó VẪN Ở TRONG LÀN!
                    }
                }
                perc.allVehicles.push_back(dv);
            }

            perc.inLaneVehicles = static_cast<int>(in_lane_vehicles.size());

            // 1. Tìm xe gần nhất trong làn (ứng viên tiềm năng)
            SingleVehicleTrackerCpp* nearest_cand = nullptr;
            double min_dist = 1e9;
            for (auto* trk : in_lane_vehicles) {
                double d = (trk->smooth_dist_m > 0) ? trk->smooth_dist_m : trk->dist_m;
                if (d < min_dist) {
                    min_dist = d;
                    nearest_cand = trk;
                }
            }

            // 2. Automotive Lead State Machine (Openpilot radard style)
            SingleVehicleTrackerCpp* final_lead = nullptr;

            if (m_lockedLeadTrackId <= 0) {
                // Chưa có xe lead nào: nếu có ứng viên trong làn và đã được xác nhận (ít nhất 2 hits)
                if (nearest_cand != nullptr && nearest_cand->hits >= 2 && nearest_cand->confirmed_lane_pos == "IN_LANE") {
                    m_lockedLeadTrackId = nearest_cand->track_id;
                    m_lockedLeadLostFrames = 0;
                    m_leadCandidateId = -1;
                    m_leadCandidateFrames = 0;
                    final_lead = nearest_cand;
                }
            } else {
                if (locked_lead_trk != nullptr) {
                    // Xe lead hiện tại vẫn đang ở trong làn và được theo vết tốt
                    m_lockedLeadLostFrames = 0;

                    // Chỉ đổi lead khi có xe khác trong làn gần hơn RÕ RỆT (ít nhất 2.5m) và duy trì liên tục 8 frame (~270ms)
                    if (nearest_cand != nullptr && nearest_cand->track_id != m_lockedLeadTrackId) {
                        double cand_d = (nearest_cand->smooth_dist_m > 0) ? nearest_cand->smooth_dist_m : nearest_cand->dist_m;
                        double lock_d = (locked_lead_trk->smooth_dist_m > 0) ? locked_lead_trk->smooth_dist_m : locked_lead_trk->dist_m;

                        if (cand_d < lock_d - 2.5 && nearest_cand->hits >= 3) {
                            if (nearest_cand->track_id == m_leadCandidateId) {
                                m_leadCandidateFrames++;
                                if (m_leadCandidateFrames >= 8) {
                                    m_lockedLeadTrackId = nearest_cand->track_id;
                                    m_leadCandidateId = -1;
                                    m_leadCandidateFrames = 0;
                                    final_lead = nearest_cand;
                                } else {
                                    final_lead = locked_lead_trk; // Vẫn giữ xe lead cũ
                                }
                            } else {
                                m_leadCandidateId = nearest_cand->track_id;
                                m_leadCandidateFrames = 1;
                                final_lead = locked_lead_trk;
                            }
                        } else {
                            m_leadCandidateId = -1;
                            m_leadCandidateFrames = 0;
                            final_lead = locked_lead_trk;
                        }
                    } else {
                        m_leadCandidateId = -1;
                        m_leadCandidateFrames = 0;
                        final_lead = locked_lead_trk;
                    }
                } else {
                    // Xe lead bị mất dấu HOẶC ĐÃ RỜI KHỎI LÀN (chuyển sang làn khác)!
                    m_lockedLeadLostFrames++;

                    // Kiểm tra xem xe này có còn tồn tại nhưng đã chuyển sang làn khác hay không
                    bool has_left_lane = false;
                    for (auto* trk : active_tracks) {
                        if (trk->track_id == m_lockedLeadTrackId) {
                            if (trk->confirmed_lane_pos == "RIGHT_LANE" || trk->confirmed_lane_pos == "LEFT_LANE") {
                                has_left_lane = true;
                            }
                            break;
                        }
                    }

                    // Nếu xe đã rõ ràng rẽ sang làn khác -> HỦY LEAD NGAY sau 3 frame trễ (debounce)
                    if (has_left_lane) {
                        if (m_lockedLeadLostFrames >= 3) {
                            m_lockedLeadTrackId = -1;
                            m_lockedLeadLostFrames = 999;
                            m_leadCandidateId = -1;
                            m_leadCandidateFrames = 0;
                            if (nearest_cand != nullptr && nearest_cand->hits >= 2 && nearest_cand->confirmed_lane_pos == "IN_LANE") {
                                m_lockedLeadTrackId = nearest_cand->track_id;
                                m_lockedLeadLostFrames = 0;
                                final_lead = nearest_cand;
                            } else {
                                final_lead = nullptr;
                            }
                        } else {
                            final_lead = nullptr;
                        }
                    } else {
                        // Xe lead vẫn cùng làn nhưng bị mất dấu tạm thời (coasting qua Kalman)
                        SingleVehicleTrackerCpp* coasting_trk = nullptr;
                        for (auto& t : m_vehicleTracker.trackers) {
                            if (t.track_id == m_lockedLeadTrackId && t.time_since_update <= 12 && t.confirmed_lane_pos == "IN_LANE") {
                                coasting_trk = &t;
                                break;
                            }
                        }

                        if (coasting_trk != nullptr && m_lockedLeadLostFrames <= 10) {
                            final_lead = coasting_trk;
                        } else if (m_lockedLeadLostFrames <= 8 && m_stableLeadDist > 0) {
                            final_lead = nullptr;
                        } else {
                            // Đã mất dấu quá lâu, chuyển sang ứng viên trong làn mới hoặc hủy
                            if (nearest_cand != nullptr && nearest_cand->hits >= 3 && nearest_cand->confirmed_lane_pos == "IN_LANE") {
                                m_lockedLeadTrackId = nearest_cand->track_id;
                                m_lockedLeadLostFrames = 0;
                                m_leadCandidateId = -1;
                                m_leadCandidateFrames = 0;
                                final_lead = nearest_cand;
                            } else {
                                m_lockedLeadTrackId = -1;
                                m_lockedLeadLostFrames = 999;
                                m_leadCandidateId = -1;
                                m_leadCandidateFrames = 0;
                                final_lead = nullptr;
                            }
                        }
                    }
                }
            }

            // 3. Cập nhật dữ liệu Lead Output ra hệ thống với Bộ lọc cự ly Deadband Filter
            if (final_lead != nullptr || (m_lockedLeadTrackId > 0 && m_lockedLeadLostFrames <= 30 && m_stableLeadDist > 0)) {
                m_hasTrackedLead = true;
                perc.hasLead = true;
                perc.hasLeadBox = true;
                perc.leadTrackId = (final_lead != nullptr) ? final_lead->track_id : m_lockedLeadTrackId;

                // Làm mượt Bounding Box chống rung giật pixel, chuyển lead xe tức thì không trượt ảo
                cv::Rect2f target_box = (final_lead != nullptr) ? final_lead->bbox : m_smoothLeadBox2f;
                if (m_smoothLeadBox2f.area() <= 0 || m_lastRenderedLeadId != perc.leadTrackId) {
                    m_smoothLeadBox2f = target_box;
                    m_lastRenderedLeadId = perc.leadTrackId;
                } else {
                    m_smoothLeadBox2f.x = 0.65f * m_smoothLeadBox2f.x + 0.35f * target_box.x;
                    m_smoothLeadBox2f.y = 0.65f * m_smoothLeadBox2f.y + 0.35f * target_box.y;
                    m_smoothLeadBox2f.width = 0.65f * m_smoothLeadBox2f.width + 0.35f * target_box.width;
                    m_smoothLeadBox2f.height = 0.65f * m_smoothLeadBox2f.height + 0.35f * target_box.height;
                }
                perc.leadBox = cv::Rect(
                    static_cast<int>(std::round(m_smoothLeadBox2f.x)),
                    static_cast<int>(std::round(m_smoothLeadBox2f.y)),
                    static_cast<int>(std::round(m_smoothLeadBox2f.width)),
                    static_cast<int>(std::round(m_smoothLeadBox2f.height))
                );
                m_trackedLeadBox = perc.leadBox;

                // Lọc cự ly: Median Filter 5 mẫu + Asymmetric EMA
                double raw_d = (final_lead != nullptr) ?
                    ((final_lead->smooth_dist_m > 0) ? final_lead->smooth_dist_m : final_lead->dist_m) :
                    m_stableLeadDist;

                if (raw_d > 0) {
                    m_leadDistSamples.push_back(raw_d);
                    if (m_leadDistSamples.size() > 5) m_leadDistSamples.pop_front();

                    std::vector<double> sorted(m_leadDistSamples.begin(), m_leadDistSamples.end());
                    std::sort(sorted.begin(), sorted.end());
                    double median_d = sorted[sorted.size() / 2];

                    double d_in = raw_d;
                    if (sorted.size() >= 3 && std::abs(raw_d - median_d) > 0.25 * median_d) {
                        d_in = median_d;
                    }

                    if (m_stableLeadDist < 0) {
                        m_stableLeadDist = d_in;
                    } else {
                        double alpha = (d_in < m_stableLeadDist) ? 0.35 : 0.15;
                        m_stableLeadDist = alpha * d_in + (1.0 - alpha) * m_stableLeadDist;
                    }

                    // Deadband Filter (Vùng trễ hiển thị chuẩn ô tô):
                    // Chỉ đổi số trên màn hình khi cự ly thay đổi >= 0.35m để số không bị nhảy liên tục
                    if (m_displayedLeadDist < 0 || std::abs(m_stableLeadDist - m_displayedLeadDist) >= 0.35) {
                        m_displayedLeadDist = std::round(m_stableLeadDist * 10.0) / 10.0;
                    }
                }

                perc.leadDist = (m_displayedLeadDist > 0) ? m_displayedLeadDist : std::round(m_stableLeadDist * 10.0) / 10.0;
                m_smoothLeadDist = perc.leadDist;
                m_lastDisplayedDist = perc.leadDist;
                perc.leadConf = (final_lead != nullptr) ? (final_lead->conf * 100.0) : 80.0;

                for (auto& v : perc.allVehicles) {
                    if (v.trackId == perc.leadTrackId && (v.lanePos == "IN_LANE" || v.lanePos == "CUT_IN")) {
                        v.isLead = true;
                    } else {
                        v.isLead = false;
                    }
                }

                if (final_lead != nullptr && final_lead->ttc > 0) {
                    std::ostringstream ttc_oss;
                    ttc_oss << std::fixed << std::setprecision(1) << final_lead->ttc << "s";
                    perc.leadTtc = ttc_oss.str();
                } else {
                    perc.leadTtc = "--";
                }

                bool isCutIn = (final_lead != nullptr) ? final_lead->is_cut_in : false;
                std::string cut_tag = isCutIn ? " [TẠT ĐẦU!]" : "";

                if (perc.leadDist <= 12.0 || (final_lead != nullptr && final_lead->ttc > 0 && final_lead->ttc < 1.8)) {
                    perc.threatLevel = 2;
                    perc.warningText = "⚠ NGUY HIEM: PHANH GAP!" + cut_tag;
                } else if (perc.leadDist <= 25.0 || (final_lead != nullptr && final_lead->ttc > 0 && final_lead->ttc < 3.2)) {
                    perc.threatLevel = std::max(perc.threatLevel, 1);
                    perc.warningText = "CHU Y: GIU KHOANG CACH" + cut_tag;
                } else {
                    if (perc.alertLevel == 2) {
                        perc.threatLevel = 2;
                        perc.warningText = perc.laneText;
                    } else if (perc.alertLevel == 1) {
                        perc.threatLevel = 1;
                        perc.warningText = perc.laneText;
                    } else {
                        perc.threatLevel = 0;
                        perc.warningText = "AN TOAN";
                    }
                }
            } else {
                m_hasTrackedLead = false;
                m_lockedLeadTrackId = -1;
                m_lockedLeadLostFrames = 999;
                m_leadCandidateId = -1;
                m_leadCandidateFrames = 0;
                m_smoothLeadDist = -1.0;
                m_lastDisplayedDist = -1.0;
                m_stableLeadDist = -1.0;
                m_displayedLeadDist = -1.0;
                m_smoothLeadBox2f = cv::Rect2f(0, 0, 0, 0);
                m_leadDistSamples.clear();

                perc.hasLead = false;
                perc.hasLeadBox = false;
                perc.leadDist = -1.0;
                perc.leadTtc = "--";
                perc.leadConf = 0.0;
                if (perc.alertLevel == 2) {
                    perc.threatLevel = 2;
                    perc.warningText = perc.laneText;
                } else if (perc.alertLevel == 1) {
                    perc.threatLevel = 1;
                    perc.warningText = perc.laneText;
                } else {
                    perc.threatLevel = 0;
                    perc.warningText = "AN TOAN";
                }
            }
        }
    }

    // =====================================================================
    // RESET smoothing state khi chuyển nguồn
    // =====================================================================
    void resetSmoothState() {
        m_smoothLeftX = -1.0;
        m_smoothRightX = -1.0;
        m_smoothLeadDist = -1.0;
        m_lastDisplayedDist = -1.0;
        m_leadLostCount = 999;
        m_hasTrackedLead = false;
        m_lockedLeadTrackId = -1;
        m_lockedLeadLostFrames = 999;
        m_leadCandidateId = -1;
        m_leadCandidateFrames = 0;
        m_smoothLeadBox2f = cv::Rect2f(0, 0, 0, 0);
        m_leadDistSamples.clear();
        m_stableLeadDist = -1.0;
        m_displayedLeadDist = -1.0;
        m_lastRenderedLeadId = -1;
        m_vehicleTracker.reset();
        m_laneProcessor.reset();
        std::lock_guard<std::mutex> lk(m_fusionMtx);
        m_cachedLaneMask.release();
        m_cachedDaMask.release();
        m_cachedVehicles.clear();
        m_cachedOnnxAge = 999;
        m_cachedOnnxSeq = 0;
        m_lastProcessedOnnxSeq = 0;
        m_lastPoly.clear();
        m_lastLeftLine.clear();
        m_lastRightLine.clear();
    }

    // =====================================================================
    // TELEMETRY SERIALIZATION (Openpilot Metadata Architecture)
    // =====================================================================
    std::string formatTelemetryJson(const PerceptionOutput& p, int imgW = 640, int imgH = 480) {
        std::ostringstream ss;
        ss << "{"
           << "\"imgW\":" << imgW << ","
           << "\"imgH\":" << imgH << ","
           << "\"fps\":" << p.fps << ","
           << "\"speed\":" << p.speed << ","
           << "\"limit\":" << p.speedLimit << ","
           << "\"dist\":" << p.leadDist << ","
           << "\"threat\":" << p.threatLevel << ","
           << "\"alert\":" << p.alertLevel << ","
           << "\"lane\":\"" << p.laneStatus << "\","
           << "\"offset\":\"" << p.laneOffset << "\","
           << "\"hasLead\":" << (p.hasLead ? "true" : "false") << ","
           << "\"leadTrackId\":" << p.leadTrackId << ","
           << "\"leadTtc\":\"" << p.leadTtc << "\",";

        if (p.hasLeadBox) {
            ss << "\"leadBox\":[" << p.leadBox.x << "," << p.leadBox.y << "," << p.leadBox.width << "," << p.leadBox.height << "],";
        } else {
            ss << "\"leadBox\":null,";
        }

        ss << "\"hzY\":" << p.horizonY << ","
           << "\"vpX\":" << p.vanishingPointX << ","
           << "\"pitch\":" << p.pitchDeg << ",";

        // Drivable carpet polygon
        ss << "\"poly\":[";
        for (size_t i = 0; i < p.drivablePoly.size(); ++i) {
            if (i > 0) ss << ",";
            ss << "[" << p.drivablePoly[i].x << "," << p.drivablePoly[i].y << "]";
        }
        ss << "],";

        // Left and Right lane lines
        ss << "\"leftLane\":[";
        for (size_t i = 0; i < p.leftLaneLine.size(); ++i) {
            if (i > 0) ss << ",";
            ss << "[" << p.leftLaneLine[i].x << "," << p.leftLaneLine[i].y << "]";
        }
        ss << "],";

        ss << "\"rightLane\":[";
        for (size_t i = 0; i < p.rightLaneLine.size(); ++i) {
            if (i > 0) ss << ",";
            ss << "[" << p.rightLaneLine[i].x << "," << p.rightLaneLine[i].y << "]";
        }
        ss << "],";

        // Surrounding vehicles
        ss << "\"vehs\":[";
        bool firstV = true;
        for (const auto& v : p.allVehicles) {
            if (v.isLead) continue;
            if (!firstV) ss << ",";
            firstV = false;
            ss << "{"
               << "\"id\":" << v.trackId << ","
               << "\"box\":[" << v.box.x << "," << v.box.y << "," << v.box.width << "," << v.box.height << "],"
               << "\"dist\":" << v.dist << ","
               << "\"cutIn\":" << (v.isCutIn ? "true" : "false") << ","
               << "\"pos\":\"" << v.lanePos << "\""
               << "}";
        }
        ss << "]}";
        return ss.str();
    }

    // =====================================================================
    // RENDERING & OVERLAY
    // =====================================================================
    void draw_real_stream_overlay(cv::Mat& img, const PerceptionOutput& p, bool hasCam, const std::string& pipelineDesc, bool isVideoTest) {
        int w = img.cols;
        int h = img.rows;

        // 1. Phủ màu thảm làn đường thông minh (Intelligent Lane Carpet)
        if (p.drivablePoly.size() >= 4) {
            cv::Scalar carpetColor;
            cv::Scalar lineColor;
            if (p.alertLevel == 2) {
                carpetColor = cv::Scalar(0, 0, 220); // Đỏ cảnh báo lệch làn
                lineColor = cv::Scalar(0, 0, 255);
            } else if (p.alertLevel == 1) {
                carpetColor = cv::Scalar(0, 165, 255); // Cam bám mép
                lineColor = cv::Scalar(0, 215, 255);
            } else {
                carpetColor = cv::Scalar(0, 190, 80); // Lục an toàn
                lineColor = cv::Scalar(50, 255, 120);
            }

            cv::Rect roi = cv::boundingRect(p.drivablePoly) & cv::Rect(0, 0, w, h);
            if (roi.width > 0 && roi.height > 0) {
                cv::Mat imgRoi = img(roi);
                cv::Mat carpetRoi = cv::Mat::zeros(roi.size(), img.type());
                std::vector<cv::Point> shiftedPoly;
                shiftedPoly.reserve(p.drivablePoly.size());
                for (const auto& pt : p.drivablePoly) {
                    shiftedPoly.push_back(cv::Point(pt.x - roi.x, pt.y - roi.y));
                }
                std::vector<std::vector<cv::Point>> polys = { shiftedPoly };
                cv::fillPoly(carpetRoi, polys, carpetColor);
                cv::addWeighted(imgRoi, 1.0, carpetRoi, 0.22, 0, imgRoi);
            }

            if (p.leftLaneLine.size() == 2 && p.rightLaneLine.size() == 2) {
                cv::line(img, p.leftLaneLine[0], p.leftLaneLine[1], lineColor, 3, cv::LINE_AA);
                cv::line(img, p.rightLaneLine[0], p.rightLaneLine[1], lineColor, 3, cv::LINE_AA);
            }
        }

        // 1.5. Hiển thị Đường chân trời (Horizon Line) & Điểm tụ (Vanishing Point)
        if (p.hasHorizon || p.horizonY > 0) {
            int yh = static_cast<int>(p.horizonY);
            int vpx = (p.vanishingPointX > 0) ? static_cast<int>(p.vanishingPointX) : (w / 2);
            if (yh >= static_cast<int>(h * 0.20) && yh <= static_cast<int>(h * 0.75)) {
                // Vạch nét đứt đường chân trời màu vàng/cyan ADAS
                int dash = 14, gap = 8;
                for (int x = 0; x < w; x += dash + gap) {
                    if (std::abs(x - vpx) < 28) continue; // Chừa khoảng trống cho tâm ngắm điểm tụ
                    int x2 = std::min(w - 1, x + dash);
                    cv::line(img, cv::Point(x, yh), cv::Point(x2, yh), cv::Scalar(0, 215, 255), 1, cv::LINE_AA);
                }

                // Điểm tụ Vanishing Point (Tâm ngắm ADAS Reticle [ + ])
                int r_sz = 9;
                cv::line(img, cv::Point(vpx - r_sz, yh), cv::Point(vpx + r_sz, yh), cv::Scalar(0, 240, 255), 1, cv::LINE_AA);
                cv::line(img, cv::Point(vpx, yh - r_sz), cv::Point(vpx, yh + r_sz), cv::Scalar(0, 240, 255), 1, cv::LINE_AA);
                cv::circle(img, cv::Point(vpx, yh), 2, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);

                // Nhãn thông số góc Pitch & cao độ chân trời
                char hz_txt[48];
                snprintf(hz_txt, sizeof(hz_txt), "HORIZON: Y=%d | PITCH: %+.1f*", yh, p.pitchDeg);
                int baseline = 0;
                cv::Size hz_sz = cv::getTextSize(hz_txt, cv::FONT_HERSHEY_SIMPLEX, 0.35, 1, &baseline);
                int tag_x = std::min(w - hz_sz.width - 12, std::max(10, vpx + 14));
                cv::putText(img, hz_txt, cv::Point(tag_x, yh - 5),
                            cv::FONT_HERSHEY_SIMPLEX, 0.35, cv::Scalar(0, 220, 255), 1, cv::LINE_AA);
            }
        }

        // 2. Vệt quỹ đạo chuyển động (Motion Trail)
        for (const auto& veh : p.allVehicles) {
            if (veh.trail.size() >= 2) {
                cv::Scalar tCol = veh.isLead ?
                    ((p.threatLevel == 2) ? cv::Scalar(0, 0, 255) : (p.threatLevel == 1 ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 120))) :
                    (veh.isCutIn ? cv::Scalar(0, 140, 255) : (veh.lanePos == "IN_LANE" ? cv::Scalar(0, 220, 255) : cv::Scalar(255, 185, 40)));

                for (size_t k = 1; k < veh.trail.size(); ++k) {
                    cv::line(img, veh.trail[k - 1], veh.trail[k], tCol, (k > veh.trail.size() / 2) ? 2 : 1, cv::LINE_AA);
                }
            }
        }

        // 3. Bounding box các phương tiện xung quanh & Track ID
        for (const auto& veh : p.allVehicles) {
            if (veh.isLead) continue; // Xe Lead vẽ riêng

            cv::Scalar boxCol = (veh.isCutIn) ? cv::Scalar(0, 140, 255) :
                               ((veh.lanePos == "IN_LANE") ? cv::Scalar(0, 220, 255) : cv::Scalar(255, 185, 40));
            cv::rectangle(img, veh.box, boxCol, (veh.isCutIn || veh.lanePos == "IN_LANE") ? 2 : 1);

            // Điểm tiếp đất
            cv::circle(img, cv::Point(veh.box.x + veh.box.width / 2, veh.box.y + veh.box.height), 3, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);

            char vtxt[64];
            if (veh.isCutIn) {
                snprintf(vtxt, sizeof(vtxt), "TẠT ĐẦU #%d: %.1fm", veh.trackId, veh.dist);
            } else if (veh.lanePos == "IN_LANE") {
                snprintf(vtxt, sizeof(vtxt), "CÙNG LÀN #%d: %.1fm", veh.trackId, veh.dist);
            } else {
                const char* pos = (veh.lanePos == "LEFT_LANE") ? "TRÁI" : ((veh.lanePos == "RIGHT_LANE") ? "PHẢI" : "XE");
                snprintf(vtxt, sizeof(vtxt), "#%d %s: %.1fm", veh.trackId, pos, veh.dist);
            }

            int baseline = 0;
            cv::Size tsz = cv::getTextSize(vtxt, cv::FONT_HERSHEY_SIMPLEX, 0.40, 1, &baseline);
            int label_y = std::max(tsz.height + 6, veh.box.y - 4);
            cv::rectangle(img, cv::Rect(veh.box.x, label_y - tsz.height - 4, tsz.width + 6, tsz.height + 4), cv::Scalar(15, 23, 42), cv::FILLED);
            cv::rectangle(img, cv::Rect(veh.box.x, label_y - tsz.height - 4, tsz.width + 6, tsz.height + 4), boxCol, 1);
            cv::putText(img, vtxt, cv::Point(veh.box.x + 3, label_y - 2), cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(230, 240, 255), 1, cv::LINE_AA);
        }

        // Bounding box XE DẪN ĐẦU (Lead Vehicle)
        if (p.hasLeadBox) {
            cv::Scalar boxCol = (p.threatLevel == 2) ? cv::Scalar(0, 0, 255) :
                               (p.threatLevel == 1) ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 255, 0);
            cv::Scalar tagBg = (p.threatLevel == 2) ? cv::Scalar(0, 0, 220) :
                              (p.threatLevel == 1) ? cv::Scalar(0, 140, 230) : cv::Scalar(0, 180, 50);

            cv::rectangle(img, p.leadBox, boxCol, 3);
            int corner_len = std::max(8, std::min(20, p.leadBox.width / 4));
            int bx = p.leadBox.x, by = p.leadBox.y, bw = p.leadBox.width, bh = p.leadBox.height;
            cv::line(img, {bx, by}, {bx + corner_len, by}, boxCol, 4);
            cv::line(img, {bx, by}, {bx, by + corner_len}, boxCol, 4);
            cv::line(img, {bx + bw, by}, {bx + bw - corner_len, by}, boxCol, 4);
            cv::line(img, {bx + bw, by}, {bx + bw, by + corner_len}, boxCol, 4);
            cv::line(img, {bx, by + bh}, {bx + corner_len, by + bh}, boxCol, 4);
            cv::line(img, {bx, by + bh}, {bx, by + bh - corner_len}, boxCol, 4);
            cv::line(img, {bx + bw, by + bh}, {bx + bw - corner_len, by + bh}, boxCol, 4);
            cv::line(img, {bx + bw, by + bh}, {bx + bw, by + bh - corner_len}, boxCol, 4);

            cv::circle(img, cv::Point(bx + bw / 2, by + bh), 4, cv::Scalar(0, 255, 255), -1, cv::LINE_AA);

            // Tia nối từ tâm xe mình tới xe dẫn đầu
            int ego_x = w / 2, ego_y = static_cast<int>(h * 0.85);
            cv::line(img, {ego_x, ego_y}, {bx + bw / 2, by + bh}, boxCol, 2, cv::LINE_AA);

            char lead_txt[96];
            std::string ttc_txt = (p.leadTtc != "--") ? (" | TTC: " + p.leadTtc) : "";
            snprintf(lead_txt, sizeof(lead_txt), "LEAD #%d: %.1fm%s", p.leadTrackId, p.leadDist, ttc_txt.c_str());

            int baseline = 0;
            cv::Size tsz = cv::getTextSize(lead_txt, cv::FONT_HERSHEY_SIMPLEX, 0.48, 2, &baseline);
            int label_y = std::max(tsz.height + 8, p.leadBox.y - 8);
            cv::rectangle(img, cv::Rect(p.leadBox.x, label_y - tsz.height - 6, tsz.width + 10, tsz.height + 6), tagBg, cv::FILLED);
            cv::putText(img, lead_txt, cv::Point(p.leadBox.x + 5, label_y - 2), cv::FONT_HERSHEY_SIMPLEX, 0.48, cv::Scalar(255, 255, 255), 2, cv::LINE_AA);
        }

        // 4. Widget Telemetry Radar mini ở góc trên bên phải
        int gw = 250, gh = 96;
        int gx = w - gw - 16, gy = 36;
        if (gx > 0 && gy + gh < h) {
            cv::Rect gRect(gx, gy, gw, gh);
            cv::Mat gRoi = img(gRect);
            cv::Mat gOverlay(gRect.size(), img.type(), cv::Scalar(15, 23, 42));
            cv::addWeighted(gRoi, 0.25, gOverlay, 0.75, 0, gRoi);
            cv::rectangle(img, gRect, cv::Scalar(248, 189, 56), 1);

            cv::putText(img, "ADAS TELEMETRY RADAR", cv::Point(gx + 10, gy + 17),
                        cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(248, 189, 56), 1, cv::LINE_AA);

            cv::Scalar ldwCol = (p.alertLevel == 0) ? cv::Scalar(120, 255, 0) : ((p.alertLevel == 1) ? cv::Scalar(0, 215, 255) : cv::Scalar(0, 0, 255));
            std::string off_text = "Lech tam: " + p.laneOffset;
            cv::putText(img, off_text, cv::Point(gx + 10, gy + 38),
                        cv::FONT_HERSHEY_SIMPLEX, 0.42, ldwCol, 1, cv::LINE_AA);

            cv::Scalar fcwCol = (p.threatLevel == 0) ? cv::Scalar(120, 255, 0) : ((p.threatLevel == 1) ? cv::Scalar(0, 165, 255) : cv::Scalar(0, 0, 255));
            char fcw_text[64];
            if (p.hasLead) {
                std::string ttc_s = (p.leadTtc != "--") ? (" | TTC: " + p.leadTtc) : "";
                snprintf(fcw_text, sizeof(fcw_text), "Xe #%d: %.1fm%s", p.leadTrackId, p.leadDist, ttc_s.c_str());
            } else {
                fcwCol = cv::Scalar(184, 163, 148);
                snprintf(fcw_text, sizeof(fcw_text), "Xe truoc: -- (Trong lan)");
            }
            cv::putText(img, fcw_text, cv::Point(gx + 10, gy + 58),
                        cv::FONT_HERSHEY_SIMPLEX, 0.42, fcwCol, 1, cv::LINE_AA);

            char hz_info[64];
            snprintf(hz_info, sizeof(hz_info), "Pitch: %+.1f* | Chan troi: %d", p.pitchDeg, static_cast<int>(p.horizonY));
            cv::putText(img, hz_info, cv::Point(gx + 10, gy + 78),
                        cv::FONT_HERSHEY_SIMPLEX, 0.40, cv::Scalar(0, 220, 255), 1, cv::LINE_AA);
        }

        // 5. Thanh OSD Telemetry đỉnh màn hình
        cv::rectangle(img, cv::Rect(0, 0, w, 28), cv::Scalar(15, 20, 30), cv::FILLED);
        char osd[256];
        const char* onnx_tag = p.onnxActive ? " | AI:ON" : " | AI:OFF";
        cv::Scalar onnx_dot_col = p.onnxActive ? cv::Scalar(0, 230, 118) : cv::Scalar(80, 80, 80);
        cv::circle(img, cv::Point(w - 20, 14), 5, onnx_dot_col, -1);

        if (isVideoTest) {
            snprintf(osd, sizeof(osd), "[VIDEO TEST] | %.1f FPS | %d km/h | %s | %s | %s%s",
                     p.fps, p.speed, p.laneOffset.c_str(), p.warningText.c_str(), p.envLighting.c_str(), onnx_tag);
            cv::putText(img, osd, cv::Point(16, 19), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(0, 229, 255), 1, cv::LINE_AA);
        } else if (hasCam) {
            snprintf(osd, sizeof(osd), "[LIVE CAM] | %.1f FPS | %d km/h | %s | %s | %s%s",
                     p.fps, p.speed, p.laneOffset.c_str(), p.warningText.c_str(), p.envLighting.c_str(), onnx_tag);
            cv::putText(img, osd, cv::Point(16, 19), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(0, 230, 118), 1, cv::LINE_AA);
        } else {
            snprintf(osd, sizeof(osd), "[SIMULATION] | %.1f FPS | SPI 3.5\": HUD%s", p.fps, onnx_tag);
            cv::putText(img, osd, cv::Point(16, 19), cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(50, 180, 255), 1, cv::LINE_AA);
        }

        // 6. Thanh HUD Telemetry đáy màn hình
        int bar_h = 24;
        cv::Rect bottomBar(0, h - bar_h, w, bar_h);
        cv::Mat bRoi = img(bottomBar);
        cv::Mat bOverlay(bottomBar.size(), img.type(), cv::Scalar(11, 15, 25));
        cv::addWeighted(bRoi, 0.20, bOverlay, 0.80, 0, bRoi);

        char bottomInfo[128];
        snprintf(bottomInfo, sizeof(bottomInfo), "FRAME: #%d | YOLOPv2 MULTI-OBJECT ADAS | AS: %s (%d/255)",
                 m_frameCounter, p.envLighting.c_str(), p.envBrightness);
        cv::putText(img, bottomInfo, cv::Point(10, h - 7),
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(241, 245, 249), 1, cv::LINE_AA);

        const char* legend = "LUC: Lan xe | TRACK ID & TTC: Da theo vet";
        int b_base = 0;
        cv::Size legSz = cv::getTextSize(legend, cv::FONT_HERSHEY_SIMPLEX, 0.36, 1, &b_base);
        cv::putText(img, legend, cv::Point(w - legSz.width - 12, h - 7),
                    cv::FONT_HERSHEY_SIMPLEX, 0.36, cv::Scalar(148, 163, 184), 1, cv::LINE_AA);
    }

    cv::Mat generateSimulationFrame(int tick, double speed, double dist) {
        cv::Mat img(480, 640, CV_8UC3, cv::Scalar(30, 32, 35));
        cv::rectangle(img, cv::Rect(0, 0, 640, 220), cv::Scalar(65, 55, 45), cv::FILLED);

        std::vector<cv::Point> road_pts = {
            cv::Point(280, 220), cv::Point(360, 220), cv::Point(600, 480), cv::Point(40, 480)
        };
        std::vector<std::vector<cv::Point>> r_poly = { road_pts };
        cv::fillPoly(img, r_poly, cv::Scalar(42, 45, 48));

        int offset = (tick * 6) % 80;
        for (int y = 230 + offset; y < 480; y += 80) {
            int dash_h = std::min(40, 480 - y);
            cv::rectangle(img, cv::Rect(318, y, 4, dash_h), cv::Scalar(240, 240, 240), cv::FILLED);
        }
        return img;
    }

    cv::Mat generateVideoNoticeFrame() {
        cv::Mat img(480, 640, CV_8UC3, cv::Scalar(15, 20, 28));
        cv::rectangle(img, cv::Rect(20, 20, 600, 440), cv::Scalar(30, 41, 59), 2);

        cv::putText(img, "[ CHE DO TEST VIDEO AI ]", cv::Point(170, 180), cv::FONT_HERSHEY_SIMPLEX, 0.70, cv::Scalar(0, 229, 255), 2, cv::LINE_AA);
        cv::putText(img, "CHUA CO VIDEO TEST HOAC DANG TAI LEN...", cv::Point(110, 230), cv::FONT_HERSHEY_SIMPLEX, 0.50, cv::Scalar(240, 240, 240), 1, cv::LINE_AA);
        cv::putText(img, "-> Chon hoac keo tha file video (.mp4) vao o ben phai", cv::Point(90, 275), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(0, 230, 118), 1, cv::LINE_AA);
        cv::putText(img, "-> Hoac bam nut [Webcam] de quay lai camera truc tiep", cv::Point(90, 310), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(255, 179, 0), 1, cv::LINE_AA);
        return img;
    }

    // =====================================================================
    // MEMBER VARIABLES
    // =====================================================================
    AdasController* m_ctrl;
    FrameProvider*  m_provider;
    std::string     m_source;
    std::atomic<bool> m_running;
    int             m_frameCounter;
    MjpegServer     m_mjpegServer;

    // Source switching
    std::mutex      m_srcMtx;
    std::string     m_pendingSource;
    std::shared_ptr<std::promise<bool>> m_pendingPromise;
    std::atomic<bool> m_sourceChanged;
    bool            m_isTestVideo;
    std::string     m_currentVideoPath;
    std::atomic<bool> m_probingCamera{false};

    // ONNX Deep Path
    std::string     m_modelPath;
    int             m_onnxCadence;
    std::thread     m_onnxThread;
    std::atomic<bool> m_onnxReady;
    std::atomic<bool> m_onnxBusy;
    OnnxFrameQueue<cv::Mat> m_onnxQueue;

    // Sensor Fusion Cache (ONNX → Fast Path)
    std::mutex      m_fusionMtx;
    cv::Mat         m_cachedLaneMask;
    cv::Mat         m_cachedDaMask;
    std::vector<VehicleDetection> m_cachedVehicles;
    int             m_cachedOnnxAge = 999;
    double          m_cachedOnnxMs = 0.0;
    uint64_t        m_cachedOnnxSeq = 0;
    uint64_t        m_lastProcessedOnnxSeq = 0;

    // Cached lane result for smooth 30 FPS display
    double          m_lastOffsetM = 0.0;
    int             m_lastAlertLevel = 0;
    std::string     m_lastStatus = "NORMAL";
    std::string     m_lastText = "GIU LAN TOT";
    std::vector<cv::Point> m_lastPoly;
    std::vector<cv::Point> m_lastLeftLine;
    std::vector<cv::Point> m_lastRightLine;

    // Tracker & Lane Processor modules (Cơ chế ADAS Pro)
    MultiVehicleTrackerCpp m_vehicleTracker;
    LaneProcessorCpp       m_laneProcessor;
    HorizonDetector        m_horizonDetector;
    FastVehicleDetector    m_fastVehicleDetector;

    // EMA Smoothing & Tracking
    double          m_smoothLeftX;
    double          m_smoothRightX;
    double          m_smoothLeadDist;
    double          m_lastDisplayedDist = -1.0;
    cv::Rect        m_trackedLeadBox;
    int             m_leadLostCount = 999;
    bool            m_hasTrackedLead = false;
    // Automotive Grade Lead Vehicle State Machine
    int             m_lockedLeadTrackId = -1;
    int             m_lockedLeadLostFrames = 999;
    int             m_leadCandidateId = -1;
    int             m_leadCandidateFrames = 0;
    cv::Rect2f      m_smoothLeadBox2f{0, 0, 0, 0};
    std::deque<double> m_leadDistSamples;
    double          m_stableLeadDist = -1.0;
    double          m_displayedLeadDist = -1.0;
    int             m_lastRenderedLeadId = -1;
};

#endif // CAMERAWORKER_H
