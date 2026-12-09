#pragma once

#include "nanodet_engine.hpp"
#include "road_geometry.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <sstream>
#include <string>
#include <vector>

/**
 * =============================================================================
 * AI PIPELINE: NanoDet-Plus (vehicles) + scene geometry
 * =============================================================================
 * NanoDet runs inside step() at det_hz. Lanes are not a network: they come from
 * the classic marking mask on the fast thread (lane_detector.hpp).
 * The pipeline owns the geometry: calibrated horizon, hood line, night
 * detection. CameraWorker should use Result::horizon_y, Result::hood_y and
 * estimateDistance() everywhere instead of its own constants.
 *
 * Console: one status line per second (disable with Config::log_every_s = 0).
 * =============================================================================
 */
class DualEnginePipeline {
public:
  struct Config {
    NanoDetEngine::Config det;
    CameraCalibration calib; // or load with setCalibrationFile()
    double det_hz = 15.0;
    // Where the horizon sits inside the detector crop (fraction of crop height):
    // NanoDet only needs the road, a horizon near the top keeps the most road pixels.
    double det_horizon_pos = 0.08;
    bool det_far = [] { const char* e = getenv("ADAS_DET_FAR"); return !(e && e[0] == '0'); }();   // far inset on
    // ADAS_DET_FAR_ZOOM: input pixels per frame pixel inside the far inset when step() is given
    // the camera's native frame (2 = the inset is cut from the 1280 px frame 1:1, twice the
    // detail of the 640 px copy and half its width; 1 = the old behaviour). Clamped to the
    // native / working resolution ratio at run time.
    double det_far_zoom = [] { const char* e = getenv("ADAS_DET_FAR_ZOOM"); return e ? std::clamp(atof(e), 1.0, 4.0) : 2.0; }();
    int crop_quant_px = 8;
    int crop_hysteresis_px = 16;
    double night_luma_on = 55.0;  // mean luma of the road area
    double night_luma_off = 65.0; // hysteresis
    double log_every_s = 1.0;
    float det_conf_day = 0.30f;   // NanoDet-Plus scores are sigmoid probabilities
    float det_conf_night = 0.20f;
  };

  struct Result {
    std::vector<VehicleDetection>
        vehicles; // frame coords, box.cls = VehicleClass
    bool det_fresh = false;
    uint64_t det_seq = 0;
    double det_ms = 0.0;

    double horizon_y = 0.0; // from the calibration, frame rows
    bool horizon_trusted = false;
    int hood_y = 0; // frame rows
    bool night = false;
    double luma = 0.0;
    double cycle_ms = 0.0;
    bool simulated = false;
  };

  DualEnginePipeline() : DualEnginePipeline(Config{}) {}
  explicit DualEnginePipeline(const Config &cfg)
      : m_cfg(cfg), m_det(cfg.det) {
    std::printf("[DualEngine] det %s @%.0f Hz\n",
                m_det.usesRealModel() ? "MODEL" : (m_det.ready() ? "SIM" : "OFF"),
                cfg.det_hz);
    m_cfg.calib.print();
  }
  DualEnginePipeline(const DualEnginePipeline &) = delete;
  DualEnginePipeline &operator=(const DualEnginePipeline &) = delete;

  bool detReady() const { return m_det.ready(); }
  bool ready() const { return detReady(); }
  const CameraCalibration &calibration() const { return m_cfg.calib; }

  /** Call when the video source changes (camera <-> test video). */
  void setCalibration(const CameraCalibration &c) {
    m_cfg.calib = c;
    m_detCropY = -1;
    m_last = Result();
    m_cfg.calib.print();
  }
  /** Refine the calibration (AutoCalibrator) without resetting caches or crops. */
  void updateCalibration(const CameraCalibration &c) { m_cfg.calib = c; }

  /** Load <path>; on failure keep the current profile. Returns true if loaded.
   */
  bool setCalibrationFile(const std::string &path) {
    CameraCalibration c = m_cfg.calib;
    if (!CameraCalibration::load(path, c)) {
      std::printf("[Calib] %s not found, keeping %s\n", path.c_str(),
                  m_cfg.calib.source.c_str());
      return false;
    }
    setCalibration(c);
    return true;
  }

  /**
   * @param frame        BGR frame (the working resolution: geometry, boxes and masks are in its pixels)
   * @param full         optional: the same frame at the camera's native resolution (e.g. 1280x720
   *                     for a 640x360 `frame`). The detector's letterbox and far inset are cut from
   *                     it (NanoDetEngine::infer); empty = everything from `frame`.
   * @param raw_horizon  horizon from HorizonDetector (<= 0 if none)
   * @param raw_inliers  RANSAC support of that estimate (0 if unknown)
   */
  Result step(const cv::Mat &frame, const cv::Mat &full = cv::Mat(), double raw_horizon = -1.0,
              int raw_inliers = 0) {
    Result r = m_last;
    r.det_fresh = false;
    if (frame.empty())
      return r;
    // the native frame must be the same view, scaled: same aspect (within rounding), not smaller
    const bool haveFull = !full.empty() && full.type() == CV_8UC3 && full.cols > frame.cols &&
                          std::abs(double(full.cols) / full.rows - double(frame.cols) / frame.rows) < 0.02;
    const double hiK = haveFull ? double(full.cols) / frame.cols : 1.0;
    const float zoom = float(haveFull ? std::min(m_cfg.det_far_zoom, hiK) : 1.0);

    const auto t0 = clock::now();
    const int H = frame.rows, W = frame.cols;
    m_frameW = W;
    m_frameH = H;
    const int hood = std::clamp(int(m_cfg.calib.hood_y_ratio * H), 1, H);

    // ---- scene state: night + calibrated horizon ----------------------
    r.luma = roadLuma(frame, hood);
    m_night = m_night ? (r.luma < m_cfg.night_luma_off)
                      : (r.luma < m_cfg.night_luma_on);
    r.night = m_night;
    if (m_night != m_detNightMode) {          // night: lower detector threshold
      m_det.setConfThreshold(m_night ? m_cfg.det_conf_night : m_cfg.det_conf_day);
      m_detNightMode = m_night;
    }
    // ONE horizon source: the (auto-)calibration. The old per-frame gate lagged the
    // AutoCalibrator and fought with it; pitch bumps are handled by the trackers.
    (void)raw_horizon; (void)raw_inliers;
    r.horizon_y = m_cfg.calib.horizon_y_ratio * H;
    r.horizon_trusted = true;
    r.hood_y = hood;

    if (!ready()) {
      m_last = r;
      logStatus(r, t0);
      return r;
    }

    // ---- vehicles: on this thread, at det_hz ----------------------------
    if (detReady() && secondsSince(m_lastDetT, t0) * m_cfg.det_hz >= 1.0) {
      const cv::Rect crop =
          stableCrop(W, H, m_det.config().input_w, m_det.config().input_h,
                     r.horizon_y, m_cfg.det_horizon_pos, m_detCropY);
      // far inset: the letterbox padding under the scaled frame carries a native-resolution
      // window around the vanishing point (NanoDetEngine::infer): 60 m instead of ~40 m
      cv::Rect far;
      if (m_cfg.det_far) {
        // size in the input (free rows under the scaled frame), then in frame pixels (/ zoom)
        const int fhIn = std::min(m_det.freeRows(crop.width, crop.height), int(crop.height * zoom));
        const int fwIn = std::min(m_det.config().input_w, int(crop.width * zoom));
        const int fh = int(fhIn / zoom), fw = int(fwIn / zoom);
        if (fhIn >= 64 && fw < crop.width && fh > 0) {
          const int fx = std::clamp(int(std::lround(m_cfg.calib.vanish_x_ratio * W)) - fw / 2, 0, crop.width - fw);
          const int fy = std::clamp(int(std::lround(r.horizon_y)) - crop.y - int(0.6 * fh), 0, crop.height - fh);
          far = cv::Rect(fx, fy, fw, fh);
        }
      }
      cv::Mat hi;                                  // the crop at native resolution
      if (haveFull) {
        const cv::Rect hc = cv::Rect(int(std::lround(crop.x * hiK)), int(std::lround(crop.y * hiK)),
                                     int(std::lround(crop.width * hiK)), int(std::lround(crop.height * hiK))) &
                            cv::Rect(0, 0, full.cols, full.rows);
        if (hc.width > 0 && hc.height > 0) hi = full(hc);
      }
      double ms = 0.0;
      bool ok = false;
      auto dets = m_det.infer(frame(crop), &ms, &ok, far, hi, zoom);
      m_lastDetT = t0;
      if (ok) {
        std::vector<VehicleDetection> keep;
        keep.reserve(dets.size());
        for (auto &d : dets) {
          d.box.y1 += crop.y;
          d.box.y2 += crop.y;
          if (d.box.y1 >= hood)
            continue; // entirely in the bonnet area
          if (d.box.y2 <= r.horizon_y - 0.05 * H)
            continue; // above the horizon: not on our road
          keep.push_back(d);
        }
        r.vehicles = std::move(keep);
        r.det_fresh = true;
        r.det_seq = ++m_detSeq;
        r.det_ms = ms;
        r.simulated = !m_det.usesRealModel();
        ++m_detRuns;
      }
    }

    r.cycle_ms = secondsSince(t0, clock::now()) * 1000.0;
    m_last = r;
    logStatus(r, t0);
    return r;
  }

  /** Geometry for this frame: use it for lanes, tracking and distance. */
  RoadGeometry geometry(const Result &r) const {
    return RoadGeometry::make(m_cfg.calib, m_frameW, m_frameH, r.horizon_y,
                              r.hood_y);
  }

  /** Monocular range [m] (calibrated focal and horizon, class width prior). */
  double estimateDistance(const cv::Rect2f &box, int vehicle_class,
                          const Result &r) const {
    return geometry(r).estimateRange(box, vehicle_class);
  }

  /** Lane offset corrected for a camera mounted off the car centreline. */
  double correctLaneOffset(double offset_m) const {
    return offset_m - m_cfg.calib.camera_lateral_offset_m;
  }

private:
  using clock = std::chrono::steady_clock;
  Config m_cfg;
  NanoDetEngine m_det;

  Result m_last;
  bool m_night = false;
  bool m_detNightMode = false;
  uint64_t m_detSeq = 0;
  clock::time_point m_lastDetT{}, m_lastLogT{};
  int m_detCropY = -1;
  int m_detRuns = 0;
  int m_frameW = 640, m_frameH = 480;

  static double secondsSince(clock::time_point a, clock::time_point b) {
    if (a == clock::time_point{})
      return 1e9;
    return std::chrono::duration<double>(b - a).count();
  }

  // Mean luma of the road area (lower part of the frame, above the hood), on a
  // 32x16 thumbnail.
  static double roadLuma(const cv::Mat &bgr, int hood) {
    const int top = bgr.rows / 2;
    if (hood - top < 8)
      return 128.0;
    cv::Mat small;
    cv::resize(bgr(cv::Rect(0, top, bgr.cols, hood - top)), small,
               cv::Size(32, 16), 0, 0, cv::INTER_AREA);
    const cv::Scalar m = cv::mean(small);
    return 0.114 * m[0] + 0.587 * m[1] + 0.299 * m[2];
  }

  // Full-width crop with the model aspect; the horizon sits at `hpos` of the crop height.
  cv::Rect stableCrop(int W, int H, int in_w, int in_h, double horizon_y,
                      double hpos, int &cropY) const {
    const int ch =
        std::min(H, static_cast<int>(std::lround(double(W) * in_h / in_w)));
    const int q = std::max(1, m_cfg.crop_quant_px);
    int want = static_cast<int>(horizon_y - hpos * ch);
    want = std::clamp((want / q) * q, 0, H - ch);
    if (cropY < 0 || std::abs(want - cropY) > m_cfg.crop_hysteresis_px)
      cropY = want;
    cropY = std::clamp(cropY, 0, H - ch);
    return cv::Rect(0, cropY, W, ch);
  }

  void logStatus(const Result &r, clock::time_point now) {
    if (m_cfg.log_every_s <= 0)
      return;
    if (m_lastLogT == clock::time_point{}) {
      m_lastLogT = now;
      return;
    }
    const double dt = secondsSince(m_lastLogT, now);
    if (dt < m_cfg.log_every_s)
      return;
    std::printf(
        "[DualEngine] det %4.1f Hz %5.1f ms | "
        "horizon %5.1f (cal %5.1f, %s) hood %d | luma %5.1f %s | veh %zu%s\n",
        m_detRuns / dt, r.det_ms, r.horizon_y,
        m_cfg.calib.horizon_y_ratio * m_frameH,
        "auto-cal", r.hood_y, r.luma,
        r.night ? "NIGHT" : "day", r.vehicles.size(),
        r.simulated ? " [SIM]" : "");
    for (const auto &v : r.vehicles) {
      const cv::Rect2f b(v.box.x1, v.box.y1, v.box.x2 - v.box.x1,
                         v.box.y2 - v.box.y1);
      std::printf(
          "    %-9s conf %.2f  box [%4.0f %4.0f %4.0f %4.0f]  dist %5.1f m\n",
          vehicleClassName(v.box.cls), v.box.conf, b.x, b.y, b.width, b.height,
          estimateDistance(b, v.box.cls, r));
    }
    std::fflush(stdout);
    m_detRuns = 0;
    m_lastLogT = now;
  }
};

/* =============================================================================
 * INTEGRATION WITH CameraWorker (see lane_tracker.hpp / vehicle_tracker.hpp)
 * =============================================================================
 *   Deep path (cores 2+3):
 *     auto r = pipe.step(frame, m_horizonHint.load(), m_horizonInliers.load());
 *     lock(m_fusionMtx): copy r (vehicles only if det_fresh),
 *                        m_cachedResult = r (geometry fields are always fresh)
 *
 *   Fast path, EVERY frame (t = steady clock seconds):
 *     RoadGeometry g = pipe.geometry(cached);
 *     m_lanes.predict(t);
 *     m_lanes.update(laneMarkingMask(frame, g), true, g);   // classic marking mask
 *     LaneOutput lo = m_lanes.output(g, t, turnLeft, turnRight);
 *     m_vehicles.step(t, detFreshSinceLastFrame ? &cached.vehicles : nullptr, g, lo, egoSpeedMps);   // egoSpeedMps = -1 in video mode
 *     const LeadOutput& ld = m_vehicles.lead();
 *
 *   PerceptionOutput: laneStatus/laneText/alertLevel/laneOffset <- lo,
 *     leftLaneLine/rightLaneLine/drivablePoly <- lo.left_img / right_img / drivable_img,
 *     hasLead/leadDist/leadBox/leadTrackId <- ld.lead, threatLevel = max(ld.fcw_level, lo.alert_level),
 *     warningText = ld.fcw_level ? ld.fcw_text : lo.text, allVehicles <- m_vehicles view.
 *   Delete LaneProcessorCpp, MultiVehicleTrackerCpp and the lead state machine /
 *   distance EMA + median + deadband in applyOnnxFusion: the trackers replace them.
 * ============================================================================= */
