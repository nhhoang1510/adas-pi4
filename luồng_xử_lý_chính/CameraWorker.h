#ifndef CAMERAWORKER_H
#define CAMERAWORKER_H

#include <QThread>
#include <QString>
#include <QMetaObject>
#include <opencv2/opencv.hpp>
#include <vector>
#include <array>
#include <set>
#include <ctime>
#include <cstdlib>
#include <map>
#include <cstdio>
#include <cstdint>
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
#include <utility>
#include <thread>
#include <queue>
#include <condition_variable>
#include <cstring>
#include <unistd.h>
#include <fcntl.h>
#include <sched.h>
#include <pthread.h>
#include <sys/ioctl.h>
#include <linux/videodev2.h>
#include "AdasController.h"
#include "FrameProvider.h"
#include "MjpegServer.hpp"
#include "dual_engine_pipeline.hpp"
#include "fast_vehicle_detector.hpp"
#include "lane_detector.hpp"
#include "detection_filter.hpp"
#include "vehicle_tracker.hpp"
#include "auto_calibrator.hpp"
#include "calibration_manager.hpp"
#include "box_flow.hpp"
#include "beeper.hpp"
#include "ego_motion.hpp"
#include "obd_reader.hpp"
#include <sys/stat.h>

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

/**
 * Ego motion (ego_motion.hpp: two pyramidal LK passes a frame, ~15-20 ms on the Pi) on its own
 * thread, so the fast path only hands the small grey frame over and reads the newest result
 * (one frame late). One pending job: when the thread is still busy the older pending frame is
 * replaced (EgoMotion copes with the longer dt). reset() drops the state and whatever is in flight.
 */
class EgoWorker {
public:
    ~EgoWorker() { stop(); }
    void start(const std::vector<int>& cores) {
        if (m_thread.joinable()) return;
        m_stop = false;
        m_thread = std::thread([this, cores] {
            adas_pin_to_cores(cores);
            pthread_setname_np(pthread_self(), "adas-ego");
            loop();
        });
    }
    void stop() {
        { std::lock_guard<std::mutex> lk(m_mtx); m_stop = true; }
        m_cv.notify_all();
        if (m_thread.joinable()) m_thread.join();
    }
    bool running() const { return m_thread.joinable(); }
    /** gray: nobody writes into it afterwards (FrameHistory's small copy), so it is shared */
    void submit(double t, const cv::Mat& gray, double scale, const RoadGeometry& g, const std::vector<cv::Rect>& boxes, double ext_mps) {
        {
            std::lock_guard<std::mutex> lk(m_mtx);
            if (m_has) ++m_dropped;
            m_job = Job{t, gray, scale, g, boxes, ext_mps};
            m_has = true;
        }
        m_cv.notify_one();
    }
    void reset() {
        std::lock_guard<std::mutex> lk(m_mtx);
        ++m_gen; m_has = false; m_out = EgoOutput();
    }
    EgoOutput latest() { std::lock_guard<std::mutex> lk(m_mtx); return m_out; }
    /** mean time of one update [ms] and frames replaced before the thread took them, since the last call */
    std::pair<double, int> takeStats() {
        std::lock_guard<std::mutex> lk(m_mtx);
        const std::pair<double, int> r{m_n ? m_ms / m_n : 0.0, m_dropped};
        m_ms = 0.0; m_n = 0; m_dropped = 0;
        return r;
    }

private:
    struct Job { double t; cv::Mat gray; double scale; RoadGeometry g; std::vector<cv::Rect> boxes; double ext; };
    void loop() {
        uint64_t gen = 0;
        for (;;) {
            Job j;
            {
                std::unique_lock<std::mutex> lk(m_mtx);
                m_cv.wait(lk, [this] { return m_stop || m_has; });
                if (m_stop) return;
                j = std::move(m_job); m_has = false;
                if (gen != m_gen) { gen = m_gen; m_ego.reset(); }
            }
            const auto t0 = std::chrono::steady_clock::now();
            const EgoOutput e = m_ego.update(j.t, j.gray, j.scale, j.g, j.boxes, j.ext);
            const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            std::lock_guard<std::mutex> lk(m_mtx);
            m_ms += ms; ++m_n;
            if (gen == m_gen) m_out = e;            // a reset meanwhile: this result is of the old source
        }
    }
    EgoMotion m_ego;                                // worker thread only
    std::thread m_thread;
    std::mutex m_mtx;
    std::condition_variable m_cv;
    Job m_job;
    bool m_has = false, m_stop = false;
    uint64_t m_gen = 0;
    EgoOutput m_out;
    double m_ms = 0.0; int m_n = 0, m_dropped = 0;
};

/** Model file `dir/base.onnx`, or its INT8 version `dir/base_int8.onnx` when that exists and
 *  ADAS_INT8 is not "0" (static QDQ, tools/quant_int8.py: ~1.8-2x faster on the Pi 4). Empty
 *  when neither is readable. */
inline std::string adas_model_file(const std::string& dir, const std::string& base) {
    const char* e = getenv("ADAS_INT8");
    const std::string q = dir + "/" + base + "_int8.onnx", f = dir + "/" + base + ".onnx";
    if (!(e && e[0] == '0') && access(q.c_str(), R_OK) == 0) return q;
    return access(f.c_str(), R_OK) == 0 ? f : std::string();
}
inline bool adas_is_int8(const std::string& path) {
    return path.size() > 10 && path.compare(path.size() - 10, 10, "_int8.onnx") == 0;
}

/** ncnn pair `dir/base[_int8].ncnn.param` + `.bin`, {} when absent.
 *  ncnn's own INT8 quantizes activations per layer, so it loses detections the ORT QDQ model keeps
 *  (test_chuan.mp4, x86: 398 boxes vs 471); the float ncnn model matches ORT FP32 (491 vs 506) and
 *  still beats it on time, so float is the default here. ADAS_NCNN_INT8=1 picks the INT8 one,
 *  ADAS_NCNN=0 turns the ncnn path off and leaves the engines on ONNX Runtime. */
inline std::pair<std::string, std::string> adas_ncnn_model(const std::string& dir, const std::string& base) {
    const char* off = getenv("ADAS_NCNN");
    if (off && off[0] == '0') return {};
    const char* i8 = getenv("ADAS_NCNN_INT8");
    const bool want_int8 = i8 && i8[0] == '1';
    for (int pass = want_int8 ? 0 : 1; pass < 2; ++pass) {
        const std::string stem = dir + "/" + base + (pass == 0 ? "_int8" : "") + ".ncnn";
        const std::string pa = stem + ".param", bi = stem + ".bin";
        if (access(pa.c_str(), R_OK) == 0 && access(bi.c_str(), R_OK) == 0) return {pa, bi};
    }
    return {};
}

inline void adas_pin_to_core(int core) {
    adas_pin_to_cores({core});
}

// Core list from the environment ("2,3"), `def` when unset or invalid
inline std::vector<int> adas_env_cores(const char* name, std::vector<int> def) {
    const char* e = getenv(name);
    if (!e || !*e) return def;
    std::vector<int> v;
    for (const char* p = e; *p;) {
        char* end = nullptr;
        const long c = strtol(p, &end, 10);
        if (end == p) break;
        if (c >= 0 && c <= 3) v.push_back(int(c));
        p = *end ? end + 1 : end;
    }
    return v.empty() ? def : v;
}

static inline int64_t nowNs() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

struct DetectedVehicle {
    cv::Rect box;
    float conf = 0.0f;
    int cls = 0;
    double dist = -1.0;
    bool isLead = false;
    int trackId = 0;
    std::string lanePos = "IN_LANE"; // "IN_LANE", "RIGHT_LANE", "LEFT_LANE", "CUT_IN"
    double vRel = 0.0;
    bool isCutIn = false;
    bool inPath = false;
    double x = 0.0;          // lateral centre [m], camera frame (bird's-eye view)
    double widthM = 1.8;
    std::vector<cv::Point> trail;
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
    double leadConf = 0.0;
    int inLaneVehicles = 0;
    int speedLimit = 60;
    int leadTrackId = 0;

    // Visual geometry for live stream overlay
    std::vector<cv::Point> drivablePoly;
    std::vector<cv::Point> leftLaneLine;
    std::vector<cv::Point> rightLaneLine;
    int alertLevel = 0;
    int roadShape = 0;            // 0 straight, -1 bends left, +1 bends right
    double curveRadius = 0.0;
    // ego motion from the camera (ego_motion.hpp): yaw rate, turn state, predicted path
    bool egoValid = false;
    double yawRate = 0.0;         // deg/s, + = turning right
    int egoTurn = 0;              // -1 turning left, 0 no, +1 turning right
    double pathCurv = 0.0;        // 1/m of the predicted path, + = bends right
    double roadBend = 0.0;        // 1/m shown on the HUD: the lanes' curve, or the path while turning / without lanes
    std::vector<cv::Point> pathLeft, pathRight;   // predicted path edges (image px), car width
    double latVel = 0.0;          // m/s, + = drifting right
    double offsetM = 0.0;
    bool hasLane = false;
    bool hasLeadBox = false;
    cv::Rect leadBox;
    std::vector<DetectedVehicle> allVehicles;

    // Dynamic Horizon & Vanishing Point
    double horizonY = 240.0;
    double vanishingPointX = 320.0;
    double pitchDeg = 0.0;
    bool hasHorizon = false;
    std::string horizonSource = "CALIBRATED";
    std::string calibText = "CALIB 0%";         // on-road self calibration status (HUD)
    double calibProgress = 0.0;                 // 0..1
    bool calibrated = false;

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
/** ADAS_DUMP_DIR: every ADAS_DUMP_EVERY-th frame is saved as a JPEG (with the overlay: lanes,
 *  horizon, vehicles + range) by this thread, so the fast path only pays for the drawing
 *  (~1 ms). The queue holds 8 frames; when the disk is slower than the camera, frames are skipped
 *  (counted in the log line), the loop is never stalled. */
class FrameDumper {
public:
    FrameDumper(const std::string& dir, int quality) : m_dir(dir), m_q({cv::IMWRITE_JPEG_QUALITY, quality}) {
        m_thread = std::thread([this] { loop(); });
    }
    ~FrameDumper() {
        { std::lock_guard<std::mutex> lk(m_mtx); m_run = false; }
        m_cv.notify_all();
        if (m_thread.joinable()) m_thread.join();
        std::printf("[Dump] %s: %ld anh da luu, %ld bo qua\n", m_dir.c_str(), m_written, m_dropped);
    }
    void push(long index, cv::Mat img) {
        std::lock_guard<std::mutex> lk(m_mtx);
        if (m_queue.size() >= 8) { ++m_dropped; return; }
        m_queue.emplace_back(index, std::move(img));
        m_cv.notify_one();
    }
private:
    void loop() {
        pthread_setname_np(pthread_self(), "adas-dump");
        for (;;) {
            std::pair<long, cv::Mat> item;
            {
                std::unique_lock<std::mutex> lk(m_mtx);
                m_cv.wait(lk, [&] { return !m_run || !m_queue.empty(); });
                if (m_queue.empty()) { if (!m_run) return; continue; }
                item = std::move(m_queue.front()); m_queue.pop_front();
            }
            char name[64]; std::snprintf(name, sizeof(name), "/frame_%06ld.jpg", item.first);
            if (cv::imwrite(m_dir + name, item.second, m_q)) ++m_written;
        }
    }
    std::string m_dir;
    std::vector<int> m_q;
    std::thread m_thread;
    std::mutex m_mtx;
    std::condition_variable m_cv;
    std::deque<std::pair<long, cv::Mat>> m_queue;
    bool m_run = true;
    long m_written = 0, m_dropped = 0;
};

/** One frame for the AI thread: the 640 px working copy (geometry, boxes) and, when the camera is
 *  larger, the native frame (vehicle detector's letterbox + far inset are cut from it). */
struct AiJob {
    cv::Mat frame;
    cv::Mat full;
};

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
//   Core 2+3: ONNX thread - Deep Path (NanoDet, cache kết quả)
//   Fusion: Merge kết quả ONNX cache vào fast path output mỗi frame
// =========================================================================
// Snapshot trạng thái HUD gửi 1 lần mỗi frame thay vì 14 invokeMethod riêng biệt
struct HudState {
    double fps; int speed; QString laneStatus, laneOffset, laneText;
    int threat; QString warning; bool hasLead; double leadDist, leadConf;
    int inLane; double horizonY, pitch;
    QString sourceState; bool aiHealthy;
    QString obdState;               // ObdReader state name
    int calibProgress;              // 0..100 while self-calibrating, -1 = calibrated
    double roadBend;                // 1/m, + = the road / path bends right
};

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
    {
        loadVehicle();
    }

    // -------------------------------------------------------------------------
    // Vehicle settings (touch page on the HUD, web dashboard): camera -> front bumper and body
    // width. Kept in a small JSON file; read by the worker loop every frame (atomics).
    //   front offset: the lead distance shown and the FCW levels are the gap in front of the
    //                 bumper (range from the camera minus this). 0 = range from the camera.
    //   width:        the lane tracker's margins to the lines (drift / departure).
    // -------------------------------------------------------------------------
    Q_INVOKABLE double frontOffset() const { return m_frontOffM.load(); }
    Q_INVOKABLE double carWidth() const { return m_carWidthM.load(); }
    /** The dimensions have been saved at least once (else the HUD shows its setup pages first). */
    Q_INVOKABLE bool vehicleConfigured() const { return m_vehicleSet.load(); }
    /** Set and save both. False when the file could not be written (the values still apply
     *  until the app restarts). */
    Q_INVOKABLE bool setVehicle(double frontOffsetM, double carWidthM) {
        m_frontOffM.store(std::clamp(frontOffsetM, 0.0, 4.0));
        m_carWidthM.store(std::clamp(carWidthM, 1.2, 2.6));
        m_vehicleSet.store(true);
        return saveVehicle();
    }
    // Options of the settings page (qml/SettingsPage.qml), kept in the same file.
    Q_INVOKABLE bool soundOn() const { return m_optSound.load(); }
    Q_INVOKABLE bool laneWarnOn() const { return m_optLaneWarn.load(); }
    Q_INVOKABLE bool setSoundOn(bool on) { m_optSound.store(on); return saveVehicle(); }
    Q_INVOKABLE bool setLaneWarnOn(bool on) { m_optLaneWarn.store(on); return saveVehicle(); }
    /** Start the camera self-calibration again (same as the web page's reset); done on the worker thread. */
    Q_INVOKABLE void recalibrate() { m_calibResetReq.store(true); }
    static std::string vehiclePath() {
        const char* e = getenv("ADAS_VEHICLE_CFG");
        return (e && *e) ? e : "/var/lib/adas/vehicle.json";
    }
    void loadVehicle() {
        FILE* fp = std::fopen(vehiclePath().c_str(), "r");
        if (!fp) return;
        char buf[512]; const size_t n = std::fread(buf, 1, sizeof(buf) - 1, fp); buf[n] = 0; std::fclose(fp);
        const std::string s(buf);
        auto num = [&](const char* key, double lo, double hi, std::atomic<double>& dst) {
            const size_t p = s.find(std::string("\"") + key + "\"");
            const size_t c = p == std::string::npos ? p : s.find(':', p);
            if (c == std::string::npos) return;
            char* end = nullptr; const double v = std::strtod(s.c_str() + c + 1, &end);
            if (end != s.c_str() + c + 1) dst.store(std::clamp(v, lo, hi));
        };
        num("camera_front_offset_m", 0.0, 4.0, m_frontOffM);
        num("car_width_m", 1.2, 2.6, m_carWidthM);
        // the dimensions were saved if their keys are there (the options alone do not count)
        m_vehicleSet.store(s.find("\"camera_front_offset_m\"") != std::string::npos && s.find("\"vehicle_set\": 0") == std::string::npos);
        std::atomic<double> on{1.0};
        num("sound_on", 0.0, 1.0, on); m_optSound.store(on.load() >= 0.5);
        on.store(1.0); num("lane_warning_on", 0.0, 1.0, on); m_optLaneWarn.store(on.load() >= 0.5);
        std::printf("[Vehicle] %s: camera->bumper %.2f m, width %.2f m\n", vehiclePath().c_str(), m_frontOffM.load(), m_carWidthM.load());
    }
    bool saveVehicle() const {   // atomic: tmp + fsync + rename, like the calibration
        const std::string path = vehiclePath(), tmp = path + ".tmp";
        FILE* fp = std::fopen(tmp.c_str(), "w");
        if (!fp) return false;
        std::fprintf(fp, "{\n  \"camera_front_offset_m\": %.2f,\n  \"car_width_m\": %.2f,\n  \"vehicle_set\": %d,\n  \"sound_on\": %d,\n  \"lane_warning_on\": %d\n}\n",
                     m_frontOffM.load(), m_carWidthM.load(), m_vehicleSet.load() ? 1 : 0, m_optSound.load() ? 1 : 0, m_optLaneWarn.load() ? 1 : 0);
        std::fflush(fp); fsync(fileno(fp)); std::fclose(fp);
        return std::rename(tmp.c_str(), path.c_str()) == 0;
    }

    // FIX 4: requestStop báo hiệu an toàn, không gọi join / double-stop từ main thread
    void requestStop() {
        m_running = false;
        m_onnxQueue.set_done();
    }

    void stop() {
        requestStop();
        wait();
    }

    bool isHealthy() const {
        const int64_t t = nowNs();
        const bool loopAlive = t - m_lastLoopNs.load(std::memory_order_relaxed) < 2000000000LL;
        const int64_t lastAi = m_onnxLastResultNs.load(std::memory_order_relaxed);
        const bool aiAlive = !m_onnxReady.load() || lastAi == 0 ||
                             t - lastAi < 10000000000LL;
        return loopAlive && aiAlive;
    }
    bool isAiHealthy() const { return m_aiHealthy; }

    // Vehicle signals from the CAN/OBD/GPS reader (any thread). kph < 0 = unknown.
    void setEgoSpeedKph(double kph) { m_egoSpeedMps.store(kph < 0 ? -1.0 : kph / 3.6); }
    void setTurnSignals(bool left, bool right) { m_turnLeft.store(left); m_turnRight.store(right); }
    // The car's speed belongs to the live camera only: a test video was recorded at another speed
    // (a parked car would even report 0 km/h and block its calibration).
    double egoMps() const { return m_isTestVideo ? -1.0 : m_egoSpeedMps.load(std::memory_order_relaxed); }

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
        // ADAS_FAST_CORES (default 1): the fast path's cores. With more than one, OpenCV's worker
        // threads (ADAS_CV_THREADS) inherit them and share the per-frame work.
        {
            const std::vector<int> fc = adas_env_cores("ADAS_FAST_CORES", {1});
            adas_pin_to_cores(fc);
            std::string l; for (int c : fc) l += (l.empty() ? "" : "+") + std::to_string(c);
            qInfo("[CameraWorker] Fast Path pinned to Core %s", l.c_str());
        }
        pthread_setname_np(pthread_self(), "adas-fast");
        // ADAS_CV_THREADS: OpenCV's own worker threads (0 = none: every cv:: call stays on the
        // calling thread, off the cores the AI thread uses)
        if (const char* e = getenv("ADAS_CV_THREADS")) cv::setNumThreads(std::max(0, atoi(e)));

        // Vehicle speed from an ELM327 (USB / rfcomm). Started here so its thread inherits core 1,
        // not the AI cores. No adapter -> it keeps looking every few seconds, speed stays unknown.
        m_obd.start([this](double kph) { setEgoSpeedKph(kph); });
        m_beeper.start();          // warning tones (beeper.hpp); silent without a sound device
        // Ego motion on its own thread (ADAS_EGO_THREAD=0: inside the fast path as before);
        // ADAS_EGO_CORES: its cores (default 3, shared with the detector: Pi 08/12/2026, loop 19 -> 27 FPS,
        // detector 98 -> 125 ms; on core 0 it fights the Qt renderer: 34 ms an update, 22.6 FPS)
        {
            const char* e = getenv("ADAS_EGO_THREAD");
            if (!(e && e[0] == '0')) {
                const std::vector<int> ec = adas_env_cores("ADAS_EGO_CORES", {3});
                m_egoWorker.start(ec);
                std::string l; for (int c : ec) l += (l.empty() ? "" : "+") + std::to_string(c);
                qInfo("[CameraWorker] Ego motion thread on Core %s", l.c_str());
            }
        }

        // Calibration of the initial source (before the AI thread reads it)
        loadCalibrationFor(!(m_source == "0" || m_source == "webcam"), m_source);

        // Khởi động ONNX Deep Path trên thread riêng (Core 2+3).
        // ADAS_CV_ONLY=1: no neural network at all - lanes from the classic marking mask
        // (filtering + perspective/BEV + vanishing point + Kalman smoothing), vehicles from
        // the under-vehicle-shadow / symmetry detector.
        // The calibration's hood sampling (optical flow, ~40 ms every 2nd frame on the Pi) on its own
        // low-priority thread (ADAS_HOOD_THREAD=0: inside the fast path as before); ADAS_HOOD_CORES: its cores.
        // Default core 1, the fast path's own: at nice 10 it runs in the time the fast path leaves free (Pi
        // 08/12/2026: frame 36 -> 17 ms, detector unchanged; on 0+2+3 the detector went 125 -> 173 ms)
        {
            const char* e = getenv("ADAS_HOOD_THREAD");
            if (!(e && e[0] == '0')) m_calMgr.startHoodThread(adas_env_cores("ADAS_HOOD_CORES", {1}));
        }
        if (m_cvOnly) qInfo("[CameraWorker] ADAS_CV_ONLY: khong dung deep learning (chi computer vision co dien)");
        else startOnnxThread();

        // Kết nối callback chuyển nguồn từ Web Dashboard
        m_mjpegServer.setSwitchSourceCallback([this](const std::string& src) {
            return this->switchSource(src);
        });
        // the dashboard's "camera -> front of the car" slider: the same value as the HUD page
        m_mjpegServer.setGetFrontOffsetCallback([this]() { return m_frontOffM.load(); });
        m_mjpegServer.setFrontOffsetCallback([this](double m) { return setVehicle(m, m_carWidthM.load()); });

        // Khởi động HTTP Live Streamer & Video Test Studio trên cổng 8080
        m_mjpegServer.start(8080);

        cv::VideoCapture cap;
        std::string active_pipeline;
        bool has_cam = false;

        if (m_source == "0" || m_source == "webcam") {
            has_cam = autoFindAndOpenGStreamer(cap, active_pipeline);
            m_mjpegServer.setCurrentSource("camera");
        } else {
            // a file: the same opener as a dashboard switch (hardware decode + size caps on the Pi);
            // anything else (URL, device path): OpenCV's own backends
            has_cam = tryOpenVideoFile(cap, m_source) || cap.open(m_source, cv::CAP_GSTREAMER) || cap.open(m_source);
            if (has_cam) {
                active_pipeline = m_source;
                m_isTestVideo = true;
                m_videoFps = 0.0;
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
        int loopErrors = 0;             // consecutive iterations that threw
        auto next_video_frame_time = std::chrono::steady_clock::now();

        while (m_running.load()) {
            m_lastLoopNs.store(nowNs(), std::memory_order_relaxed);
            // One bad frame (OpenCV/ORT exception) is dropped instead of ending the process; a
            // fault that repeats is handled by onLoopError (reset state, reopen the camera)
            try {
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
                        loadCalibrationFor(false, "");
                        switch_ok = has_cam;
                        qInfo("[CameraWorker] Da chuyen sang Webcam GStreamer (status: %d)", switch_ok);
                    } else {
                        cap.release();
                        std::string vpath = targetSrc;
                        if (vpath.rfind("video:", 0) == 0) vpath = vpath.substr(6);
                        if (tryOpenVideoFile(cap, vpath)) {
                            m_isTestVideo = true;
                            m_videoFps = 0.0;
                            has_cam = true;
                            active_pipeline = "Test Video (" + vpath + ")";
                            m_mjpegServer.setCurrentSource("video");
                            prev_gray.release();
                            estimated_speed = 0.0;
                            resetSmoothState();
                            loadCalibrationFor(true, vpath);
                            switch_ok = true;
                            qInfo("[CameraWorker] Da mo video test AI thanh cong: %s", vpath.c_str());
                        } else {
                            qWarning("[CameraWorker] Khong the mo video: %s -> Quay ve camera/simulation", vpath.c_str());
                            m_isTestVideo = false;
                            has_cam = autoFindAndOpenGStreamer(cap, active_pipeline);
                            m_mjpegServer.setCurrentSource("camera");
                            resetSmoothState();
                            loadCalibrationFor(false, "");
                            switch_ok = false;
                        }
                    }

                    if (targetProm) {
                        try { targetProm->set_value(switch_ok); } catch (...) {}
                    }
                }

                if (m_mjpegServer.takeCalibReset() || m_calibResetReq.exchange(false)) resetCalibration();

                int64 t_frame_start = cv::getTickCount();
                const auto tp0 = std::chrono::steady_clock::now();
                cv::Mat full;               // native-resolution frame (empty: source is 640 px wide / ADAS_FULL_RES=0)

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
                                sim_tick = 0;               // re-probe every 2 s again, not every 20 s
                            }
                            msleep(10);
                            continue;
                        }
                    }
                    fail_count = 0;
                    if (!m_isTestVideo) m_hadCamera = true;
                    if (m_isTestVideo) skipVideoFrames(cap);

                    // Working copy 640 px wide for lanes, tracking, HUD and the web stream: ONE INTER_AREA
                    // resize per frame (~2-3 ms on the Pi for 1280x720; the area filter is the right one
                    // for a 2:1 reduction, INTER_LINEAR aliased). The native frame stays in `full` for the
                    // vehicle detector's far inset (ADAS_FULL_RES=0: dropped).
                    if (!raw_frame.empty() && raw_frame.cols > 640) {
                        int target_w = 640;
                        int target_h = static_cast<int>(std::round(raw_frame.rows * (640.0 / raw_frame.cols)));
                        if (target_h % 2 != 0) target_h--;
                        cv::Mat resized;
                        cv::resize(raw_frame, resized, cv::Size(target_w, target_h), 0, 0, cv::INTER_AREA);
                        frame = resized;
                        if (m_fullRes) full = raw_frame;      // read() filled a fresh buffer: shared, never written
                    } else {
                        frame = raw_frame;
                    }

                } else {
                    frame = m_simulateNoCam ? generateSimulationFrame(sim_tick, 52.0, 4.0)
                                            : generateNoCameraFrame(m_hadCamera);
                    ++sim_tick;

                    // Điều tiết nhịp phát simulation chuẩn xác 30 FPS không giật lag
                    auto now_sim = std::chrono::steady_clock::now();
                    if (now_sim < next_video_frame_time) {
                        std::this_thread::sleep_until(next_video_frame_time);
                    } else if (now_sim - next_video_frame_time > std::chrono::milliseconds(100)) {
                        next_video_frame_time = now_sim;
                    }
                    next_video_frame_time += std::chrono::milliseconds(33);

                    // Dò tìm camera nền bất đồng bộ (trên thread riêng để KHÔNG BAO GIỜ làm đơ video).
                    // 30 s đầu dò mỗi 2 s: lúc boot nhanh app có thể chạy trước khi udev tạo /dev/video*;
                    // sau đó mỗi 20 s như cũ.
                    const int probe_every = sim_tick < 900 ? 60 : 600;
                    if (sim_tick % probe_every == 0 && !m_probingCamera.load()) {
                        m_probingCamera.store(true);
                        std::thread([this]() {
                            cv::VideoCapture probeCap;
                            std::string probePipe;
                            bool found = false;
                            try {
                                found = autoFindAndOpenGStreamer(probeCap, probePipe);
                            } catch (...) {}                        // a failed probe is just "no camera yet"
                            probeCap.release();                     // free the device before the real open
                            if (found && m_running.load()) {
                                std::lock_guard<std::mutex> lk(m_srcMtx);
                                m_pendingSource = "camera";         // was the pipeline description
                                m_sourceChanged.store(true);
                            }
                            m_probingCamera.store(false);
                        }).detach();
                    }
                }

                const auto tp1 = std::chrono::steady_clock::now();     // frame acquired
                m_secT = tp1;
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

                // No camera: no lanes, no vehicles, no warnings. Running the pipeline on a placeholder
                // frame would draw an invented road, warn about nothing and feed the calibration.
                PerceptionOutput perc;
                if (has_cam || m_simulateNoCam) {
                    // One grey copy of the working frame for every consumer on this thread (lighting,
                    // marking mask, optical-flow history, calibration, classic detector): made once here
                    // (~0.3 ms) instead of once per consumer.
                    cv::Mat gray;
                    cv::cvtColor(frame, gray, cv::COLOR_BGR2GRAY);
                    sec(0);

                    // 1. FAST PATH: OpenCV LDW + FCW mỗi frame (~8-12ms trên Pi4)
                    std::vector<VehicleDetection> fast_dets;
                    perc = processFrameFastPath(frame, gray, current_fps,
                                                prev_gray, estimated_speed,
                                                fast_dets);

                    sec(1);
                    // 2. DEEP PATH: Đẩy frame vào ONNX nền khi ONNX thread sẵn sàng (Non-blocking, không bao giờ nghẽn Fast Path)
                    //    The working copy is cloned (it is reused below); the native frame is a fresh
                    //    buffer from read() and is only shared.
                    if (m_onnxReady.load(std::memory_order_relaxed) && !m_onnxBusy.load(std::memory_order_relaxed)) {
                        m_onnxBusy.store(true, std::memory_order_relaxed);
                        m_onnxFrame.store(m_frameCounter, std::memory_order_relaxed);   // detections refer to this frame
                        m_onnxQueue.push(AiJob{frame.clone(), full});
                    }

                    sec(2);
                    // 3. TRACKING: LaneTracker + VehicleTracker + LDW/FCW (every frame)
                    applyTracking(perc, frame, gray, fast_dets);
                } else {
                    perc = noCameraOutput(current_fps);
                }
                const auto tp2 = std::chrono::steady_clock::now();     // perception + tracking done
                sec(12);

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
                    if (webElapsedMs >= m_webPeriodMs) { // ADAS_WEB_FPS (30): the JPEG encode runs on the adas-jpeg thread
                        lastWebTime = nowWeb;
                        m_camState = has_cam ? (m_isTestVideo ? "video" : "live") : "none";   // dashboard CAM dot
                        std::string telemJson = formatTelemetryJson(perc, frame.cols, frame.rows);
                        // Truyền thẳng frame sạch + telemetry JSON (Zero CPU drawing overhead trên Pi4)
                        // Everything else (lanes, boxes, horizon, bird's-eye view) is drawn by the browser
                        // from the telemetry. "Mask làn" on the dashboard paints the fused lane mask
                        // (AI + classic, after the road gate) into the frame (ADAS_DEBUG_VIEW=0 disables).
                        if (m_debugView && m_mjpegServer.debugMask() && !m_lastLaneMaskDbg.empty() &&
                            m_lastLaneMaskDbg.size() == frame.size()) {
                            cv::Mat dbg = frame.clone();
                            dbg.setTo(cv::Scalar(0, 255, 0), m_lastLaneMaskDbg);
                            m_mjpegServer.setFrame(dbg, telemJson, perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                        } else {
                            m_mjpegServer.setFrame(frame, telemJson, perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                        }
                    } else {
                        m_mjpegServer.updateStatusOnly(perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                    }
                } else {
                    m_mjpegServer.updateStatusOnly(perc.fps, perc.leadDist, perc.speed, perc.speedLimit);
                }

                // 3. Cập nhật dữ liệu vào AdasController (Qt backend → Main.qml HUD)
                // FIX 6: Gửi 1 snapshot HudState duy nhất qua queued connection (giảm từ 420 events/s xuống 30 events/s)
                HudState s{
                    perc.fps, perc.speed,
                    QString::fromStdString(perc.laneStatus),
                    QString::fromStdString(perc.laneOffset),
                    QString::fromStdString(perc.laneText),
                    perc.threatLevel, QString::fromStdString(perc.warningText),
                    perc.hasLead, perc.leadDist, perc.leadConf,
                    perc.inLaneVehicles,
                    perc.horizonY, perc.pitchDeg,
                    has_cam ? (m_isTestVideo ? QStringLiteral("VIDEO_TEST") : QStringLiteral("LIVE"))
                            : m_hadCamera ? QStringLiteral("CAMERA_LOST") : QStringLiteral("NO_CAMERA"),
                    m_cvOnly || m_aiHealthy,        // CV-only runs no network: nothing to lose
                    QString::fromLatin1(m_obd.stateName()),
                    perc.calibrated ? -1 : static_cast<int>(std::round(perc.calibProgress * 100.0)),
                    perc.roadBend
                };
                QMetaObject::invokeMethod(m_ctrl, [c = m_ctrl, beep = &m_beeper, sndOn = m_optSound.load(), ldwOn = m_optLaneWarn.load(), s = std::move(s)] {
                    // tones: forward collision, lane departure (DEPARTURE_*), caution; the mute flag lives in the controller
                    beep->set(s.threat, ldwOn && s.laneStatus.startsWith(QLatin1String("DEPARTURE")) ? 2 : 0, !sndOn || c->soundMuted());
                    c->setFps(s.fps);                 c->setSpeed(s.speed);
                    c->setLaneStatus(s.laneStatus);   c->setLaneOffset(s.laneOffset);
                    c->setLaneText(s.laneText);       c->setThreatLevel(s.threat);
                    c->setWarningText(s.warning);     c->setHasLead(s.hasLead);
                    c->setLeadDist(s.leadDist);
                    c->setLeadConf(s.leadConf);       c->setInLaneVehicles(s.inLane);
                    c->setHorizonY(s.horizonY);       c->setPitchDeg(s.pitch);
                    c->setSourceState(s.sourceState); c->setAiHealthy(s.aiHealthy);
                    c->setObdState(s.obdState);     c->setCalibProgress(s.calibProgress);
                    c->setRoadBend(s.roadBend);
                }, Qt::QueuedConnection);

                emit frame_ready(m_frameCounter);

                // 4. ADAS_DUMP_DIR: save this frame (with the overlay) for offline review
                if (m_dumper && m_frameCounter % m_dumpEvery == 0) {
                    cv::Mat img;
                    if (m_dumpRaw) img = full.empty() ? frame.clone() : full;      // native frame, nothing drawn
                    else { img = frame.clone(); drawDumpOverlay(img, perc, current_fps); }
                    m_dumper->push(long(m_frameCounter), std::move(img));
                }
                {
                    const auto tp3 = std::chrono::steady_clock::now();
                    auto ms = [](auto a, auto b) { return std::chrono::duration<double, std::milli>(b - a).count(); };
                    m_prof[0] += ms(tp0, tp1); m_prof[1] += ms(tp1, tp2); m_prof[2] += ms(tp2, tp3); ++m_profN;
                    if (ms(m_profT, tp3) >= 2000.0) {
                        const std::pair<double, int> egoSt = m_egoWorker.takeStats();
                        int hoodRuns = 0, hoodSkip = 0; double hoodMs = 0.0;
                        m_calMgr.takeHoodStats(hoodRuns, hoodMs, hoodSkip);
                        std::printf("[Loop] %.1f FPS | read %.1f ms  perception %.1f ms (flow %.1f)  output(web+HUD) %.1f ms | AI %.0f ms/step, idle %.0f ms | ego thread %.1f ms, skipped %d | hood thread %.1f ms x%d, skipped %d\n",
                                    current_fps, m_prof[0] / m_profN, m_prof[1] / m_profN, m_flowMs / m_profN, m_prof[2] / m_profN, m_cachedOnnxMs, m_aiIdleMs.load(), egoSt.first, egoSt.second, hoodMs, hoodRuns, hoodSkip);
                        m_flowMs = 0;
                        std::fflush(stdout);
                        if (m_profSec) {
                            static const char* const nm[kSec] = {"gray", "light", "aiPush", "geom", "mask", "static", "laneUpd", "laneOut", "ego", "dets+carry", "vehicles", "calib", "rest"};
                            std::string l = "[Prof]";
                            for (int i = 0; i < kSec; ++i) { char b[40]; std::snprintf(b, sizeof(b), " %s %.1f", nm[i], m_sec[i] / m_profN); l += b; }
                            static const char* const cn[6] = {"hoodFlow", "hoodRows", "monitor", "width", "refine", "advance"};
                            l += " | calib:";
                            for (int i = 0; i < 6; ++i) { char b[40]; std::snprintf(b, sizeof(b), " %s %.1f", cn[i], m_calMgr.prof[i] / m_profN); l += b; m_calMgr.prof[i] = 0; }
                            std::printf("%s\n", l.c_str());
                        }
                        for (double& v : m_sec) v = 0;
                        m_prof[0] = m_prof[1] = m_prof[2] = 0; m_profN = 0; m_profT = tp3;
                    }
                }

                // Điều tiết nhịp phát video test đúng tốc độ thực: video <= 30 fps phát theo fps của nó,
                // video nhanh hơn (50/60 fps) xử lý 30 lần/s và bỏ bớt khung trong skipVideoFrames()
                if (m_isTestVideo) {
                    auto now_t = std::chrono::steady_clock::now();
                    if (next_video_frame_time == std::chrono::steady_clock::time_point{}) {
                        next_video_frame_time = now_t;
                    }
                    const double play_fps = m_videoFps > 0.0 ? std::min(m_videoFps, 30.0) : 30.0;
                    next_video_frame_time += std::chrono::microseconds(static_cast<int64_t>(1e6 / play_fps));
                    if (now_t < next_video_frame_time) {
                        std::this_thread::sleep_until(next_video_frame_time);
                    } else if (now_t - next_video_frame_time > std::chrono::milliseconds(100)) {
                        // Nếu hệ thống bị nghẽn > 100ms thì reset nhịp để không bị burst dồn dập
                        next_video_frame_time = now_t;
                    }
                }
            loopErrors = 0;
            } catch (const std::exception& ex) {
                if (onLoopError(ex.what(), loopErrors, has_cam, cap)) sim_tick = 0;
            } catch (...) {
                if (onLoopError("non-std exception", loopErrors, has_cam, cap)) sim_tick = 0;
            }
        }

        // FIX 4: Toàn bộ quy trình dọn dẹp thực thi tuần tự tại cuối luồng worker run()
        m_onnxQueue.set_done();
        if (m_onnxThread.joinable()) m_onnxThread.join();
        m_egoWorker.stop();
        m_calMgr.stopHoodThread();
        m_beeper.stop();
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
            for (int i = 0; i < 30; ++i) {              // up to ~0.6 s: a hardware decoder's first frame is slow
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

    /** The camera's own MJPEG modes (V4L2 VIDIOC_ENUM_FRAMESIZES / FRAMEINTERVALS): the largest
     *  frame that still streams at >= `minFps`, else the largest at >= 15 fps. Returns false when
     *  the device lists no MJPEG mode. The app then works with the camera's native frame, whatever
     *  it is (a C270 gives 1280x960 or 1280x720 at 30 fps), instead of a size chosen here. */
    static bool bestMjpegMode(const std::string& dev, int& w, int& h, int& fps, double minFps = 29.0) {
        int fd = ::open(dev.c_str(), O_RDWR | O_NONBLOCK);
        if (fd < 0) return false;
        struct Mode { int w, h; double fps; };
        std::vector<Mode> modes;
        struct v4l2_fmtdesc fmt; memset(&fmt, 0, sizeof(fmt));
        fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
        bool mjpeg = false;
        for (fmt.index = 0; ::ioctl(fd, VIDIOC_ENUM_FMT, &fmt) == 0; ++fmt.index)
            if (fmt.pixelformat == V4L2_PIX_FMT_MJPEG) mjpeg = true;
        if (mjpeg) {
            struct v4l2_frmsizeenum fs; memset(&fs, 0, sizeof(fs));
            fs.pixel_format = V4L2_PIX_FMT_MJPEG;
            for (fs.index = 0; ::ioctl(fd, VIDIOC_ENUM_FRAMESIZES, &fs) == 0; ++fs.index) {
                if (fs.type != V4L2_FRMSIZE_TYPE_DISCRETE) continue;
                double best = 0.0;
                struct v4l2_frmivalenum fi; memset(&fi, 0, sizeof(fi));
                fi.pixel_format = V4L2_PIX_FMT_MJPEG; fi.width = fs.discrete.width; fi.height = fs.discrete.height;
                for (fi.index = 0; ::ioctl(fd, VIDIOC_ENUM_FRAMEINTERVALS, &fi) == 0; ++fi.index) {
                    if (fi.type != V4L2_FRMIVAL_TYPE_DISCRETE || fi.discrete.numerator == 0) continue;
                    best = std::max(best, double(fi.discrete.denominator) / fi.discrete.numerator);
                }
                modes.push_back({int(fs.discrete.width), int(fs.discrete.height), best});
            }
        }
        ::close(fd);
        if (modes.empty()) return false;
        auto pick = [&](double fmin) -> const Mode* {
            const Mode* m = nullptr;
            for (const auto& x : modes)
                if (x.fps >= fmin && x.w <= 4096 && x.h <= 4096 && (!m || long(x.w) * x.h > long(m->w) * m->h)) m = &x;
            return m;
        };
        const Mode* m = pick(minFps);
        if (!m) m = pick(15.0);
        if (!m) return false;
        w = m->w; h = m->h; fps = int(m->fps + 0.5);
        std::string all;
        for (const auto& x : modes) all += " " + std::to_string(x.w) + "x" + std::to_string(x.h) + "@" + std::to_string(int(x.fps + 0.5));
        qInfo("[CameraWorker] %s MJPEG modes:%s -> dung %dx%d@%d", dev.c_str(), all.c_str(), w, h, fps);
        return true;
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
        // ADAS_DEC_CORES: cores of the camera / video decoder threads (they inherit the affinity
        // this thread has while the pipeline starts)
        struct AffinityScope {      // decoder threads must not inherit "core 1 only"
            AffinityScope() { adas_pin_to_cores(adas_env_cores("ADAS_DEC_CORES", {0, 1})); }
            ~AffinityScope() { adas_pin_to_cores(adas_env_cores("ADAS_FAST_CORES", {1})); }
        } affinityScope;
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

            // Pipeline 1: MJPEG at the camera's OWN largest ~30 fps mode (bestMjpegMode: a C270 lists
            // 1280x960 / 1280x720 at 30 fps; only MJPEG carries that over USB 2.0, YUYV 720p is
            // ~7.5 fps). ADAS_CAM_SIZE=WxH forces a size instead. Decoders in order of CPU cost: the
            // Pi 4 hardware JPEG decoder (v4l2jpegdec, same bcm2835-codec as v4l2h264dec) with ISP
            // colour conversion, the same with software colour conversion, then software jpegdec.
            int cw = m_camW, ch = m_camH, cfps = 30;
            if (cw <= 0 && !bestMjpegMode(dev, cw, ch, cfps)) { cw = 640; ch = 480; cfps = 30; }
            const std::string camSrc = "v4l2src device=" + dev + " do-timestamp=true ! ";
            const std::string camSink = "appsink drop=true max-buffers=1 sync=false";
            const std::string mjpg = "image/jpeg,width=" + std::to_string(cw) + ",height=" + std::to_string(ch) + ",framerate=" + std::to_string(cfps) + "/1 ! ";
            const char* decoders[] = {"v4l2jpegdec ! v4l2convert ! video/x-raw,format=BGR ! ",
                                      "v4l2jpegdec ! videoconvert ! video/x-raw,format=BGR ! ",
                                      "jpegdec ! videoconvert ! video/x-raw,format=BGR ! "};
            const char* decNames[] = {"MJPEG HW+ISP", "MJPEG HW", "MJPEG"};
            for (int i = 0; i < 3; ++i) {
                if (tryGStreamerPipeline(cap, camSrc + mjpg + decoders[i] + camSink, activePipeline,
                                         dev + " [GStreamer " + decNames[i] + " " + std::to_string(cw) + "x" + std::to_string(ch) + "]")) {
                    qInfo("[CameraWorker] GStreamer %s pipeline opened on %s (%dx%d@%d)", decNames[i], dev.c_str(), cw, ch, cfps);
                    return true;
                }
            }
            // the old default, for a camera without that MJPEG mode
            if (cw != 640 || ch != 480) {
                std::string pipe1 = camSrc + "image/jpeg,width=640,height=480,framerate=30/1 ! jpegdec ! videoconvert ! video/x-raw,format=BGR ! " + camSink;
                if (tryGStreamerPipeline(cap, pipe1, activePipeline, dev + " [GStreamer MJPEG 640x480]")) {
                    qInfo("[CameraWorker] GStreamer MJPEG 640x480 pipeline opened on %s", dev.c_str());
                    return true;
                }
            }

            // Pipeline 2: Raw YUYV qua GStreamer (640x480: the most USB 2.0 carries uncompressed at 30 fps)
            std::string pipe2 = camSrc +
                                "video/x-raw,width=640,height=480,framerate=30/1 ! "
                                "videoconvert ! video/x-raw,format=BGR ! " + camSink;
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

    // Video > 30 fps: chỉ xử lý ~30 khung/s nhưng vẫn đi hết thời gian thật của video,
    // nên bỏ qua (grab, không giải mã ra BGR) fps/30 - 1 khung sau mỗi khung đọc. 60 fps -> bỏ 1, 50 fps -> bỏ 2 trên 3.
    void skipVideoFrames(cv::VideoCapture& cap) {
        if (m_videoFps <= 0.0) {
            const double f = cap.get(cv::CAP_PROP_FPS);
            m_videoFps = (f >= 5.0 && f <= 240.0) ? f : 30.0;     // backend không báo fps -> coi như 30
            m_videoSkipAcc = 0.0;
            qInfo("[CameraWorker] Video %.2f fps -> xu ly %.0f khung/s", m_videoFps, std::min(m_videoFps, 30.0));
        }
        if (m_videoFps <= 31.0) return;
        m_videoSkipAcc += m_videoFps / 30.0 - 1.0;
        while (m_videoSkipAcc >= 1.0) {
            m_videoSkipAcc -= 1.0;
            if (!cap.grab()) break;                 // hết video: lần read() sau sẽ quay về đầu
        }
    }

    /** Width/height of the first video track of an MP4/MOV from its `tkhd` atom (16.16 fixed point),
     *  looked for in the first and last 8 MB of the file (phones write `moov` at the end). No decoder
     *  involved. False when not found. */
    static bool mp4VideoSize(const std::string& path, int& w, int& h) {
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) return false;
        std::fseek(f, 0, SEEK_END);
        const long size = std::ftell(f);
        const long chunk = 8L << 20;
        std::vector<unsigned char> buf;
        auto scan = [&](long from, long len) -> bool {
            if (from < 0) { len += from; from = 0; }
            if (len <= 0 || from >= size) return false;
            len = std::min(len, size - from);
            buf.resize(size_t(len));
            if (std::fseek(f, from, SEEK_SET) != 0 || std::fread(buf.data(), 1, size_t(len), f) != size_t(len)) return false;
            auto be32 = [&](size_t o) { return o + 4 <= buf.size() ? (uint32_t(buf[o]) << 24) | (uint32_t(buf[o + 1]) << 16) | (uint32_t(buf[o + 2]) << 8) | buf[o + 3] : 0u; };
            for (size_t i = 4; i + 8 < buf.size(); ++i) {
                if (buf[i] != 't' || buf[i + 1] != 'k' || buf[i + 2] != 'h' || buf[i + 3] != 'd') continue;
                const size_t body = i + 4;
                const int version = buf[body];
                const size_t ow = body + (version == 1 ? 88 : 76);        // after flags, times, id, duration, layer, volume, matrix
                const uint32_t tw = be32(ow) >> 16, th = be32(ow + 4) >> 16;
                if (tw >= 64 && tw <= 8192 && th >= 64 && th <= 8192) { w = int(tw); h = int(th); return true; }
            }
            return false;
        };
        const bool ok = scan(0, chunk) || (size > chunk && scan(size - chunk, chunk));
        std::fclose(f);
        return ok;
    }

    /** True when the first sample description (`stsd`) of an MP4/MOV names Motion JPEG ("jpeg",
     *  "mjpg", "mjpa"). Looked for in the first and last 8 MB, like mp4VideoSize(). */
    static bool mp4IsMjpeg(const std::string& path) {
        FILE* f = std::fopen(path.c_str(), "rb");
        if (!f) return false;
        std::fseek(f, 0, SEEK_END);
        const long size = std::ftell(f);
        const long chunk = std::min<long>(size, 8L << 20);
        bool mj = false;
        for (int pass = 0; pass < 2 && !mj; ++pass) {
            if (pass == 1 && size <= chunk) break;
            std::vector<unsigned char> buf(static_cast<size_t>(chunk));
            std::fseek(f, pass == 0 ? 0 : size - chunk, SEEK_SET);
            if (std::fread(buf.data(), 1, buf.size(), f) != buf.size()) break;
            for (size_t i = 0; i + 20 < buf.size(); ++i) {
                if (std::memcmp(&buf[i], "stsd", 4) != 0) continue;
                const char* cc = reinterpret_cast<const char*>(&buf[i + 16]);     // version/flags, count, entry size, fourcc
                mj = !std::memcmp(cc, "jpeg", 4) || !std::memcmp(cc, "mjpg", 4) || !std::memcmp(cc, "mjpa", 4) || !std::memcmp(cc, "MJPG", 4);
                pass = 2; break;
            }
        }
        std::fclose(f);
        return mj;
    }

    bool tryOpenVideoFile(cv::VideoCapture& cap, const std::string& vpath) {
        if (access(vpath.c_str(), R_OK) != 0) {
            qWarning("[CameraWorker] File video khong ton tai hoac khong the doc: %s", vpath.c_str());
            return false;
        }

        m_currentVideoPath = vpath;
        // GStreamer creates its streaming/decoder threads when the pipeline starts, and they
        // inherit THIS thread's affinity (core 1 only). A software H.264 decoder squeezed onto
        // the fast-path core is what limited the whole loop to ~5 FPS. Open with cores 0+1,
        // then pin the fast path back to core 1.
        struct AffinityScope {
            AffinityScope() { adas_pin_to_cores(adas_env_cores("ADAS_DEC_CORES", {0, 1})); }
            ~AffinityScope() { adas_pin_to_cores(adas_env_cores("ADAS_FAST_CORES", {1})); }
        } affinityScope;

        // Decode size: the video's own size (up to ADAS_VIDEO_MAX_W) when the native frame is used,
        // else 640 px wide as before. The ISP (v4l2convert) / videoscale does the scaling.
        int vw = 640, vh = 360;
        {
            int nw = 0, nh = 0;
            {
                cv::VideoCapture probe(vpath, cv::CAP_FFMPEG);      // header only, no decoding
                nw = int(probe.get(cv::CAP_PROP_FRAME_WIDTH)); nh = int(probe.get(cv::CAP_PROP_FRAME_HEIGHT));
            }
            if (nw < 64 || nh < 64) mp4VideoSize(vpath, nw, nh);  // OpenCV without FFmpeg (Yocto image)
            if (nw >= 64 && nh >= 64) {
                vw = std::min(nw, m_fullRes ? m_videoMaxW : 640);
                vh = int(std::lround(double(nh) * vw / nw)); vh -= vh % 2;
            } else {
                qWarning("[CameraWorker] Khong doc duoc kich thuoc video %s -> decode 640x360", vpath.c_str());
            }
        }
        const std::string vsz = "width=" + std::to_string(vw) + ",height=" + std::to_string(vh);
        qInfo("[CameraWorker] Video %s -> decode %dx%d%s", vpath.c_str(), vw, vh, vw > 640 ? " (khung goc cho bien bao / inset xa)" : "");
        const std::string src = "filesrc location=\"" + vpath + "\" ! qtdemux name=d d.video_0 ! h264parse ! ";
        const std::string sink = " ! appsink drop=false max-buffers=2 sync=false";

        // Motion JPEG in MP4/MOV (a test clip made like the webcam's stream): software jpegdec
        if (mp4IsMjpeg(vpath)) {
            const std::string p_mj = "filesrc location=\"" + vpath + "\" ! qtdemux name=d d.video_0 ! jpegdec ! videoscale method=0 ! video/x-raw," + vsz
                                   + " ! videoconvert n-threads=2 ! video/x-raw,format=BGR" + sink;
            if (tryGstVideoPipeline(cap, p_mj, "GStreamer SW MJPEG (jpegdec)")) return true;
        }

        // (1) Pi 4 hardware decoder is STATEFUL -> v4l2h264dec (v4l2slh264dec never works on a Pi 4),
        //     scaling + colour conversion in the ISP (v4l2convert): ~0 CPU
        //     Only with ADAS_VIDEO_HW=1: on the current image all three attempts fail ("Internal data
        //     stream error") and the tear-down of a failed v4l2 pipeline crashed the whole app
        //     (segfault) in most starts on a 640x368 video (Pi, 06/12/2026: 1 of 6 starts survived;
        //     6 of 6 on a 1280x720 one). The software decoder below is what every video ended up on.
        const char* hw = getenv("ADAS_VIDEO_HW");
        if (hw && hw[0] == '1') {
        if (tryGstVideoPipeline(cap, src + "v4l2h264dec ! v4l2convert ! video/x-raw,format=BGR," + vsz + "" + sink,
                                "GStreamer HW decode + ISP (v4l2h264dec/v4l2convert BGR)")) return true;
        if (tryGstVideoPipeline(cap, src + "v4l2h264dec ! v4l2convert ! video/x-raw,format=BGRx," + vsz + " ! videoconvert ! video/x-raw,format=BGR" + sink,
                                "GStreamer HW decode + ISP (BGRx)")) return true;
        if (tryGstVideoPipeline(cap, src + "v4l2h264dec ! videoscale method=0 ! video/x-raw," + vsz + " ! videoconvert ! video/x-raw,format=BGR" + sink,
                                "GStreamer HW decode + SW scale")) return true;
        }

        // (2) software fallback: 2 decoder threads, cheapest scaler
        std::string p_sw = src + "avdec_h264 max-threads=2 ! videoscale method=0 ! video/x-raw," + vsz + " ! videoconvert n-threads=2 ! video/x-raw,format=BGR" + sink;
        if (tryGstVideoPipeline(cap, p_sw, "GStreamer SW (avdec_h264) - transcode test videos to 640x360 for speed")) return true;

        std::string p_uri = "uridecodebin uri=\"file://" + vpath + "\" ! videoscale ! video/x-raw," + vsz + " ! videoconvert ! video/x-raw,format=BGR ! appsink drop=false max-buffers=2 sync=false";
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
    // CALIBRATION — one profile per source. The fast thread owns m_calib;
    // the deep thread receives a copy (DualEnginePipeline::setCalibration).
    // =====================================================================
    void loadCalibrationFor(bool isVideo, const std::string& videoPath) {
        CameraCalibration c;
        std::vector<std::string> candidates;
        std::string savePath;
        if (isVideo) {
            candidates.push_back(CameraCalibration::sidecarFor(videoPath));   // <video>.calib.json
            candidates.push_back("/opt/adas/calib/video_default.json");
            savePath = CameraCalibration::sidecarFor(videoPath);
        } else {
            const char* env = getenv("ADAS_CALIB");
            if (env && *env) candidates.push_back(env);
            const char* sp = getenv("ADAS_CALIB_SAVE");
            savePath = (sp && *sp) ? sp : "/var/lib/adas/calib/picam_auto.json";
            candidates.push_back(savePath);                               // previous on-road calibration
            candidates.push_back("/opt/adas/calib/picam.json");
        }
        bool loaded = false;
        for (const auto& p : candidates) {
            if (CameraCalibration::load(p, c)) { loaded = true; break; }
        }
        if (!loaded) qWarning(isVideo ? "[Calib] Video chua co file hieu chuan -> mac dinh; tu hieu chuan nhanh (~10-20 s)"
                                      : "[Calib] Khong tim thay file hieu chuan -> mac dinh; tu hieu chuan khi chay >30 km/h");
        if (!loaded) c.horizon_y_ratio = 0.45;       // neutral start; CalibrationManager takes over
        c.print();
        m_calib = c;

        // On-road self calibration: speed >= ADAS_CALIB_MIN_KPH (30), a few minutes of driving.
        // A test video has no speed source and is only seconds long: it gets the quick
        // geometry-only calibration (hood, vanishing point, height from the lane width) instead,
        // finished within ~2 loops of a 10 s clip and saved next to the video.
        auto envd = [](const char* k, double d) { const char* e = getenv(k); return (e && *e) ? atof(e) : d; };
        const bool quick = isVideo && envd("ADAS_CALIB_QUICK_VIDEO", 1.0) > 0;
        CalibrationManager::Params cp = quick ? CalibrationManager::Params::quickVideo() : CalibrationManager::Params();
        if (!quick) {
            cp.min_speed_kph = envd("ADAS_CALIB_MIN_KPH", 30.0);
            cp.required_s = envd("ADAS_CALIB_SECONDS", 180.0);
            cp.allow_no_speed = envd("ADAS_CALIB_NO_SPEED", 0.0) > 0;
            cp.estimate_lateral = envd("ADAS_CALIB_LATERAL", 1.0) > 0;
        }
        cp.lane_width_ref_m = envd("ADAS_LANE_WIDTH_REF", cp.lane_width_ref_m);
        // ADAS_HOOD=0.70: the hood / dashboard line as a fraction of the height, fixed. The automatic
        // estimate (rows that do not change while driving) is fooled by a glossy dashboard that
        // mirrors the moving scene (both dashcam test clips: 0.80-0.93H found, ~0.70H real).
        cp.hood_fixed = envd("ADAS_HOOD", -1.0);
        if (cp.hood_fixed > 0) {
            cp.hood_fixed = std::clamp(cp.hood_fixed, 0.3, 1.0);
            c.hood_y_ratio = cp.hood_fixed;
            m_calib.hood_y_ratio = cp.hood_fixed;          // the fast path's copy was taken above
            qInfo("[CalibMgr] capo co dinh ADAS_HOOD=%.3fH", cp.hood_fixed);
        }
        cp.save_path = savePath;
        m_calibSavePath = savePath;
        if (!isVideo) {                                       // make sure the directory exists
            const auto slash = savePath.find_last_of('/');
            if (slash != std::string::npos) {
                std::string dir;
                for (size_t i = 1; i <= slash; ++i)
                    if (savePath[i] == '/' || i == slash) { dir = savePath.substr(0, i); ::mkdir(dir.c_str(), 0755); }
            }
        }
        m_assumeSpeedMps = envd("ADAS_CALIB_ASSUME_KPH", -1.0) / 3.6;   // test videos only (no speed source)
        m_calMgr.setParams(cp);
        const bool forceRecal = envd("ADAS_CALIB_RESET", 0.0) > 0 || m_forceRecal;
        m_calMgr.begin(c, c.auto_calibrated == 1 && !forceRecal);
        qInfo("[CalibMgr] %s, save -> %s", (c.auto_calibrated == 1 && !forceRecal) ? "da hieu chuan (giam sat lech camera)"
                                                                                 : "bat dau tu hieu chuan", savePath.c_str());

        std::lock_guard<std::mutex> lk(m_calibMtx);
        m_pendingCalib = c;
        m_calibPending = true;
        m_calibSoft = false;
    }

    // Dashboard "Hiệu chuẩn lại": keep the saved file as <file>.bak, reload the defaults and
    // start the self calibration over (fast thread)
    void resetCalibration() {
        if (!m_calibSavePath.empty() && ::rename(m_calibSavePath.c_str(), (m_calibSavePath + ".bak").c_str()) == 0)
            qInfo("[Calib] Hieu chuan lai: %s -> .bak", m_calibSavePath.c_str());
        m_forceRecal = true;
        loadCalibrationFor(m_isTestVideo, m_currentVideoPath);
        m_forceRecal = false;
        m_lanes.reset();                 // geometry back to the defaults: same as a new calibration
        m_vehicles.reset();
        m_dispDist = -1.0;
    }

    // Apply a calibration produced by the CalibrationManager (fast thread)
    void applyAutoCalibration(const CameraCalibration& c) {
        m_calib = c;
        m_lanes.reset();                 // BEV geometry changed: re-acquire lanes
        m_vehicles.reset();              // ranges jump with the geometry: a kept track would show a fake closing speed
        m_dispDist = -1.0;
        std::lock_guard<std::mutex> lk(m_calibMtx);
        m_pendingCalib = c;
        m_calibPending = true;
        m_calibSoft = true;
    }

    // =====================================================================
    // ONNX DEEP PATH - Background Inference Thread (Core 2+3)
    // =====================================================================
    void startOnnxThread() {
        // m_modelPath (--model / ADAS_MODEL_PATH) is an optional extra model DIRECTORY that is
        // searched before the defaults. Legacy values ("option_b", "dual") are ignored.
        if (m_modelPath.empty()) {
            const char* env_model = getenv("ADAS_MODEL_PATH");
            if (env_model) m_modelPath = env_model;
        }
        struct stat st {};
        if (!m_modelPath.empty() && (stat(m_modelPath.c_str(), &st) != 0 || !S_ISDIR(st.st_mode))) {
            if (m_modelPath != "option_b" && m_modelPath != "dual")
                qWarning("[AI Engine] Model dir '%s' khong ton tai -> dung thu muc mac dinh", m_modelPath.c_str());
            m_modelPath.clear();
        }
        qInfo("[AI Engine] NanoDet-Plus, model dir: %s",
              m_modelPath.empty() ? "(mac dinh)" : m_modelPath.c_str());

        m_onnxQueue.reset();
        m_onnxThread = std::thread([this] { onnxInferLoop(); });
    }

    void onnxInferLoop() {
        // ADAS_AI_CORES: the vehicle detector's cores (default 2+3; core 0 = Qt renderer, JPEG, decoding,
        // core 1 = fast path)
        adas_pin_to_cores(adas_env_cores("ADAS_AI_CORES", {2, 3}));
        (void)!nice(5);
        pthread_setname_np(pthread_self(), "adas-ai");
        qInfo("[AI Engine] Deep Path thread started on Core 2+3");

        std::unique_ptr<DualEnginePipeline> dualEngine;
        {
            try {
                DualEnginePipeline::Config cfg;
                std::vector<std::string> dirs = {"/opt/adas/models", "../models", "models"};
                if (!m_modelPath.empty()) dirs.insert(dirs.begin(), m_modelPath);
                for (const auto& d : dirs) {
                    if (cfg.det.onnx_path.empty()) cfg.det.onnx_path = adas_model_file(d, "nanodet-plus-m_320");
                    if (cfg.det.param_path.empty()) {
                        auto nc = adas_ncnn_model(d, "nanodet-plus-m_320");
                        cfg.det.param_path = nc.first; cfg.det.bin_path = nc.second;
                    }
                }
                cfg.det.allow_simulation = false;
                // Model input size must match the exported ONNX. Smaller exports are much faster:
                //   ADAS_DET_SIZE=320x192   (NanoDet, ~40 % less than 320x320 on road crops)
                auto parseSize = [](const char* env, int& w, int& h) {
                    const char* v = getenv(env);
                    int a = 0, b = 0;
                    if (v && std::sscanf(v, "%dx%d", &a, &b) == 2 && a >= 64 && b >= 64 && a % 32 == 0 && b % 32 == 0) { w = a; h = b; }
                };
                // ADAS_DET_HZ: detector cap, ADAS_DET_THREADS: ONNX Runtime threads
                if (const char* e = getenv("ADAS_DET_HZ")) cfg.det_hz = std::max(0.5, atof(e));
                if (const char* e = getenv("ADAS_DET_THREADS")) cfg.det.num_threads = std::clamp(atoi(e), 1, 4);
                parseSize("ADAS_DET_SIZE", cfg.det.input_w, cfg.det.input_h);
                {
                    std::lock_guard<std::mutex> lk(m_calibMtx);
                    cfg.calib = m_pendingCalib;
                    m_calibPending = false;
                }
                dualEngine = std::make_unique<DualEnginePipeline>(cfg);
                m_onnxReady.store(dualEngine->ready());
                if (dualEngine->ready()) qInfo("[AI Engine] DualEngine ready (det %d)", dualEngine->detReady());
                else qWarning("[AI Engine] DualEngine: KHONG co model nao duoc nap -> chi chay fallback OpenCV");
            } catch (const std::exception& e) {
                qWarning("[AI Engine] DualEngine init error: %s", e.what());
                return;
            }
        }

        while (m_running.load()) {
            AiJob job;
            const auto tw = std::chrono::steady_clock::now();
            if (!m_onnxQueue.pop(job, 500)) continue;
            m_aiIdleMs.store(0.8 * m_aiIdleMs.load() + 0.2 * std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - tw).count());
            const int64_t frameNo = m_onnxFrame.load(std::memory_order_relaxed);
            try {
                if (dualEngine) {
                    {
                        std::lock_guard<std::mutex> lk(m_calibMtx);
                        if (m_calibPending) {
                            if (m_calibSoft) dualEngine->updateCalibration(m_pendingCalib);   // auto refinement
                            else dualEngine->setCalibration(m_pendingCalib);                  // source switch
                            m_calibPending = false;
                        }
                    }
                    // raw horizon from the image is not used: the pipeline gates to calibration
                    auto r = dualEngine->step(job.frame, job.full);
                    std::lock_guard<std::mutex> lk(m_fusionMtx);
                    if (r.det_fresh) {
                        m_cachedDetMs = r.det_ms;
                        m_cachedVehicles = std::move(r.vehicles);
                        m_cachedDetFrame = frameNo;
                        ++m_cachedDetSeq;
                    }
                    m_cachedHorizon = r.horizon_y;
                    m_cachedHood = r.hood_y;
                    m_cachedNight = r.night;
                    m_haveGeom = true;
                    m_cachedOnnxAge = 0;
                    m_cachedOnnxMs = r.cycle_ms;
                }
                m_onnxLastResultNs.store(nowNs(), std::memory_order_relaxed);
            } catch (const std::exception& e) {
                qWarning("[DeepPath] Infer error: %s", e.what());
            } catch (...) {
                qWarning("[DeepPath] Infer error (non-std exception)");
            }
            m_onnxBusy.store(false, std::memory_order_relaxed);
        }
        qInfo("[DeepPath] Deep Path thread stopped.");
    }

    // =====================================================================
    // FAST PATH (every frame): lighting + classic fallback detector only.
    // Lanes / vehicles / warnings are produced by applyTracking().
    // =====================================================================
    PerceptionOutput processFrameFastPath(const cv::Mat& frame, const cv::Mat& gray, double fps,
                                          cv::Mat& prev_gray, double& est_speed,
                                          std::vector<VehicleDetection>& out_fast_dets) {
        (void)prev_gray; (void)est_speed;
        PerceptionOutput out;
        out.fps = fps;
        const int w = frame.cols, h = frame.rows;

        cv::Mat grayL;
        cv::resize(gray, grayL, cv::Size(64, 36), 0, 0, cv::INTER_AREA);
        const int lightMean = static_cast<int>(cv::mean(grayL)[0]);
        if (lightMean < 65) out.envLighting = "Ban dem / Thieu sang";
        else if (lightMean > 185) out.envLighting = "Nang gat / Choi sang";
        else out.envLighting = "Ban ngay (Chuan)";
        out.envBrightness = lightMean;

        // Speed: only a REAL source (CAN/OBD/GPS via setEgoSpeedKph). No invented values:
        // the old video-mode "speed" was computed from the lead distance, and the live
        // "speed" from frame differences; both were meaningless.
        const double ego = egoMps();
        out.speed = ego >= 0 ? static_cast<int>(std::round(ego * 3.6)) : 0;

        // Classic CV detector only while the AI path is down (low confidence by design)
        if (!m_aiHealthy) {
            int left_x = static_cast<int>(w * 0.20), right_x = static_cast<int>(w * 0.80);
            if (m_lastLane.has_lane && !m_lastLane.left_img.empty() && !m_lastLane.right_img.empty()) {
                left_x = std::clamp(m_lastLane.left_img.front().x, 0, w - 1);
                right_x = std::clamp(m_lastLane.right_img.front().x, 0, w - 1);
            }
            const double hz = m_lastGeom.valid() ? m_lastGeom.vh : m_calib.horizon_y_ratio * h;
            out_fast_dets = m_fastVehicleDetector.detect(gray, hz, left_x, right_x);
            for (auto& d : out_fast_dets) d.box.conf = std::min(d.box.conf, 0.5f);
        }
        return out;
    }

    // =====================================================================
    // TRACKING + WARNINGS (every frame) — LaneTracker + VehicleTracker
    // =====================================================================
    // The detector result belongs to the frame the deep thread was given (~0.2 s ago on the
    // Pi): carry its boxes to this frame with optical flow (box_flow.hpp) before tracking
    void carryLateDetections(const cv::Mat& frame, std::vector<VehicleDetection>* lateDets, int64_t detFrame) {
        if (!m_flowOn || frame.empty()) return;
        const auto t0 = std::chrono::steady_clock::now();
        if (lateDets && detFrame >= 0) m_frameHist.carry(*lateDets, detFrame);
        m_flowMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
    }

    void applyTracking(PerceptionOutput& perc, const cv::Mat& frame, const cv::Mat& gray,
                       const std::vector<VehicleDetection>& fast_dets) {
        const int W = frame.cols, H = frame.rows;
        bool detFresh = false, haveGeom = false, night = false;
        std::vector<VehicleDetection> dets;
        int64_t detFrame = -1;                         // frame the detector saw (classic boxes: this one)
        double hz = 0.0;
        int hood = 0, age = 999;
        {
            std::lock_guard<std::mutex> lk(m_fusionMtx);
            age = ++m_cachedOnnxAge;
            m_aiHealthy = m_onnxReady.load() && age < kOnnxStaleFrames;
            if (m_cachedDetSeq != m_lastDetSeqUsed) {
                m_lastDetSeqUsed = m_cachedDetSeq;
                detFresh = true;
                dets = m_cachedVehicles;
                detFrame = m_cachedDetFrame;
            }
            haveGeom = m_haveGeom;
            hz = m_cachedHorizon;
            hood = m_cachedHood;
            night = m_cachedNight;
        }
        perc.onnxAge = age;
        perc.onnxActive = m_aiHealthy;
        {
            const double tn = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            m_detEvents += detFresh;
            if (m_rateT0 < 0) m_rateT0 = tn;
            if (tn - m_rateT0 >= 1.0) {
                m_detHz = m_detEvents / (tn - m_rateT0);
                m_detEvents = 0; m_rateT0 = tn;
                std::lock_guard<std::mutex> lk(m_fusionMtx);
                m_detMs = m_cachedDetMs;
            }
        }
        if (!haveGeom || hz <= 0) {
            hz = m_calib.horizon_y_ratio * H;
            hood = static_cast<int>(m_calib.hood_y_ratio * H);
        }
        const RoadGeometry g = RoadGeometry::make(m_calib, W, H, hz, hood);
        m_lastGeom = g;
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();

        // ---- lanes --------------------------------------------------------
        // Input = the classic marking mask, every frame (~0.5 ms): no lane network.
        sec(3);
        m_lanes.predict(t);
        cv::Mat calMask;
        {
            laneMarkingMask(gray, g, m_markMask, m_markGray, m_vehBoxes);   // grey in: no conversion inside
            sec(4);
            cv::Mat fused = m_markMask;
            m_staticFilter.apply(fused, m_staticMask, g, t,    // windscreen reflections etc.
                                 m_calMgr.status().state == CalibrationManager::State::Calibrated);
            sec(5);
            fused = m_staticMask;
            m_lanes.setGeometryCalibrated(m_calMgr.status().state == CalibrationManager::State::Calibrated);
            m_lanes.update(fused, true, g);
            sec(6);
            calMask = fused;                                // vanishing point / BEV flow samples for the CalibrationManager
            if (m_debugView) m_lastLaneMaskDbg = fused;     // refcounted; buffers are recreated, never shared writers
        }
        const LaneOutput lo = m_lanes.output(g, t, m_turnLeft.load(), m_turnRight.load());
        m_lastLane = lo;

        sec(7);
        // ---- ego motion: yaw rate from the scene flow, speed (OBD, else visual), predicted path
        {
            const auto t0 = std::chrono::steady_clock::now();
            m_frameHist.push(m_frameCounter, gray);
            EgoOutput e;
            if (m_egoWorker.running()) {
                e = m_egoWorker.latest();              // of the previous frame (the thread is working on this one)
                m_egoWorker.submit(t, m_frameHist.newest(), m_frameHist.scale(), g, m_vehBoxes, egoMps());
            } else {
                e = m_ego.update(t, m_frameHist.newest(), m_frameHist.scale(), g, m_vehBoxes, egoMps());
            }
            m_flowMs += std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
            m_lastEgo = e;
            perc.egoValid = e.valid;
            perc.yawRate = e.yawDegS();
            perc.egoTurn = e.turn;
            perc.pathCurv = e.curvature;
            // HUD bend: the lanes' own curve while they are seen and the car follows them; the
            // predicted path while turning (a junction has no lane lines to follow) or without lanes
            const bool lanesSeen = lo.has_lane && !lo.held;
            perc.roadBend = (e.turn != 0 || !lanesSeen) ? e.curvature
                          : lo.road_shape != 0 && lo.curve_radius_m > 0 ? lo.road_shape / lo.curve_radius_m : 0.0;   // median + hysteresis
            // The HUD lane lines must stand still (user, 2026-11-24): the raw bend flips between the
            // flow curvature and the lanes' curvature every time the lanes are held, so the lines
            // wobbled on the LCD. ADAS_HUD_BEND=0 (default): straight lines. ADAS_HUD_BEND=1: bend,
            // but through a 1.5 s low-pass and a dead band (|k| < 1/500 m -> straight).
            {
                static const int hudBendMode = [] { const char* v = getenv("ADAS_HUD_BEND"); return v ? atoi(v) : 0; }();
                if (hudBendMode <= 0) {
                    perc.roadBend = 0.0;
                } else {
                    const double dt = m_hudBendT > 0 ? std::clamp(t - m_hudBendT, 0.0, 0.5) : 1.0 / 30.0;
                    m_hudBendT = t;
                    m_hudBend += (1.0 - std::exp(-dt / 1.5)) * (perc.roadBend - m_hudBend);
                    perc.roadBend = std::abs(m_hudBend) < 0.002 ? 0.0 : m_hudBend;
                }
            }
            perc.pathLeft.clear(); perc.pathRight.clear();
            if (e.valid && (e.turn != 0 || !lanesSeen)) {
                const double len = e.speed_mps > 0 ? std::clamp(e.speed_mps * 3.0, 10.0, 40.0) : 25.0;   // ~3 s ahead
                const auto c = e.path(len, 0.5);
                for (size_t i = 1; i < c.size(); ++i) {
                    const double th = std::atan2(c[i].x - c[i - 1].x, c[i].y - c[i - 1].y);
                    const double hw = m_lanes.params().car_half_width_m;
                    for (int side = -1; side <= 1; side += 2) {
                        const double x = g.car_x + c[i].x + side * hw * std::cos(th), z = c[i].y - side * hw * std::sin(th);
                        if (z < g.nearZ()) continue;
                        const cv::Point2f q = g.toImage(x, z);
                        (side < 0 ? perc.pathLeft : perc.pathRight).emplace_back(cvRound(q.x), cvRound(q.y));
                    }
                }
            }
            m_vehicles.setPathCurvature(e.valid ? e.curvature : 0.0);
        }

        sec(8);
        perc.laneStatus = lo.status;
        perc.laneText = lo.text;
        perc.alertLevel = lo.alert_level;
        {
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2) << (lo.offset_m >= 0 ? "+" : "") << (lo.has_lane ? lo.offset_m : 0.0) << "m";
            perc.laneOffset = oss.str();
        }
        perc.leftLaneLine = lo.left_img;
        perc.rightLaneLine = lo.right_img;
        perc.drivablePoly = lo.drivable_img;
        perc.roadShape = lo.road_shape;
        perc.curveRadius = lo.curve_radius_m;
        perc.latVel = lo.lat_vel_mps;
        perc.offsetM = lo.offset_m;
        perc.hasLane = lo.has_lane;

        perc.horizonY = g.vh;
        perc.vanishingPointX = g.cx;
        perc.pitchDeg = std::atan2(g.vh - m_calib.horizon_y_ratio * H, g.f) * 180.0 / M_PI;
        perc.hasHorizon = true;
        perc.horizonSource = haveGeom ? "GATED" : "CALIBRATED";
        if (night) perc.envLighting = "Ban dem / Thieu sang";

        // ---- vehicles -----------------------------------------------------
        const std::vector<VehicleDetection>* in = nullptr;
        if (detFresh) {
            const bool logNow = t - m_lastDetLogT >= 2.0 && getenv("ADAS_DET_LOG");
            if (logNow) m_lastDetLogT = t;
            dets = filterDetections(dets, g, &m_detStats, logNow);   // hood, sky, aspect, size-vs-ground
            in = &dets;
            m_lastRawDets = dets;
            for (const auto& d : dets)                          // horizon + camera height from cars
                m_calMgr.addVehicle(cv::Rect2f(d.box.x1, d.box.y1, d.box.x2 - d.box.x1, d.box.y2 - d.box.y1),
                                     d.box.cls, H, g.hood);
        }
        else if (!m_aiHealthy && !fast_dets.empty()) {
            // classic shadow/symmetry boxes: the same geometric checks as the AI boxes (size vs
            // ground, sky, hood), and only on the road - our lane or the next one. Guardrail posts
            // and their shadows next to the shoulder pass the shadow test but sit > 1.5 lanes out.
            m_cvDets = filterDetections(fast_dets, g, &m_detStats, false);
            if (lo.has_lane) {
                const double centre = g.car_x - lo.offset_m, reach = 1.5 * lo.width_m;
                m_cvDets.erase(std::remove_if(m_cvDets.begin(), m_cvDets.end(), [&](const VehicleDetection& d) {
                    double x, z;
                    return !g.toGround(0.5 * (d.box.x1 + d.box.x2), d.box.y2, x, z) || std::abs(x - centre) > reach;
                }), m_cvDets.end());
            }
            in = &m_cvDets; m_lastRawDets = m_cvDets;
        }
        const double ego = egoMps();
        carryLateDetections(frame, in == &dets ? &dets : nullptr, detFrame);
        sec(9);
        const double frontOff = m_frontOffM.load();          // vehicle settings, live
        m_vehicles.setFrontOffset(frontOff);
        m_lanes.setCarHalfWidth(0.5 * m_carWidthM.load());
        const auto& tracks = m_vehicles.step(t, in, g, lo, ego);
        const LeadOutput& ld = m_vehicles.lead();

        perc.allVehicles.clear();
        perc.inLaneVehicles = 0;
        // Vehicle pixels are not lane paint: clear tracked boxes AND the latest filtered
        // detections (tracks need 2 hits; a car next to us must be masked from frame 1).
        m_vehBoxes.clear();
        for (const auto& d : m_lastRawDets)
            m_vehBoxes.emplace_back(cv::Point(cvRound(d.box.x1) - 4, cvRound(d.box.y1) - 4),
                                    cv::Point(cvRound(d.box.x2) + 4, cvRound(d.box.y2) + 4));
        for (const auto& v : tracks) {
            m_vehBoxes.emplace_back(cvRound(v.box.x), cvRound(v.box.y), cvRound(v.box.width), cvRound(v.box.height));
            DetectedVehicle dv;
            dv.box = cv::Rect(cvRound(v.box.x), cvRound(v.box.y), cvRound(v.box.width), cvRound(v.box.height));
            dv.conf = v.conf * 100.0f;
            dv.cls = v.cls;
            dv.dist = v.z;
            dv.trackId = v.id;
            dv.lanePos = v.lane_pos;
            dv.vRel = v.vz * 3.6;
            dv.isCutIn = v.cut_in;
            dv.isLead = ld.has_lead && v.id == ld.lead.id;
            dv.trail = v.trail;
            dv.inPath = v.in_path;
            dv.x = v.x;
            dv.widthM = v.width_m;
            if (v.in_path) ++perc.inLaneVehicles;
            if (m_detLog) {                                   // ADAS_DET_LOG=1: range at which each track first shows
                if (m_detLogT0 < 0) m_detLogT0 = t;
                if (m_detLogSeen.insert(v.id).second)
                    std::printf("[DET] t=%6.2f new #%-3d cls=%d z=%5.1f m box=%3.0fx%-3.0f x=%+5.1f m %s\n", t - m_detLogT0, v.id, v.cls, v.z,
                                v.box.width, v.box.height, v.x, v.lane_pos.c_str());
                m_detLogMaxZ[v.id] = std::max(m_detLogMaxZ[v.id], v.z);
            }
            perc.allVehicles.push_back(std::move(dv));
        }

        if (ld.has_lead) {
            const auto& L = ld.lead;
            perc.hasLead = true;
            perc.hasLeadBox = true;
            perc.leadBox = cv::Rect(cvRound(L.box.x), cvRound(L.box.y), cvRound(L.box.width), cvRound(L.box.height));
            perc.leadTrackId = L.id;
            perc.leadConf = L.conf * 100.0;
            // display deadband 0.2 m: the range filter is smooth, this only stops digit flicker
            // shown: the gap in front of our bumper (range from the camera - vehicle setting)
            const double gapM = std::max(0.0, L.z - frontOff);
            if (m_dispDist < 0 || std::abs(gapM - m_dispDist) >= 0.2) m_dispDist = std::round(gapM * 10.0) / 10.0;
            perc.leadDist = m_dispDist;
        } else {
            m_dispDist = -1.0;
            perc.hasLead = false;
            perc.hasLeadBox = false;
            perc.leadDist = -1.0;
            perc.leadConf = 0.0;
            perc.leadTrackId = 0;
        }

        sec(10);
        // ---- on-road self calibration -------------------------------------
        {
            double spd = egoMps();
            if (spd < 0 && m_assumeSpeedMps > 0) spd = m_assumeSpeedMps;
            CameraCalibration c = m_calib;
            const auto& lp = m_lanes.params();
            if (m_calMgr.step(t, gray, g, lo, calMask, calMask.empty() ? cv::Mat() : m_lanes.bev(), lp.res_z, lp.z_max,
                              spd, m_turnLeft.load() || m_turnRight.load() || m_lastEgo.turn != 0 ||
                                       std::abs(m_lastEgo.yawDegS()) > 3.0, c))   // no calibration samples in a turn
                applyAutoCalibration(c);
            const auto& cs = m_calMgr.status();
            perc.calibText = cs.text;
            perc.calibProgress = cs.progress;
            perc.calibrated = cs.state == CalibrationManager::State::Calibrated;
            perc.horizonSource = perc.calibrated ? "AUTO-CALIB" : cs.text;
        }

        sec(11);
        // threat = forward collision ONLY: the HUD shows it as red border / "PHANH!" / red gap bars.
        // A lane departure is its own channel (alertLevel: lane lines, lane text, banner).
        perc.threatLevel = ld.fcw_level;
        perc.warningText = ld.fcw_level > 0 ? ld.fcw_text : (lo.alert_level > 0 ? lo.text : std::string("AN TOAN"));
    }

    // =====================================================================
    // RESET tracking state on source switch
    // =====================================================================
    void resetSmoothState() {
        m_lanes.reset();
        m_vehBoxes.clear();
        m_lastLaneMaskDbg.release();
        m_vehicles.reset();
        m_lastLane = LaneOutput();
        m_ego.reset(); m_egoWorker.reset(); m_lastEgo = EgoOutput(); m_frameHist.clear();
        m_lastRawDets.clear();
        m_dispDist = -1.0;
        std::lock_guard<std::mutex> lk(m_fusionMtx);
        m_cachedVehicles.clear();
        m_cachedOnnxAge = 999;
        m_lastDetSeqUsed = m_cachedDetSeq;     // nothing cached counts as fresh
        m_haveGeom = false;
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
           << "\"warn\":\"" << p.warningText << "\","
           << "\"laneText\":\"" << p.laneText << "\","
           << "\"inLane\":" << p.inLaneVehicles << ","
           << "\"hoodY\":" << m_lastGeom.hood << ",";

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
        // predicted path edges (while turning / without lanes), image px
        for (int side = 0; side < 2; ++side) {
            const auto& pl = side ? p.pathRight : p.pathLeft;
            ss << (side ? "\"pathR\":[" : "\"pathL\":[");
            for (size_t i = 0; i < pl.size(); ++i) ss << (i ? "," : "") << "[" << pl[i].x << "," << pl[i].y << "]";
            ss << "],";
        }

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
        ss << "],";

        // Raw detector boxes of the last fresh result (debug: compare with tracked boxes)
        ss << "\"rawVehs\":[";
        for (size_t i = 0; i < m_lastRawDets.size(); ++i) {
            const auto& b = m_lastRawDets[i].box;
            if (i > 0) ss << ",";
            ss << "{\"box\":[" << b.x1 << "," << b.y1 << "," << (b.x2 - b.x1) << "," << (b.y2 - b.y1)
               << "],\"conf\":" << b.conf << ",\"cls\":\"" << vehicleClassName(b.cls) << "\"}";
        }
        ss << "],"
           << "\"laneConfL\":" << m_lastLane.conf_left << ","
           << "\"laneConfR\":" << m_lastLane.conf_right << ","
           << "\"laneWidth\":" << m_lastLane.width_m << ","
           << "\"lanePts\":[" << m_lastLane.pts_left << "," << m_lastLane.pts_right << "],"

           << "\"roadShape\":" << m_lastLane.road_shape << ","
           << "\"latVel\":" << m_lastLane.lat_vel_mps << ","
           << "\"curveR\":" << m_lastLane.curve_radius_m << ","
           << "\"ego\":{\"valid\":" << (m_lastEgo.valid ? "true" : "false") << ",\"yaw\":" << m_lastEgo.yawDegS()
           << ",\"v\":" << m_lastEgo.speed_mps << ",\"vSrc\":" << m_lastEgo.speed_src << ",\"curv\":" << m_lastEgo.curvature
           << ",\"turn\":" << m_lastEgo.turn << ",\"pts\":" << m_lastEgo.inliers << "},"
           << "\"cvOnly\":" << (m_cvOnly ? "true" : "false") << ","
           << "\"detFilter\":[" << m_detStats.in << "," << m_detStats.kept << "],"
           << "\"aiAge\":" << p.onnxAge << ","
           << "\"hzSource\":\"" << p.horizonSource << "\","
           << "\"calib\":{\"text\":\"" << m_calMgr.status().text << "\",\"progress\":" << m_calMgr.status().progress
           << ",\"phase\":" << m_calMgr.status().phase << ",\"validS\":" << m_calMgr.status().valid_s
           << ",\"vp\":" << m_calMgr.status().vp << ",\"flow\":" << m_calMgr.status().flow
           << ",\"hood\":" << m_calMgr.status().hood << ",\"gate\":" << (m_calMgr.status().gate_ok ? "true" : "false") << "},";
        ss << "\"obd\":" << m_obd.json() << ",\"video\":" << (m_isTestVideo ? "true" : "false")
           << ",\"cam\":\"" << m_camState << "\",";
        ss << "\"calibCfg\":{\"horizon\":" << m_calib.horizon_y_ratio << ",\"vpX\":" << m_calib.vanish_x_ratio
           << ",\"hood\":" << m_calib.hood_y_ratio << ",\"camH\":" << m_calib.camera_height_m
           << ",\"latOff\":" << m_calib.camera_lateral_offset_m << ",\"hfov\":" << m_calib.hfov_deg << "},";
        ss << "\"ai\":{\"detHz\":" << m_detHz << ",\"detMs\":" << m_detMs << "},";
        // bird's-eye view (metres, camera frame): lane models [c0,c1,c2,valid,synth], vehicles [x,z,w,id,lead,inPath]
        auto model = [&](const LaneModel& m, bool valid, bool synth) {
            ss << "[" << m.c0 << "," << m.c1 << "," << m.c2 << "," << (valid ? 1 : 0) << "," << (synth ? 1 : 0) << "]";
        };
        const LaneOutput& lo = m_lastLane;
        ss << "\"bev\":{\"L\":"; model(lo.left, lo.has_lane && lo.left_valid, lo.left_synth);
        ss << ",\"R\":"; model(lo.right, lo.has_lane && lo.right_valid, lo.right_synth);
        ss << ",\"zNear\":" << (m_lastGeom.valid() ? m_lastGeom.nearZ() : 3.0) << ",\"carX\":" << m_lastGeom.car_x << ",\"vehs\":[";
        bool firstB = true;
        for (const auto& v : p.allVehicles) {
            if (v.dist <= 0) continue;
            if (!firstB) ss << ",";
            firstB = false;
            ss << "[" << v.x << "," << v.dist << "," << v.widthM << "," << v.trackId << "," << (v.isLead ? 1 : 0) << "," << (v.inPath ? 1 : 0) << "]";
        }
        ss << "]}}";
        return ss.str();
    }

    // =====================================================================
    // RENDERING & OVERLAY
    // =====================================================================
    /** Overlay of the saved frames (ADAS_DUMP_DIR): ASCII only (OpenCV cannot draw UTF-8), nothing
     *  the dashboard does not also show. Horizon + hood (calibration), lane lines, every tracked
     *  vehicle with id / range / lane, the lead in red, and one status line. */
    void drawDumpOverlay(cv::Mat& img, const PerceptionOutput& p, double fps) {
        const int W = img.cols, H = img.rows;
        auto dashed = [&](int y, const cv::Scalar& c) { for (int x = 0; x < W; x += 12) cv::line(img, {x, y}, {std::min(W - 1, x + 6), y}, c, 1); };
        auto text = [&](const std::string& t, cv::Point at, const cv::Scalar& c, double sz = 0.42, int th = 1) {
            cv::putText(img, t, at, cv::FONT_HERSHEY_SIMPLEX, sz, cv::Scalar(0, 0, 0), th + 2, cv::LINE_AA);   // halo
            cv::putText(img, t, at, cv::FONT_HERSHEY_SIMPLEX, sz, c, th, cv::LINE_AA);
        };
        char buf[96];
        // geometry
        const int hz = std::clamp(int(std::lround(p.horizonY)), 0, H - 1);
        const int hood = std::clamp(int(std::lround(m_calib.hood_y_ratio * H)), 0, H - 1);
        dashed(hz, cv::Scalar(0, 220, 255));
        std::snprintf(buf, sizeof(buf), "chan troi %d", hz); text(buf, {4, std::max(12, hz - 4)}, cv::Scalar(0, 220, 255));
        dashed(hood, cv::Scalar(0, 140, 255));
        std::snprintf(buf, sizeof(buf), "capo %d", hood); text(buf, {4, std::max(12, hood - 4)}, cv::Scalar(0, 140, 255));
        // lanes
        const cv::Scalar laneCol = p.alertLevel > 0 ? cv::Scalar(0, 0, 255) : cv::Scalar(80, 230, 80);
        if (p.leftLaneLine.size() >= 2) cv::polylines(img, std::vector<std::vector<cv::Point>>{p.leftLaneLine}, false, laneCol, 2, cv::LINE_AA);
        if (p.rightLaneLine.size() >= 2) cv::polylines(img, std::vector<std::vector<cv::Point>>{p.rightLaneLine}, false, laneCol, 2, cv::LINE_AA);
        // vehicles
        for (const auto& v : p.allVehicles) {
            const cv::Scalar c = v.isLead ? cv::Scalar(0, 0, 255) : v.isCutIn ? cv::Scalar(0, 140, 255)
                               : v.lanePos == "IN_LANE" ? cv::Scalar(0, 220, 255) : cv::Scalar(255, 185, 40);
            cv::rectangle(img, v.box, c, v.isLead ? 2 : 1);
            const char* pos = v.isLead ? "LEAD" : v.isCutIn ? "CUT-IN" : v.lanePos == "IN_LANE" ? "lan minh" : v.lanePos == "LEFT_LANE" ? "trai" : "phai";
            std::snprintf(buf, sizeof(buf), "#%d %.0fm %s", v.trackId, v.dist, pos);
            text(buf, {v.box.x, std::max(12, v.box.y - 4)}, c);
        }
        // status line
        std::snprintf(buf, sizeof(buf), "#%ld %.0ffps | lan %s %s | xe truoc %s | %s", long(m_frameCounter), fps,
                      p.laneStatus.c_str(), p.laneOffset.c_str(), p.hasLead ? (std::to_string(int(std::lround(p.leadDist))) + "m").c_str() : "--",
                      p.threatLevel == 0 ? "AN TOAN" : p.threatLevel == 1 ? "CHU Y" : "NGUY HIEM");
        cv::rectangle(img, cv::Rect(0, H - 18, W, 18), cv::Scalar(15, 20, 30), cv::FILLED);
        text(buf, {4, H - 5}, cv::Scalar(230, 240, 255), 0.42);
    }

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
                carpetColor = cv::Scalar(0, 200, 255); // Vàng: lệch nhẹ (bám mép)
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

            if (p.leftLaneLine.size() >= 2 && p.rightLaneLine.size() >= 2) {   // curved polylines
                cv::polylines(img, std::vector<std::vector<cv::Point>>{p.leftLaneLine}, false, lineColor, 3, cv::LINE_AA);
                cv::polylines(img, std::vector<std::vector<cv::Point>>{p.rightLaneLine}, false, lineColor, 3, cv::LINE_AA);
            }
        }

        // 1.2. Drift arrow + road ahead caption (bottom centre, above the HUD bar)
        if (p.hasLane) {
            const int cx = w / 2, cy = h - 62;
            const int dir = p.alertLevel > 0 ? (p.laneStatus.find("LEFT") != std::string::npos ? -1 : 1)
                          : std::abs(p.latVel) > 0.25 ? (p.latVel < 0 ? -1 : 1) : 0;
            if (dir != 0) {
                const cv::Scalar ac = p.alertLevel == 2 ? cv::Scalar(0, 0, 255) : p.alertLevel == 1 ? cv::Scalar(0, 215, 255) : cv::Scalar(50, 255, 120);
                cv::arrowedLine(img, {cx - dir * 30, cy}, {cx + dir * 40, cy}, ac, 6, cv::LINE_AA, 0, 0.45);
                const char* dt = dir < 0 ? "DRIFTING LEFT" : "DRIFTING RIGHT";
                int bl = 0; const cv::Size ts = cv::getTextSize(dt, cv::FONT_HERSHEY_SIMPLEX, 0.55, 2, &bl);
                cv::putText(img, dt, {cx - ts.width / 2, cy - 16}, cv::FONT_HERSHEY_SIMPLEX, 0.55, ac, 2, cv::LINE_AA);
            }
            char ahead[64];
            if (p.roadShape == 0) snprintf(ahead, sizeof ahead, "AHEAD: STRAIGHT ROAD");
            else snprintf(ahead, sizeof ahead, "AHEAD: CURVE %s (R~%.0f m)", p.roadShape < 0 ? "LEFT" : "RIGHT", p.curveRadius);
            int bl = 0; const cv::Size ts = cv::getTextSize(ahead, cv::FONT_HERSHEY_SIMPLEX, 0.48, 1, &bl);
            const cv::Rect box(cx - ts.width / 2 - 6, cy + 10, ts.width + 12, ts.height + 10);
            if ((box & cv::Rect(0, 0, w, h)) == box) {
                cv::rectangle(img, box, cv::Scalar(15, 20, 30), cv::FILLED);
                cv::putText(img, ahead, {box.x + 6, box.y + ts.height + 4}, cv::FONT_HERSHEY_SIMPLEX, 0.48,
                            p.roadShape == 0 ? cv::Scalar(120, 255, 120) : cv::Scalar(0, 215, 255), 1, cv::LINE_AA);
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
            snprintf(lead_txt, sizeof(lead_txt), "LEAD #%d: %.1fm", p.leadTrackId, p.leadDist);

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
                snprintf(fcw_text, sizeof(fcw_text), "Xe #%d: %.1fm", p.leadTrackId, p.leadDist);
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
        snprintf(bottomInfo, sizeof(bottomInfo), "FRAME: #%d | %s | AS: %s (%d/255)",
                 m_frameCounter, m_cvOnly ? "CLASSIC CV (NO DEEP LEARNING)" : "NANODET + CLASSIC LANES ADAS",
                 p.envLighting.c_str(), p.envBrightness);
        cv::putText(img, bottomInfo, cv::Point(10, h - 7),
                    cv::FONT_HERSHEY_SIMPLEX, 0.38, cv::Scalar(241, 245, 249), 1, cv::LINE_AA);

        const char* legend = "LUC: Lan xe | TRACK ID: Da theo vet";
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

    // An iteration of the main loop threw. Log (rate-limited); after ~1 s of nothing but errors drop
    // all tracking state, and after ~3 s reopen the camera (a broken stream rather than a bad frame).
    // A fault that persists anyway stalls nothing: the loop keeps running, so the watchdog stays fed
    // while the HUD shows no warnings rather than stale ones.
    // Returns true when it dropped the camera (the caller re-probes quickly).
    bool onLoopError(const char* what, int& errors, bool& has_cam, cv::VideoCapture& cap) {
        ++errors;
        if (errors <= 3 || errors % 300 == 0) qWarning("[CameraWorker] loop error #%d: %s", errors, what);
        if (errors == 30) resetSmoothState();
        if (errors == 90 && has_cam && !m_isTestVideo) {
            qWarning("[CameraWorker] loi lap lai, mo lai camera");
            cap.release();
            has_cam = false;
            msleep(10);
            return true;
        }
        msleep(10);
        return false;
    }

    // HUD/telemetry state while there is no camera: nothing detected, speed still from OBD
    PerceptionOutput noCameraOutput(double fps) const {
        PerceptionOutput out;
        out.fps = fps;
        const double ego = egoMps();
        out.speed = ego >= 0 ? static_cast<int>(std::round(ego * 3.6)) : 0;
        out.laneStatus = "NO_LANE";
        out.laneOffset = "--";
        out.laneText = m_hadCamera ? "MAT CAMERA" : "CHO CAMERA";
        out.warningText = out.laneText;
        out.horizonSource = "NO_CAMERA";
        out.calibText = "";
        out.calibrated = true;          // hides the calibration progress (nothing is calibrating)
        return out;
    }

    cv::Mat generateNoCameraFrame(bool lost) {
        cv::Mat img(480, 640, CV_8UC3, cv::Scalar(15, 20, 28));
        cv::rectangle(img, cv::Rect(20, 20, 600, 440), cv::Scalar(30, 41, 59), 2);
        cv::putText(img, lost ? "[ MAT CAMERA ]" : "[ CHO CAMERA ]", cv::Point(lost ? 220 : 215, 220),
                    cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 191, 255), 2, cv::LINE_AA);
        cv::putText(img, "Canh bao lan / va cham tam tat. Dang do lai camera...", cv::Point(110, 270),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(220, 220, 220), 1, cv::LINE_AA);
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
    OnnxFrameQueue<AiJob>   m_onnxQueue;      // 640 px copy + native frame for the AI thread

    // Sensor Fusion Cache (deep thread -> fast thread), guarded by m_fusionMtx
    std::mutex      m_fusionMtx;
    std::vector<VehicleDetection> m_cachedVehicles;
    int             m_cachedOnnxAge = 999;
    double          m_cachedOnnxMs = 0.0;
    double          m_cachedDetMs = 0.0;   // guarded by m_fusionMtx
    // AI result rates seen by the fast thread (web telemetry)
    int             m_detEvents = 0;
    double          m_rateT0 = -1.0, m_detHz = 0.0, m_detMs = 0.0;
    uint64_t        m_cachedDetSeq = 0;      // written by deep thread
    int64_t         m_cachedDetFrame = -1;                        // frame number of m_cachedVehicles
    std::atomic<int64_t> m_onnxFrame{-1};                         // frame number handed to the deep thread
    // ADAS_PROF=1: per-section time of the fast path, printed with the [Loop] line
    static constexpr int kSec = 13;
    double          m_sec[kSec] = {};
    std::chrono::steady_clock::time_point m_secT;
    const bool      m_profSec = [] { const char* e = getenv("ADAS_PROF"); return e && e[0] == '1'; }();
    void sec(int i) { const auto n = std::chrono::steady_clock::now(); m_sec[i] += std::chrono::duration<double, std::milli>(n - m_secT).count(); m_secT = n; }
    FrameHistory    m_frameHist;                                  // gray frames of the last ~0.5 s
    double          m_flowMs = 0.0;                               // carry + ego motion time since the last [Loop] line
    EgoMotion       m_ego;                                        // yaw rate / visual speed / predicted path (inline mode)
    Beeper          m_beeper;                                     // warning tones (ALSA), own thread
    EgoWorker       m_egoWorker;                                  // the same on its own thread (default)
    EgoOutput       m_lastEgo;
    std::atomic<double> m_aiIdleMs{0.0};                          // deep thread: wait for a frame (EMA)
    const bool      m_flowOn = [] { const char* e = getenv("ADAS_FLOW"); return !(e && e[0] == '0'); }();
    uint64_t        m_lastDetSeqUsed = 0;  // fast thread
    double          m_cachedHorizon = 0.0;   // gated horizon from the pipeline
    int             m_cachedHood = 0;
    bool            m_cachedNight = false;
    bool            m_haveGeom = false;

    // Health and stale detection
    static constexpr int kOnnxStaleFrames = 45;   // ~1.5 s @30fps
    static constexpr int kLaneStaleFrames = 60;   // ~2.0 s: stop drawing frozen lanes
    bool            m_aiHealthy = false;          // fast thread only
    std::vector<VehicleDetection> m_cvDets;       // classic boxes after the road gate (fast thread)
    std::atomic<int64_t> m_onnxLastResultNs{0};   // read by watchdog (main thread)
    std::atomic<int64_t> m_lastLoopNs{0};         // fast-thread heartbeat

    // Calibration: m_calib is fast-thread only; the deep thread gets m_pendingCalib
    CameraCalibration m_calib;
    std::mutex      m_calibMtx;
    CameraCalibration m_pendingCalib;
    bool            m_calibPending = false;
    bool            m_calibSoft = false;          // true: refinement, do not reset pipeline caches
    CalibrationManager m_calMgr;                  // fast thread: on-road self calibration
    double          m_assumeSpeedMps = -1.0;      // ADAS_CALIB_ASSUME_KPH (test videos only)
    std::string     m_calibSavePath;              // where the self calibration is saved (per source)
    bool            m_forceRecal = false;         // resetCalibration(): ignore "auto_calibrated" once

    // Vehicle signals (set from any thread)
    ObdReader       m_obd;                        // ELM327 -> setEgoSpeedKph
    const char*     m_camState = "none";          // live | video | none (no camera: simulation frames)
    std::atomic<double> m_egoSpeedMps{-1.0};      // < 0 = unknown -> headway check off
    std::atomic<bool> m_turnLeft{false};
    std::atomic<bool> m_turnRight{false};

    // Trackers (fast thread only)
    LaneDetector    m_lanes;                      // v3: BEV sliding windows on the classic marking mask
    cv::Mat         m_markMask, m_markGray, m_lastLaneMaskDbg;
    StaticMaskFilter m_staticFilter;               // fast thread only
    cv::Mat         m_staticMask;
    std::vector<cv::Rect> m_vehBoxes;             // last tracked boxes: cleared from the marking mask
    DetFilterStats  m_detStats;
    double          m_lastDetLogT = 0.0;
    const bool      m_debugView = [] { const char* e = getenv("ADAS_DEBUG_VIEW"); return !(e && e[0] == '0'); }();
    const bool      m_cvOnly = [] { const char* e = getenv("ADAS_CV_ONLY"); return e && e[0] == '1'; }();
    // ADAS_SIMULATION=1: without a camera, run the pipeline on the synthetic road (desk demos).
    // Default: no camera = no perception and no warnings, the HUD says the camera is missing.
    double          m_videoFps = 0.0;        // fps của video test, 0 = chưa đọc (skipVideoFrames)
    double          m_hudBend = 0.0, m_hudBendT = -1.0;   // HUD bend low-pass (ADAS_HUD_BEND=1)
    double          m_videoSkipAcc = 0.0;
    const bool      m_simulateNoCam = [] { const char* e = getenv("ADAS_SIMULATION"); return e && e[0] == '1'; }();
    // The webcam is opened in its OWN largest ~30 fps MJPEG mode (bestMjpegMode); ADAS_CAM_SIZE=WxH
    // forces a size instead (0x0 / unset = automatic). The app works on a 640 px wide copy; the
    // native frame goes to the vehicle detector's far inset.
    // ADAS_FULL_RES=0: drop the native frame right after the resize (everything from 640 px, as before).
    // ADAS_VIDEO_MAX_W (1920): test videos are decoded at their own size up to this width.
    static std::pair<int, int> camSizeEnv() {
        int w = 0, h = 0, a = 0, b = 0;
        const char* e = getenv("ADAS_CAM_SIZE");
        if (e && std::sscanf(e, "%dx%d", &a, &b) == 2 && a >= 320 && b >= 240 && a <= 4096 && b <= 4096) { w = a; h = b; }
        return {w, h};
    }
    const int       m_camW = camSizeEnv().first, m_camH = camSizeEnv().second;
    const int       m_videoMaxW = [] { const char* e = getenv("ADAS_VIDEO_MAX_W"); return e ? std::clamp(atoi(e), 640, 4096) : 1920; }();
    const bool      m_fullRes = [] { const char* e = getenv("ADAS_FULL_RES"); return !(e && e[0] == '0'); }();
    bool            m_hadCamera = false;          // a live camera has delivered frames since start
    // the classic mask is the only lane source in CV-only mode: every frame
    VehicleTracker  m_vehicles;
    std::atomic<double> m_frontOffM{0.0};         // camera -> front bumper [m] (0 = not set: range from the camera)
    std::atomic<double> m_carWidthM{1.84};        // body width [m] (2 x the lane tracker's default half width)
    std::atomic<bool>   m_optSound{true}, m_optLaneWarn{true};   // settings page; saved with the vehicle file
    std::atomic<bool>   m_calibResetReq{false};
    std::atomic<bool>   m_vehicleSet{false};      // vehicle.json exists / has been saved
    LaneOutput      m_lastLane;
    RoadGeometry    m_lastGeom;
    std::vector<VehicleDetection> m_lastRawDets;  // for telemetry "rawVehs"
    double          m_dispDist = -1.0;            // HUD distance with 0.2 m deadband
    double          m_prof[3] = {0, 0, 0};        // loop profiler: read / perception / output [ms]
    int             m_profN = 0;
    std::chrono::steady_clock::time_point m_profT = std::chrono::steady_clock::now();
    FastVehicleDetector m_fastVehicleDetector;    // classic fallback while AI is down

    // ADAS_DUMP_DIR=<folder> (or =1 for ~/Desktop/adas_frames_<time>): save every ADAS_DUMP_EVERY-th
    // frame as frame_NNNNNN.jpg with the overlay (ADAS_DUMP_RAW=1: the native frame, nothing drawn)
    std::unique_ptr<FrameDumper> m_dumper = [] () -> std::unique_ptr<FrameDumper> {
        const char* e = getenv("ADAS_DUMP_DIR");
        if (!e || !*e || e[0] == '0') return nullptr;
        std::string dir = e;
        if (dir == "1") {
            const char* home = getenv("HOME");
            char tbuf[32]; const time_t now = time(nullptr); std::strftime(tbuf, sizeof(tbuf), "%Y%m%d_%H%M%S", localtime(&now));
            dir = std::string(home ? home : ".") + "/Desktop/adas_frames_" + tbuf;
        }
        std::string mk = "mkdir -p '" + dir + "'";
        if (std::system(mk.c_str()) != 0 || access(dir.c_str(), W_OK) != 0) { qWarning("[Dump] khong tao duoc thu muc %s", dir.c_str()); return nullptr; }
        qInfo("[Dump] luu anh moi khung vao %s", dir.c_str());
        return std::make_unique<FrameDumper>(dir, 90);
    }();
    const int       m_dumpEvery = [] { const char* e = getenv("ADAS_DUMP_EVERY"); return e ? std::max(1, atoi(e)) : 1; }();
    const bool      m_dumpRaw = [] { const char* e = getenv("ADAS_DUMP_RAW"); return e && e[0] == '1'; }();
    // ADAS_DET_LOG=1: print each vehicle track when it first shows (range, box, lateral position)
    const bool      m_detLog = [] { const char* e = getenv("ADAS_DET_LOG"); return e && e[0] == '1'; }();
    double          m_detLogT0 = -1.0;
    std::set<int>   m_detLogSeen;
    std::map<int, double> m_detLogMaxZ;
    // web frame period; 8 ms slack so a 33 ms loop tick that lands a little early is not skipped
    const int       m_webPeriodMs = [] { const char* e = getenv("ADAS_WEB_FPS"); int f = e ? std::clamp(atoi(e), 1, 30) : 30; return 1000 / f - 8; }();
};

#endif // CAMERAWORKER_H
