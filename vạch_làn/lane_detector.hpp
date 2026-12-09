#pragma once

#include "road_geometry.hpp"
#include "bev_transformer.hpp"
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <vector>

/**
 * =============================================================================
 * LANE DETECTOR v4 — bird's-eye-view sliding windows + de-noising
 * =============================================================================
 * v4 de-noising (measured on a synthetic noisy drive with ground truth: shadows,
 * cracks, glints, salt noise, crosswalk, 25 % worn paint, sensor noise sigma 7):
 *                              v3        v4
 *   offset RMSE              0.37 m    0.08 m
 *   max offset error         0.88 m    0.22 m
 *   frame-to-frame jitter    18 mm     4 mm
 *   false LDW frames (40 s)   222        0
 * What changed:
 *   a. mask: vertical 3-tap median (salt/glints), RELATIVE ridge contrast (paint in
 *      shadow), flank similarity instead of an absolute asphalt level;
 *   b. BEV connected components: keep only long, thin blobs along the road;
 *   c. robust fit: every BEV row weighs the same, Tukey IRLS, curvature only when its
 *      bend is significant against the residual;
 *   d. joint "parallel lines" fit: both sides share heading/curvature (a dashed or worn
 *      line borrows the shape of the solid one);
 *   e. per-side Kalman filter [c0, rate, c1, c2] with the full LS covariance as the
 *      measurement noise: noisy fits barely move the line, clean fits lock it.
 * -----------------------------------------------------------------------------
 * Why the v2 tracker failed on real video:
 *   - it depended 100 % on a lane-network mask; when that mask was empty (wrong
 *     ONNX output names / order / threshold) the status was NO_LANE forever;
 *   - points were assigned to left/right by the PREDICTED lanes: one wrong
 *     initialisation (curb, adjacent lane, car edge) and the gate kept feeding
 *     it the wrong points; a Mahalanobis gate then rejected the right ones;
 *   - a straight-line cold start + tiny curvature process noise -> "lanes are
 *     always a straight line".
 *
 * v3 pipeline (classic, proven, easy to debug):
 *   1. Input mask = a classic marking mask (laneMarkingMask(): row-adaptive
 *      "dark-bright-dark" filter, ~0.5 ms on a Pi 4). No lane network.
 *   2. The mask is warped to a metric bird's-eye view (x +-6 m, z 0..40 m,
 *      5 x 10 cm cells) with a homography computed from RoadGeometry.
 *   3. Per side: start column from a histogram of the near road (cold start)
 *      or from the previous lane (tracking); 10 sliding windows follow the line
 *      outward; points -> weighted least squares x(z) = c0 + c1 z + c2 z^2
 *      (curvature only when the points span >= 12 m), 2-pass outlier rejection.
 *   4. Geometry checks: fit residual, heading, lane width 2.4..4.8 m, both
 *      lines parallel. A line that is crossed (lane change) is handed over to
 *      the other side.
 *   5. Display glides towards each accepted measurement (time constants
 *      0.12 / 0.25 / 0.5 s for offset / heading / curvature) and is
 *      extrapolated with the lateral rate between updates, so it moves smoothly
 *      at 30 FPS even if lanes update at 6-15 Hz.
 *   6. Missing side is synthesised from the filtered width but never warns.
 *   7. LDW in metres (margins, TLC, debounce) exactly like before.
 *
 * Debug: drawDebug() paints the BEV with windows and fits as an inset.
 * =============================================================================
 */

struct LaneModel {
    double c0 = 0.0, c1 = 0.0, c2 = 0.0;   // x(z) = c0 + c1 z + c2 z^2  [m]
    double x(double z) const { return c0 + c1 * z + c2 * z * z; }
};

struct LaneOutput {
    bool has_lane = false;
    bool left_valid = false, right_valid = false;      // real or synthesised
    bool left_synth = false, right_synth = false;      // synthesised from width: no warnings
    bool held = false;             // both lines lost: last lane held and predicted (status HOLD, no warnings)
    LaneModel left, right;         // smoothed, for display and LDW
    LaneModel left_trk, right_trk; // latest accepted measurement (no display lag), for vehicle in-path tests
    double width_m = 3.5;
    double offset_m = 0.0;         // car centre vs lane centre, + = car right of centre
    double lat_vel_mps = 0.0;      // + = car moving right
    double margin_left_m = 9.9;    // left wheel to left line
    double margin_right_m = 9.9;
    double tlc_s = -1.0;
    int    tlc_side = 0;           // -1 left, +1 right
    double conf_left = 0.0, conf_right = 0.0;
    int    pts_left = 0, pts_right = 0;   // support of the last measurement (debug)

    // road ahead from the lane curvature (x'' = 2*c2), smoothed over ~1 s with hysteresis:
    // 0 straight, -1 bends left, +1 bends right; radius in m (0 = straight)
    int    road_shape = 0;
    double curve_radius_m = 0.0;

    int alert_level = 0;           // 0 ok, 1 drift, 2 departure
    std::string status = "NO_LANE";
    std::string text = "KHONG THAY VACH LAN";

    std::vector<cv::Point> left_img, right_img, drivable_img;  // image polylines for HUD/web
};

/**
 * Classic lane-marking mask v4 (frame-sized CV_8UC1). A pixel is "paint" if
 *   0. (de-noise) the gray image is first filtered with a VERTICAL 3-tap median: salt /
 *      glint pixels vanish, near-vertical lane paint (even 1 px wide far away) survives;
 *   1. it is a RIDGE: brighter than BOTH neighbours at +-d px by max(contrast, 20 %)
 *      (d follows the expected 15 cm marking width at that row) -> relative, so paint
 *      inside a tree shadow is still found;
 *   2. both neighbours look like the SAME surface (|left - right| <= road_tol) and are not
 *      much brighter than asphalt: a guardrail / barrier / curb / car edge has a different
 *      material on one side -> rejected (works in shadow, unlike an absolute asphalt test);
 *   3. its run is thin on the road (<= max_paint_m).
 * Boxes in `exclude` (vehicles) are cleared and ignored for the asphalt reference.
 * Remaining speckle is removed later in the BEV (LaneDetector::cleanBev, elongation test).
 */
inline void laneMarkingMask(const cv::Mat& frame, const RoadGeometry& g, cv::Mat& mask, cv::Mat& grayBuf,
                            const std::vector<cv::Rect>& exclude = {}, int contrast = 14, int above_median = 10,
                            int road_tol = 35, double max_paint_m = 0.45) {
    (void)above_median;
    const int H = frame.rows, W = frame.cols;
    mask.create(H, W, CV_8UC1);
    mask.setTo(0);
    if (!g.valid() || frame.empty()) return;
    const int v0 = std::clamp(int(std::ceil(g.vh + 3.0)), 0, H);
    const int v1 = std::clamp(g.hood, 0, H);
    if (v1 - v0 < 4) return;
    // one extra row above/below for the vertical median
    const int a0 = std::max(0, v0 - 1), a1 = std::min(H, v1 + 1);
    cv::Mat raw;
    if (frame.channels() == 3) cv::cvtColor(frame.rowRange(a0, a1), raw, cv::COLOR_BGR2GRAY);
    else raw = frame.rowRange(a0, a1).clone();
    grayBuf.create(v1 - v0, W, CV_8UC1);
    for (int v = v0; v < v1; ++v) {                       // vertical 3-tap median
        const uchar* p = raw.ptr<uchar>(std::max(v - 1, a0) - a0);
        const uchar* c = raw.ptr<uchar>(v - a0);
        const uchar* n = raw.ptr<uchar>(std::min(v + 1, a1 - 1) - a0);
        uchar* o = grayBuf.ptr<uchar>(v - v0);
        for (int u = 0; u < W; ++u) {
            const uchar x = p[u], y = c[u], z = n[u];
            o[u] = std::max(std::min(x, y), std::min(std::max(x, y), z));
        }
    }

    int rh[256];
    for (int v = v0; v < v1; ++v) {
        const uchar* r = grayBuf.ptr<uchar>(v - v0);
        uchar* m = mask.ptr<uchar>(v);
        const double z = g.zAtRow(v);
        const int d = std::clamp(int(std::lround(1.5 * 0.15 * g.f / z)), 2, 40);
        if (W <= 2 * d + 1) continue;
        // asphalt reference: 60th percentile of the ego lane centre (vehicles excluded) = sunlit asphalt
        const int half = std::max(3, int(0.8 * g.f / z));
        const int ua = std::max(0, int(g.cx) - half), ub = std::min(W, int(g.cx) + half);
        std::fill(rh, rh + 256, 0);
        int rn = 0;
        for (int u = ua; u < ub; ++u) {
            bool inVeh = false;
            for (const auto& b : exclude) if (v >= b.y && v < b.y + b.height && u >= b.x && u < b.x + b.width) { inVeh = true; break; }
            if (!inVeh) { ++rh[r[u]]; ++rn; }
        }
        int road = 128;
        if (rn >= 6) { int a2 = 0; road = 0; for (; road < 255; ++road) { a2 += rh[road]; if (a2 * 10 >= rn * 6) break; } }
        const int flankMax = road + road_tol;
        const int maxRun = int(max_paint_m * g.f / z) + 2;
        int runStart = -1;
        for (int u = d; u <= W - d; ++u) {
            bool on = false;
            if (u < W - d) {
                const int c = r[u], lf = r[u - d], rt = r[u + d];
                const int side = std::max(lf, rt);
                on = c - side > std::max(contrast, side / 5) &&        // ridge, relative contrast
                     std::abs(lf - rt) <= road_tol &&                    // same surface on both sides
                     side <= flankMax;                                    // ... and that surface is road-like
            }
            if (on && runStart < 0) runStart = u;
            else if (!on && runStart >= 0) {
                if (u - runStart <= maxRun) std::fill(m + runStart, m + u, uchar(255));   // thin paint only
                runStart = -1;
            }
        }
    }
    const cv::Rect img(0, 0, W, H);
    for (const auto& b : exclude) {
        const cv::Rect rr = b & img;
        if (rr.area() > 0) mask(rr).setTo(0);
    }
}

/**
 * Static-in-image artefacts: a windscreen reflection, a sticker or the dashboard edge show as
 * "paint" at the SAME pixels frame after frame; real paint never does near the car (a dashed
 * line streams past, a solid one moves with every small lateral motion of the car). A tracked
 * line caught on such a blob moves WITH the car: while the car crossed a line the right side sat
 * on a reflection, the lane widened to 4.5 m and the crossing was never seen.
 * Per-pixel hit rate (160x90 cells, low-passed over tau_s); cells lit > max_rate of the time in
 * the near half of the road are cleared from the mask.
 */
class StaticMaskFilter {
public:
    double tau_s = 8.0, warm_s = 4.0, max_rate = 0.75, near_frac = 0.3;

    // `active`: only with a calibrated geometry - the line test needs the true vanishing point
    // (a default horizon 0.1 H off made every real line "point elsewhere"); hit rates are always kept
    void apply(const cv::Mat& in, cv::Mat& out, const RoadGeometry& g, double t, bool active = true) {
        if (in.empty()) { out = in; return; }
        if (in.size() != m_size) { m_size = in.size(); m_acc = cv::Mat::zeros(90, 160, CV_32F); m_on = 0.0; m_lastT = -1.0; }
        const double dt = m_lastT < 0 ? 0.0 : std::clamp(t - m_lastT, 0.0, 0.5);
        m_lastT = t;
        cv::resize(in, m_small, m_acc.size(), 0, 0, cv::INTER_AREA);   // fraction of paint per cell (x255)
        cv::threshold(m_small, m_hit, 0.15 * 255, 1.0, cv::THRESH_BINARY);
        m_hit.convertTo(m_hitF, CV_32F);
        const double a = 1.0 - std::exp(-dt / tau_s);
        cv::accumulateWeighted(m_hitF, m_acc, a);
        m_on += dt;
        if (m_on < warm_s || !active) { out = in; return; }
        cv::compare(m_acc, max_rate, m_sup, cv::CMP_GT);
        const int r0 = std::clamp(int((g.vh + near_frac * (g.hood - g.vh)) * m_acc.rows / double(in.rows)), 0, m_acc.rows);
        m_sup.rowRange(0, r0).setTo(0);
        if (cv::countNonZero(m_sup) == 0) { out = in; return; }
        // a solid line on a straight road is static too: keep every static region that IS a line,
        // i.e. elongated and pointing at the vanishing point; a reflection is a blob or points elsewhere
        const int nc = cv::connectedComponents(m_sup, m_lbl, 8, CV_32S);
        if (nc > 1) {
            const double sx = m_acc.cols / double(in.cols), sy = m_acc.rows / double(in.rows);
            const double vx = g.cx * sx, vy = g.vh * sy;
            std::vector<cv::Vec6d> mo(nc, cv::Vec6d(0, 0, 0, 0, 0, 0));   // n, sx, sy, sxx, syy, sxy
            for (int y = 0; y < m_lbl.rows; ++y) {
                const int* l = m_lbl.ptr<int>(y);
                for (int x = 0; x < m_lbl.cols; ++x) if (l[x] > 0) {
                    cv::Vec6d& m = mo[l[x]];
                    m[0] += 1; m[1] += x; m[2] += y; m[3] += double(x) * x; m[4] += double(y) * y; m[5] += double(x) * y;
                }
            }
            m_keep.assign(nc, 0);
            for (int k = 1; k < nc; ++k) {
                const cv::Vec6d& m = mo[k];
                if (m[0] < 3) continue;
                const double cx = m[1] / m[0], cy = m[2] / m[0];
                const double a = m[3] / m[0] - cx * cx, b = m[5] / m[0] - cx * cy, c = m[4] / m[0] - cy * cy;
                const double tr = a + c, det = a * c - b * b, d = std::sqrt(std::max(0.0, tr * tr / 4 - det));
                const double l1 = tr / 2 + d, l2 = std::max(1e-6, tr / 2 - d);
                const double th = 0.5 * std::atan2(2 * b, a - c);              // principal axis
                const double tv = std::atan2(cy - vy, cx - vx);                 // towards the vanishing point
                double da = std::fmod(std::abs(th - tv), CV_PI); da = std::min(da, CV_PI - da);
                if (l1 / l2 > 9.0 && da < 0.17) m_keep[k] = 1;                 // > 3:1 and within 10 deg: a line
            }
            for (int y = 0; y < m_lbl.rows; ++y) {
                const int* l = m_lbl.ptr<int>(y);
                uchar* q = m_sup.ptr<uchar>(y);
                for (int x = 0; x < m_lbl.cols; ++x) if (l[x] > 0 && m_keep[l[x]]) q[x] = 0;
            }
            if (cv::countNonZero(m_sup) == 0) { out = in; return; }
        }
        cv::dilate(m_sup, m_sup, cv::Mat());
        cv::resize(m_sup, m_supBig, in.size(), 0, 0, cv::INTER_NEAREST);
        if (out.data == in.data) out = cv::Mat();     // out may still alias last frame's input
        in.copyTo(out);
        out.setTo(0, m_supBig);
    }
    void reset() { m_size = cv::Size(); }

private:
    cv::Size m_size;
    cv::Mat m_acc, m_small, m_hit, m_hitF, m_sup, m_supBig, m_lbl;
    std::vector<uchar> m_keep;
    double m_on = 0.0, m_lastT = -1.0;
};

class LaneDetector {
public:
    struct Params {
        // bird's-eye view
        double x_min = -6.0, x_max = 6.0, z_max = 40.0;
        double res_x = 0.05, res_z = 0.10;
        // search
        int    n_windows = 10;
        double search_len_m = 30.0;          // from the hood outward
        double win_half_cold_m = 0.50;
        double win_half_track_m = 0.35, win_half_per_m = 0.01;   // grows with range
        double max_shift_m = 0.30;           // tracked windows may not wander further than this from the prior
        int    min_win_pix = 6;
        double max_thickness_m = 0.45;       // paint is thin in the BEV; barriers / car sides smear wide
        bool   clean_bev = true;             // BEV connected-component de-noising
        double min_blob_len_m = 0.8;         // a paint blob runs >= 0.8 m along the road
        double min_blob_elong = 2.5;         // ... and is >= 2.5x longer than wide
        int    min_windows = 3;              // paint in at least this many windows
        int    min_windows_prior = 2;        // ... with a prior shape (tracked / corridor): a dashed line
                                             // (3 m paint, 9 m gap) shows only 2-3 dashes in 30 m
        int    min_points = 40;
        double min_span_m = 6.0;
        double curvature_span_m = 15.0;
        double curv_sig = 3.0;               // keep curvature if its bend over the span > 3 x residual (1.5 let a
                                             // windscreen reflection over the near paint bend a straight line)
        double shape_window_s = 1.5;         // road shape: median curvature over this window
        double curve_enter_r_m = 450.0, curve_exit_r_m = 800.0;
        double cold_lo_m = 0.8, cold_hi_m = 2.9;  // ego-lane corridor: left line x in [-2.9,-0.8], right in [+0.8,+2.9]
                                                  // (wide 3.75 m lanes + metric scale error of an uncalibrated camera)
        double centre_blank_m = 0.6;         // |x| < 0.6 m: turn arrows / centre symbols are not lane paint
        double cold_hist_len_m = 12.0;
        double min_hist_peak = 4.0;
        // per-line sanity
        double fit_rms_max = 0.30, heading_max = 0.40, curv_max = 0.010;   // c2 = 1/(2R): R >= 50 m
        // pair sanity
        double lane_width_default = 3.5, lane_width_min = 2.8, lane_width_max = 4.3;
        double width_change_max = 0.9;        // |w(far) - w(near)|: lines must be ~parallel
        // temporal
        double jump_m = 0.6; int jump_confirm = 3;
        double step_m = 0.25, step_rate = 1.0;      // max offset change per update: 0.25 m + 1 m/s * dt
        double width_alpha = 0.05; int width_min_pts = 150, width_min_win = 4;
        double tau_out = 0.15;                      // display glide (real <-> synthesised switch)
        // Kalman (per side): process noise and measurement noise model
        double kf_lat_acc = 0.6;             // m/s^2 lateral acceleration of the lines (steering)
        double kf_q_c0 = 1e-4, kf_q_c1 = 1.5e-3, kf_q_c2 = 1e-6;   // random walk per second
        double kf_rate_tau = 1.5;            // s: lateral rate decays without measurements
        double kf_r0 = 0.03, kf_r_rms = 1.5; // init: sigma_c0 = r0 + r_rms * rms / sqrt(rows)
        double kf_r_infl = 16.0;             // correlation of neighbouring BEV rows (variance inflation)
        double conf_gain = 0.40, conf_decay_s = 0.7, conf_valid = 0.35, conf_drop = 0.05;
        double max_extrapolate_s = 0.0;     // >0: extrapolate offset with the lateral rate (off: it ratchets lines outward)
        double stale_s = 1.0;               // a side without measurements this long is synthesised from the other
        // hold & predict: when both lines are lost (worn or missing paint, junction, glare, a truck
        // over the markings) the last lane is kept this long (ADAS_LANE_HOLD_S, 0 = off), moved
        // with the decaying lateral rate it had (at most hold_drift_max_m); it never warns
        double hold_s = [] { const char* e = getenv("ADAS_LANE_HOLD_S"); return e ? std::max(0.0, atof(e)) : 2.5; }();
        double hold_drift_max_m = 0.4;
        double width_tol_m = 0.6;           // once the width is known, new lines must agree with it
        // LDW
        double car_half_width_m = 0.92;
        double ldw_ref_z_max = 8.0;          // m: lines for the LDW margins are taken at min(nearest visible z, this)
        double z_far_draw = 30.0;
        // Departure (level 2) is an EVENT, raised once per line crossing: the wheel 0.30 m past the
        // line (ISO 17361 latest warning line), not moving back. It is held depart_hold_s, then that
        // crossing stays quiet until the wheel is back depart_rearm_m inside. Tuned on a dashcam
        // clip with its own LDW as reference: drivers often run for minutes with a wheel ON the
        // dashed line; a margin threshold alone then warned 50-75 % of the time.
        double drift_margin_m = 0.0, depart_margin_m = -0.30;   // amber: wheel on the line
        double depart_rearm_m = 0.30, depart_hold_s = 2.5;
        double depart_deeper_m = 0.40;      // still over the line: warn again once the wheel is this much further out
        double lane_change_jump_m = 1.2, lane_change_quiet_s = 2.0;
        double opposite_block_s = 5.0;      // after a departure, none the other way for this long   // tracked lane swapped under the car
        double tlc_warn_s = 0.0, tlc_margin_m = 0.35;                  // 0 = off (warned on every wobble)
        double debounce_up_s = 0.25, debounce_down_s = 0.40;
    };

    LaneDetector() { alloc(); }
    explicit LaneDetector(const Params& p) : m_p(p) { alloc(); }
    const BevTransformer& bevTransformer() const { return m_bevT; }

    // Straight / curve ahead. The curvature of a single frame is noisy (a few dashes decide c2:
    // on a straight motorway single frames said R = 500 m), so the class follows the MEDIAN
    // curvature of the last 1.5 s, and needs a clear margin to change: enter a curve below
    // R = 450 m, leave it again above R = 800 m.
    void roadShape(double t, LaneOutput& o) {
        const double k = 2.0 * 0.5 * (o.left.c2 + o.right.c2);                  // 1/m, + = bends right
        m_kHist.emplace_back(t, k);
        while (!m_kHist.empty() && t - m_kHist.front().first > m_p.shape_window_s) m_kHist.erase(m_kHist.begin());
        m_kSort.clear();
        for (const auto& q : m_kHist) m_kSort.push_back(q.second);
        std::nth_element(m_kSort.begin(), m_kSort.begin() + m_kSort.size() / 2, m_kSort.end());
        m_kappa = m_kSort[m_kSort.size() / 2];
        const double r = std::abs(m_kappa) > 1e-6 ? 1.0 / std::abs(m_kappa) : 1e6;
        if (m_shape == 0 && r < m_p.curve_enter_r_m) m_shape = m_kappa > 0 ? 1 : -1;
        else if (m_shape != 0 && (r > m_p.curve_exit_r_m || (m_kappa > 0) != (m_shape > 0))) m_shape = 0;
        o.road_shape = m_shape;
        o.curve_radius_m = m_shape ? r : 0.0;
    }

    void reset() {
        m_kappa = 0.0; m_shape = 0; m_kHist.clear();
        m_side[0] = Side(); m_side[1] = Side();
        m_width = m_p.lane_width_default; m_widthN = 0;
        m_outT = -1.0; m_hadOut = false; m_holdT0 = -1.0; m_lastRate = 0.0; m_wasHeld = false;
        m_lastT = -1; m_lvl = 0; m_cand = -1;
        m_armed[0] = m_armed[1] = true; m_alertSide = -1; m_alertUntil = m_quietUntil = -1.0; m_alertT = -1e9; m_offHist.clear(); m_offAll.clear();
        m_status = "NO_LANE"; m_text = "KHONG THAY VACH LAN";
        m_bev.setTo(0);
        for (auto& w : m_dbgWin) w.clear();
    }

    /** Call EVERY camera frame (t = steady clock seconds). Glides the display. */
    void predict(double t) {
        const double dt = (m_lastT < 0) ? 0.0 : std::clamp(t - m_lastT, 0.0, 0.5);
        m_lastT = t;
        if (dt <= 0) return;
        for (auto& s : m_side) {
            if (!s.init) continue;
            s.predict(dt, m_p);
            s.conf *= std::exp(-dt / m_p.conf_decay_s);
            if (s.conf < m_p.conf_drop) s = Side();
        }
    }

    /** Fresh mask (frame-sized CV_8UC1, AI and/or classic). Call after predict(). */
    void update(const cv::Mat& mask, bool mask_valid, const RoadGeometry& g) {
        if (!g.valid() || mask.empty() || !mask_valid || mask.type() != CV_8UC1) return;
        if (!warp(mask, g)) return;
        const double t = m_lastT;

        Fit fit[2];
        for (int s = 0; s < 2; ++s) fit[s] = search(s, g);

        // a crossed line belongs to the other side (lane change)
        if (fit[0].ok && fit[0].m.c0 > g.car_x + 0.15 && !fit[1].ok) {
            fit[1] = fit[0]; fit[0].ok = false;
            m_side[1] = m_side[0]; m_side[0] = Side();
        } else if (fit[1].ok && fit[1].m.c0 < g.car_x - 0.15 && !fit[0].ok) {
            fit[0] = fit[1]; fit[1].ok = false;
            m_side[0] = m_side[1]; m_side[1] = Side();
        }

        // after a lane change with BOTH old lines still in view the tracker kept the old lane: the
        // "left" line sat 1.5 m right of the car (offset -3.3 m, "drifting left" in the new lane).
        // A left line clearly right of the car centre is the new lane's RIGHT line (and the old
        // right line the next one out): hand it over and search the new left line afresh.
        // Only when the other side is a different line a lane further out: a right window that
        // slid onto the LEFT line (both fits on one line) is a lost line, not a lane change.
        // (calibrated geometry only: with a default horizon 0.1 H off the metres are too wrong to
        // tell where the car centre is, and it starved the calibration of lane samples)
        if (m_geomCalibrated) {
            const double zn = nearZ(g);
            const bool apart = fit[0].ok && fit[1].ok && fit[1].m.x(zn) - fit[0].m.x(zn) > m_p.lane_width_min;
            if (fit[0].ok && fit[0].m.x(zn) > g.car_x + 0.8) {
                if (!fit[1].ok || apart) { fit[1] = fit[0]; m_side[1] = m_side[0]; m_side[0] = Side(); }
                fit[0].ok = false;
            } else if (fit[1].ok && fit[1].m.x(zn) < g.car_x - 0.8) {
                if (!fit[0].ok || apart) { fit[0] = fit[1]; m_side[0] = m_side[1]; m_side[1] = Side(); }
                fit[1].ok = false;
            }
        }

        // pair sanity: plausible width, parallel lines
        if (fit[0].ok && fit[1].ok) {
            const double zn = nearZ(g), zf = zn + 15.0;
            const double wn = fit[1].m.x(zn) - fit[0].m.x(zn);
            const double wf = fit[1].m.x(zf) - fit[0].m.x(zf);
            const bool widthOff = m_widthN >= 5 && std::abs(wn - m_width) > m_p.width_tol_m;
            if (wn < m_p.lane_width_min || wn > m_p.lane_width_max || std::abs(wf - wn) > m_p.width_change_max || widthOff) {
                // keep the line that agrees with its track / has more support
                const double eL = m_side[0].init ? std::abs(fit[0].m.c0 - m_side[0].target.c0) : 9.0;
                const double eR = m_side[1].init ? std::abs(fit[1].m.c0 - m_side[1].target.c0) : 9.0;
                const int worse = (eL != eR) ? (eL > eR ? 0 : 1) : (fit[0].n < fit[1].n ? 0 : 1);
                fit[worse].ok = false;
            } else {
                if (std::min(fit[0].n, fit[1].n) >= m_p.width_min_pts && std::min(fit[0].win, fit[1].win) >= m_p.width_min_win) {
                    m_width += (m_widthN < 5 ? 0.3 : m_p.width_alpha) * (wn - m_width);
                    ++m_widthN;
                }
                // parallel on the ground: one joint fit with shared heading / curvature
                if (!jointFit(fit[0], fit[1])) {
                    const double wl = fit[0].n / (fit[0].rms + 0.05), wr = fit[1].n / (fit[1].rms + 0.05);
                    const double c1 = (fit[0].m.c1 * wl + fit[1].m.c1 * wr) / (wl + wr);
                    const double c2 = (fit[0].m.c2 * wl + fit[1].m.c2 * wr) / (wl + wr);
                    fit[0].m.c1 = fit[1].m.c1 = c1;
                    fit[0].m.c2 = fit[1].m.c2 = c2;
                }
            }
        } else {
            // single line: must sit where a lane line can be, and agree with the other (tracked) line
            for (int s = 0; s < 2; ++s) {
                if (!fit[s].ok) continue;
                const double ax = std::abs(fit[s].m.c0 - g.car_x);
                if (ax > m_p.lane_width_max - 0.3) { fit[s].ok = false; continue; }
                const Side& o = m_side[1 - s];
                if (m_widthN >= 5 && o.init && o.conf >= m_p.conf_valid && t - o.lastMeasT < m_p.stale_s) {
                    const double expect = o.target.c0 + (s == 0 ? -m_width : m_width);
                    if (std::abs(fit[s].m.c0 - expect) > m_p.width_tol_m) fit[s].ok = false;
                }
            }
        }
        for (int s = 0; s < 2; ++s) {
            m_lastPts[s] = fit[s].ok ? fit[s].n : 0;
            if (fit[s].ok) m_side[s].measure(fit[s], t, m_p);
        }
    }

    /** Output for this frame (after predict()/update()). */
    LaneOutput output(const RoadGeometry& g, double t, bool turn_left = false, bool turn_right = false) {
        LaneOutput o;
        o.width_m = m_width;
        o.conf_left = m_side[0].conf;
        o.conf_right = m_side[1].conf;
        o.pts_left = m_lastPts[0];
        o.pts_right = m_lastPts[1];
        const bool freshL = t - m_side[0].lastMeasT < m_p.stale_s, freshR = t - m_side[1].lastMeasT < m_p.stale_s;
        bool realL = m_side[0].init && m_side[0].conf >= m_p.conf_valid;
        bool realR = m_side[1].init && m_side[1].conf >= m_p.conf_valid;
        if (realL && realR && !freshL && freshR) realL = false;     // stale side: synthesise it from the live one
        if (realL && realR && !freshR && freshL) realR = false;
        if (realL) o.left = m_side[0].shown;
        if (realR) o.right = m_side[1].shown;
        if (realL && !realR) { o.right = o.left; o.right.c0 += m_width; o.right_synth = true; }
        if (realR && !realL) { o.left = o.right; o.left.c0 -= m_width; o.left_synth = true; }
        o.left_trk = realL ? m_side[0].target : o.left;
        o.right_trk = realR ? m_side[1].target : o.right;
        if (realL && !realR) { o.right_trk = o.left_trk; o.right_trk.c0 += m_width; }
        if (realR && !realL) { o.left_trk = o.right_trk; o.left_trk.c0 -= m_width; }
        if (realL || realR) m_holdT0 = -1.0;
        else if (m_hadOut && !turn_left && !turn_right) {          // just lost both: hold the shown lane
            if (m_holdT0 < 0) { m_holdT0 = t; m_hold[0] = m_out[0]; m_hold[1] = m_out[1]; }
            const double th = t - m_holdT0;
            if (th < m_p.hold_s) {
                const double tau = m_p.kf_rate_tau;
                const double d = std::clamp(m_lastRate * tau * (1.0 - std::exp(-th / tau)), -m_p.hold_drift_max_m, m_p.hold_drift_max_m);
                o.left = m_hold[0]; o.right = m_hold[1];
                o.left.c0 += d; o.right.c0 += d;
                o.left_trk = o.left; o.right_trk = o.right;
                o.left_synth = o.right_synth = o.held = true;
                m_out[0] = o.left; m_out[1] = o.right;
            }
        }
        if (realL || realR) {                          // display glide: real <-> synthesised never jumps
            const double dt = (m_outT < 0) ? 0.0 : std::clamp(t - m_outT, 0.0, 0.5);
            // re-acquired after a hold: snap to the measurement (a glide from the predicted lane
            // could cross the departure margin on its way)
            if (!m_hadOut || m_wasHeld || dt <= 0) { m_out[0] = o.left; m_out[1] = o.right; }
            else {
                const double a = 1.0 - std::exp(-dt / m_p.tau_out);
                LaneModel* tgt[2] = {&o.left, &o.right};
                for (int k = 0; k < 2; ++k) {
                    m_out[k].c0 += a * (tgt[k]->c0 - m_out[k].c0);
                    m_out[k].c1 += a * (tgt[k]->c1 - m_out[k].c1);
                    m_out[k].c2 += a * (tgt[k]->c2 - m_out[k].c2);
                }
            }
            o.left = m_out[0]; o.right = m_out[1];
        }
        m_hadOut = realL || realR || o.held;
        m_wasHeld = o.held;
        m_outT = t;
        o.left_valid = realL || o.left_synth;
        o.right_valid = realR || o.right_synth;
        o.has_lane = realL || realR || o.held;

        int rawLevel = 0;
        std::string rawStatus = "NO_LANE", rawText = "KHONG THAY VACH LAN";
        if (o.has_lane) {
            // lines are measured where the road becomes visible (just past the hood), not
            // extrapolated to z = 0: from 5-6 m a heading error of 0.1 put them 0.6 m off and a
            // car riding near a line flashed DEPARTURE. A real heading towards the line still
            // shows (earlier), like a short look-ahead.
            const double zr = std::clamp(nearZ(g), 0.0, m_p.ldw_ref_z_max);
            const double xl = o.left.x(zr), xr = o.right.x(zr);
            o.offset_m = g.car_x - 0.5 * (xl + xr);
            o.margin_left_m = (g.car_x - m_p.car_half_width_m) - xl;
            o.margin_right_m = xr - (g.car_x + m_p.car_half_width_m);

            double rate = 0.0; int n = 0;                     // lines move left when the car moves right
            if (realL) { rate += m_side[0].rate; ++n; }
            if (realR) { rate += m_side[1].rate; ++n; }
            o.lat_vel_mps = n ? -rate / n : 0.0;
            if (n) m_lastRate = rate / n;
            if (o.lat_vel_mps > 0.05) { o.tlc_s = std::max(0.0, o.margin_right_m) / o.lat_vel_mps; o.tlc_side = +1; }
            else if (o.lat_vel_mps < -0.05) { o.tlc_s = std::max(0.0, o.margin_left_m) / -o.lat_vel_mps; o.tlc_side = -1; }

            rawStatus = "NORMAL"; rawText = "DI DUNG GIUA LAN";
            if (o.held) { rawStatus = "HOLD"; rawText = "VACH MO: GIU LAN DU DOAN"; }
            // a line hidden under the hood while the car rolls over it is synthesised from the other
            // (real) line and the learned width: that is still where the line is, so it may warn
            // (it used to wait until the line came out from under the car, ~1.5 s late)
            const bool widthKnown = m_widthN >= 5;
            const bool canL = (realL || (o.left_synth && realR && widthKnown)) && !turn_left;
            const bool canR = (realR || (o.right_synth && realL && widthKnown)) && !turn_right;
            const bool tlcL = canL && o.tlc_side < 0 && o.tlc_s >= 0 && o.tlc_s < m_p.tlc_warn_s && o.margin_left_m < m_p.tlc_margin_m;
            const bool tlcR = canR && o.tlc_side > 0 && o.tlc_s >= 0 && o.tlc_s < m_p.tlc_warn_s && o.margin_right_m < m_p.tlc_margin_m;

            // lane change: once the car is over the line the tracker swaps to the next lane and the
            // offset jumps by about a lane width; the other side of the new lane is then "crossed" too
            // (both lines real: a synthesised side follows the live one and its offset is no proof)
            while (!m_offHist.empty() && t - m_offHist.front().first > 0.5) m_offHist.erase(m_offHist.begin());
            if (!(realL && realR)) m_offHist.clear();
            int crossed = -1;                                   // side of a lane change just completed
            // a real swap: the offset flips sign and the car is near a line on both sides of it
            // (a tracking glitch moves it 0.6 -> -0.6 around the centre)
            const double off0 = m_offHist.empty() ? 0.0 : m_offHist.front().second;
            if (!m_offHist.empty() && std::abs(o.offset_m - off0) > m_p.lane_change_jump_m &&
                off0 * o.offset_m < 0 && std::min(std::abs(off0), std::abs(o.offset_m)) > 0.25 * o.width_m) {
                crossed = o.offset_m < off0 ? 1 : 0;           // offset + -> - : over the right line
                m_quietUntil = t + m_p.lane_change_quiet_s;
                m_armed[0] = m_armed[1] = false;
                m_offHist.clear();
            }
            if (realL && realR) m_offHist.emplace_back(t, o.offset_m);
            // re-arm a side once the wheel is clearly back inside
            if (o.margin_left_m > m_p.depart_margin_m + m_p.depart_rearm_m) m_armed[0] = true;
            if (o.margin_right_m > m_p.depart_margin_m + m_p.depart_rearm_m) m_armed[1] = true;
            const bool quiet = t < m_quietUntil;
            // the far side of a crossing: once over the line the tracker hands the car to the next
            // lane, whose OTHER line is the one just crossed. If the lines were lost on the way
            // over (no clean jump seen) that looked like a new departure the other way.
            const bool blockOpp = t < m_alertT + m_p.opposite_block_s;
            // a wheel riding the line (no re-arm) that then goes clearly further out is a new departure
            const bool deeperL = !m_armed[0] && m_alertSide == 0 && o.margin_left_m < m_alertMargin - m_p.depart_deeper_m;
            const bool deeperR = !m_armed[1] && m_alertSide == 1 && o.margin_right_m < m_alertMargin - m_p.depart_deeper_m;
            const bool depL = canL && (m_armed[0] || deeperL) && !quiet && !(blockOpp && m_alertSide == 1) && o.lat_vel_mps <= 0.05 && (o.margin_left_m <= m_p.depart_margin_m || tlcL);
            const bool depR = canR && (m_armed[1] || deeperR) && !quiet && !(blockOpp && m_alertSide == 0) && o.lat_vel_mps >= -0.05 && (o.margin_right_m <= m_p.depart_margin_m || tlcR);
            // a completed lane change that no warning covered (lines lost in the glare, lateral
            // offset off): warn now, the crossing did happen
            const bool missed = crossed >= 0 && t - m_alertT > 3.0 && !(crossed == 0 ? turn_left : turn_right);
            // every offset of the last 1.5 s (synthesised sides included): the side of a crossing
            while (!m_offAll.empty() && t - m_offAll.front().first > 1.5) m_offAll.erase(m_offAll.begin());
            m_offAll.emplace_back(t, o.offset_m);
            if (depL || depR || missed) {
                m_alertSide = missed ? crossed : depL ? 0 : 1;
                // mid-crossing the tracker may already hand the line over to the next lane: the car
                // centre is then beyond the "departed" line and the offset changed sign. The car is
                // leaving on the side it came from, not the one the new lane names.
                const double mSide = m_alertSide == 0 ? o.margin_left_m : o.margin_right_m;
                const double offA = m_offAll.front().second;
                if (!missed && mSide < -m_p.car_half_width_m && offA * o.offset_m < 0 && std::abs(offA) > 0.3)
                    m_alertSide = offA > 0 ? 1 : 0;
                m_alertUntil = t + m_p.depart_hold_s;
                m_alertT = t;
                m_alertMargin = missed ? -9.0 : m_alertSide == 0 ? o.margin_left_m : o.margin_right_m;
                m_armed[0] = m_armed[1] = false;
            }
            if (o.held) {                                   // predicted lane: never warns (as with no lane)
            } else if (t < m_alertUntil && m_alertSide == 0 && !turn_left) {      // held: one alert per crossing
                rawLevel = 2; rawStatus = "DEPARTURE_LEFT"; rawText = "CANH BAO: LECH TRAI!";
            } else if (t < m_alertUntil && m_alertSide == 1 && !turn_right) {
                rawLevel = 2; rawStatus = "DEPARTURE_RIGHT"; rawText = "CANH BAO: LECH PHAI!";
            } else if (canL && o.margin_left_m < m_p.drift_margin_m) {
                rawLevel = 1; rawStatus = "DRIFT_LEFT"; rawText = "Bam mep trai";
            } else if (canR && o.margin_right_m < m_p.drift_margin_m) {
                rawLevel = 1; rawStatus = "DRIFT_RIGHT"; rawText = "Bam mep phai";
            }
            buildPolylines(g, o);
            roadShape(t, o);
        } else {
            m_kappa = 0.0; m_shape = 0; m_kHist.clear();
        }

        if (rawLevel == m_lvl) { m_cand = -1; m_status = rawStatus; m_text = rawText; }
        else {
            if (m_lvl == 0 && o.has_lane) { m_status = o.held ? "HOLD" : "NORMAL"; m_text = o.held ? "VACH MO: GIU LAN DU DOAN" : "DI DUNG GIUA LAN"; }   // not a stale NO_LANE while debouncing
            if (m_cand != rawLevel) { m_cand = rawLevel; m_candT = t; }
            const double need = rawLevel > m_lvl ? m_p.debounce_up_s : m_p.debounce_down_s;
            if (t - m_candT >= need) { m_lvl = rawLevel; m_status = rawStatus; m_text = rawText; m_cand = -1; }
        }
        if (!o.has_lane) { m_lvl = 0; m_status = rawStatus; m_text = rawText; }
        o.alert_level = m_lvl; o.status = m_status; o.text = m_text;
        return o;
    }

    /** Debug inset: BEV mask (grey), search windows (yellow), fitted lines (red/blue). */
    void drawDebug(cv::Mat& bgr, int inset_h = 0) const {
        if (bgr.empty() || m_bev.empty()) return;
        if (inset_h <= 0) inset_h = bgr.rows * 2 / 3;
        cv::Mat c;
        cv::cvtColor(m_bev, c, cv::COLOR_GRAY2BGR);
        c *= 0.6;
        const cv::Scalar winCol(0, 220, 255), fitCol[2] = {cv::Scalar(60, 60, 255), cv::Scalar(255, 120, 40)};
        for (int s = 0; s < 2; ++s) {
            for (const auto& r : m_dbgWin[s]) cv::rectangle(c, r, winCol, 1);
            if (!m_side[s].init) continue;
            std::vector<cv::Point> pl;
            for (double z = 0.5; z < m_p.z_max; z += 1.0) pl.push_back(toBev(m_side[s].shown.x(z), z));
            cv::polylines(c, std::vector<std::vector<cv::Point>>{pl}, false, fitCol[s], 2);
        }
        cv::line(c, toBev(0.0, 0.0), toBev(0.0, 3.0), cv::Scalar(0, 255, 0), 2);   // ego
        const int iw = std::max(8, int(std::lround(double(c.cols) * inset_h / c.rows)));
        cv::Mat small;
        cv::resize(c, small, cv::Size(iw, inset_h), 0, 0, cv::INTER_NEAREST);
        const cv::Rect dst(bgr.cols - iw - 4, 4, iw, inset_h);
        if ((dst & cv::Rect(0, 0, bgr.cols, bgr.rows)) == dst) {
            small.copyTo(bgr(dst));
            cv::rectangle(bgr, dst, cv::Scalar(200, 200, 200), 1);
        }
    }

    const cv::Mat& bev() const { return m_bev; }
    const Params& params() const { return m_p; }
    /** Half the car's body width [m] (vehicle settings page): the margins to the lane lines. */
    void setCarHalfWidth(double hw) { m_p.car_half_width_m = std::clamp(hw, 0.5, 1.5); }
    double laneWidth() const { return m_width; }
    void setGeometryCalibrated(bool c) { m_geomCalibrated = c; }

private:
    struct Fit { LaneModel m; double rms = 1.0; int n = 0; int rows = 0; double span = 0.0; int win = 0; bool ok = false;
                 cv::Matx33d cov = cv::Matx33d::eye();      // covariance of (c0, c1, c2) from the LS normal matrix
                 const std::vector<cv::Point2d>* pts = nullptr; const std::vector<double>* w = nullptr; };   // points + final robust weights (joint fit)

    /**
     * Per-side Kalman filter, state s = [c0, c0_rate, c1, c2].
     * predict() runs every camera frame (smooth 30 FPS output, lateral rate for TLC);
     * a measurement's weight comes from its fit quality (residual, support, range span):
     * a noisy fit from a few speckles barely moves the line, a long clean fit locks it.
     * Big jumps are not filtered through: they need `jump_confirm` agreeing fits and then
     * re-initialise (lane change / re-acquisition).
     */
    struct Side {
        bool init = false;
        cv::Matx41d s = cv::Matx41d::zeros();
        cv::Matx44d P = cv::Matx44d::eye();
        LaneModel target, shown;           // posterior / per-frame prediction (same filter)
        double conf = 0.0, rate = 0.0, lastMeasT = -1.0, lastC0 = 0.0;
        int jumps = 0;

        LaneModel model() const { LaneModel m; m.c0 = s(0); m.c1 = s(2); m.c2 = s(3); return m; }

        void predict(double dt, const Params& p) {
            if (!init || dt <= 0) return;
            cv::Matx44d F = cv::Matx44d::eye(); F(0, 1) = dt;
            s = F * s;
            s(1) *= std::exp(-dt / p.kf_rate_tau);                 // lateral rate decays without data
            cv::Matx44d Q = cv::Matx44d::zeros();
            const double qa = p.kf_lat_acc * p.kf_lat_acc;
            Q(0, 0) = qa * dt * dt * dt * dt / 4.0 + p.kf_q_c0 * dt;
            Q(0, 1) = Q(1, 0) = qa * dt * dt * dt / 2.0;
            Q(1, 1) = qa * dt * dt;
            Q(2, 2) = p.kf_q_c1 * dt;
            Q(3, 3) = p.kf_q_c2 * dt;
            P = F * P * F.t() + Q;
            shown = model();
            rate = s(1);
        }

        void measure(const Fit& f, double t, const Params& p) {
            const double dt = t - lastMeasT;
            const double step = std::min(p.jump_m, p.step_m + p.step_rate * std::max(0.0, dt));
            const bool far = init && std::abs(f.m.c0 - s(0)) > step;
            if (far && jumps + 1 < p.jump_confirm) { ++jumps; return; }   // outlier: wait for confirmation
            // measurement noise from the fit quality
            const double rows = std::max(4.0, double(f.rows));
            const double s0 = p.kf_r0 + p.kf_r_rms * f.rms / std::sqrt(rows);
            const double span = std::max(5.0, f.span);
            const double s1 = 2.0 * s0 / span + 0.002, s2 = 2.0 * s1 / span + 2e-5;
            if (!init || far) {                       // first sight, or the line really moved (lane change, re-acquire)
                s = cv::Matx41d(f.m.c0, 0.0, f.m.c1, f.m.c2);
                P = cv::Matx44d::zeros();
                P(0, 0) = s0 * s0; P(1, 1) = 0.25; P(2, 2) = s1 * s1; P(3, 3) = s2 * s2 + 1e-6;
                init = true; conf = std::max(conf, 0.4); jumps = 0;
                lastMeasT = t; lastC0 = f.m.c0;
                target = shown = model(); rate = 0.0;
                return;
            }
            jumps = 0;
            cv::Matx<double, 3, 4> Hm = cv::Matx<double, 3, 4>::zeros();
            Hm(0, 0) = 1; Hm(1, 2) = 1; Hm(2, 3) = 1;
            // full (correlated) LS covariance: an extrapolated c0 that depends on a noisy c1/c2
            // is down-weighted correctly; plus a floor for model error
            cv::Matx33d R = f.cov;
            R(0, 0) += p.kf_r0 * p.kf_r0; R(1, 1) += 1e-6; R(2, 2) += 1e-9;
            (void)s1; (void)s2;
            const cv::Matx31d z(f.m.c0, f.m.c1, f.m.c2);
            const cv::Matx31d y = z - Hm * s;
            const cv::Matx33d S = Hm * P * Hm.t() + R;
            const cv::Matx<double, 4, 3> K = P * Hm.t() * S.inv();
            s = s + K * y;
            P = (cv::Matx44d::eye() - K * Hm) * P;
            lastMeasT = t; lastC0 = f.m.c0;
            target = shown = model(); rate = s(1);
            conf = std::min(1.0, conf + p.conf_gain);
        }
    };

    Params m_p;
    Side   m_side[2];
    double m_width = 3.5;
    int    m_widthN = 0;              // number of width measurements (width "known" after 5)
    double m_lastT = -1.0;
    int    m_lvl = 0, m_cand = -1;
    bool   m_armed[2] = {true, true};
    int    m_alertSide = -1;
    double m_alertUntil = -1.0, m_quietUntil = -1.0, m_alertT = -1e9, m_alertMargin = 0.0;
    bool m_geomCalibrated = true;
    double m_kappa = 0.0;
    std::vector<std::pair<double, double>> m_kHist;   // (t, curvature) of the last shape_window_s
    std::vector<double> m_kSort;
    int m_shape = 0;
    std::vector<std::pair<double, double>> m_offHist, m_offAll;   // (t, offset) of the last 0.5 s
    double m_candT = 0.0;
    int    m_lastPts[2] = {0, 0};
    LaneModel m_out[2];
    double m_outT = -1.0;
    bool   m_hadOut = false;
    LaneModel m_hold[2];              // lane shown when both lines were lost
    double m_holdT0 = -1.0;           // start of the current hold (-1: not holding)
    bool   m_wasHeld = false;
    double m_lastRate = 0.0;          // lines' lateral rate (m/s) while they were measured
    std::string m_status = "NO_LANE", m_text = "KHONG THAY VACH LAN";
    int    m_bw = 0, m_bh = 0;
    BevTransformer m_bevT;
    cv::Mat m_bev;
    std::vector<cv::Point2d> m_pts[2];   // window points per side (reserved once; both alive for the joint fit)
    std::vector<double> m_xs, m_wRow, m_wRob[2];
    std::vector<char> m_use;
    std::vector<cv::Rect> m_dbgWin[2];
    std::vector<float> m_hist, m_sm;
    cv::Mat m_lbl, m_stats, m_cent;
    std::vector<uchar> m_keep;
    int m_dropped = 0;

    void alloc() {
        BevTransformer::Params bp;
        bp.x_min = m_p.x_min; bp.x_max = m_p.x_max; bp.z_max = m_p.z_max; bp.res_x = m_p.res_x; bp.res_z = m_p.res_z;
        m_bevT = BevTransformer(bp);
        m_bw = m_bevT.width();
        m_bh = m_bevT.height();
        m_bev = cv::Mat::zeros(m_bh, m_bw, CV_8UC1);
        m_width = m_p.lane_width_default;
        const size_t cap = size_t(m_bw) * m_bh / 4;     // worst case: a quarter of the BEV lit
        for (int k = 0; k < 2; ++k) { m_pts[k].reserve(cap); m_wRob[k].reserve(cap); }
        m_xs.reserve(cap); m_wRow.reserve(cap); m_use.reserve(cap);
        m_hist.reserve(m_bw); m_sm.reserve(m_bw); m_keep.reserve(4096);
        for (auto& w : m_dbgWin) w.reserve(16);
    }

    cv::Point toBev(double x, double z) const { return m_bevT.toBev(x, z); }
    int colOf(double x) const { return m_bevT.colOf(x); }
    int rowOf(double z) const { return m_bevT.rowOf(z); }
    double xOf(int c) const { return m_bevT.xOf(c); }
    double zOf(int r) const { return m_bevT.zOf(r); }
    double nearZ(const RoadGeometry& g) const { return BevTransformer::nearZ(g); }

    bool warp(const cv::Mat& mask, const RoadGeometry& g) {
        if (!m_bevT.prepare(g)) return false;             // remap table cached; rebuilt only on geometry change
        m_bevT.warp(mask, m_bev, 64);
        // turn arrows / symbols in the lane centre are never lane paint
        if (m_p.centre_blank_m > 0) {
            const int ca = std::clamp(colOf(g.car_x - m_p.centre_blank_m), 0, m_bw);
            const int cb = std::clamp(colOf(g.car_x + m_p.centre_blank_m) + 1, 0, m_bw);
            if (cb > ca) m_bev.colRange(ca, cb).setTo(0);
        }
        if (m_p.clean_bev) cleanBev();
        return true;
    }

    /**
     * De-noise in the bird's-eye view: lane paint is a long, thin blob running along the
     * road (z). Keep a connected component only if it is
     *   long enough   : length_z >= min_len_m, and
     *   thin & aligned: length_z >= elong * width_x  (crosswalk bars, stop lines, glints,
     *                   cracks across the road, texture speckle and blobs all fail).
     * ~0.3 ms for the 240 x 400 BEV.
     */
    void cleanBev() {
        const int n = cv::connectedComponentsWithStats(m_bev, m_lbl, m_stats, m_cent, 8, CV_32S);
        if (n <= 1) return;
        m_keep.assign(n, 0);
        int dropped = 0;
        for (int i = 1; i < n; ++i) {
            const double lenZ = m_stats.at<int>(i, cv::CC_STAT_HEIGHT) * m_p.res_z;
            const double widX = m_stats.at<int>(i, cv::CC_STAT_WIDTH) * m_p.res_x;
            const int area = m_stats.at<int>(i, cv::CC_STAT_AREA);
            // mean thickness: area / rows; a long diagonal smear has a wide bbox but is still thin
            const double thick = double(area) / std::max(1, m_stats.at<int>(i, cv::CC_STAT_HEIGHT)) * m_p.res_x;
            const bool keep = lenZ >= m_p.min_blob_len_m && lenZ >= m_p.min_blob_elong * std::min(widX, 3.0 * thick + 0.1) &&
                              thick <= m_p.max_thickness_m;
            m_keep[i] = keep ? 255 : 0;
            dropped += !keep;
        }
        m_dropped = dropped;
        for (int r = 0; r < m_bev.rows; ++r) {
            const int* l = m_lbl.ptr<int>(r);
            uchar* b = m_bev.ptr<uchar>(r);
            for (int c = 0; c < m_bev.cols; ++c) if (b[c]) b[c] = m_keep[l[c]];
        }
    }

    // Find one line. side 0 = left, 1 = right.
    Fit search(int side, const RoadGeometry& g) {
        m_dbgWin[side].clear();
        const double zlo = nearZ(g), zhi = std::min(m_p.z_max - 1.0, zlo + m_p.search_len_m);
        const double sgn = side == 0 ? -1.0 : 1.0;

        // prior: own track > other track shifted by the lane width > histogram
        bool havePrior = false;
        LaneModel prior;
        const Side& me = m_side[side];
        const Side& other = m_side[1 - side];
        // Only the OTHER line is tracked: this one lies lane_width_min..max away from it. Search
        // that whole corridor (following the other line's heading/curve) and take the peak
        // nearest the learned width. A fixed "other + m_width" window (+-0.65 m) never found
        // the line when the width (or the metric scale of an uncalibrated camera) was off.
        bool corridor = false;
        double base = 0.0, want = 0.0;
        const double zref = zlo + 0.5 * std::min(m_p.cold_hist_len_m, zhi - zlo);
        if (me.init && me.conf > 0.2) { prior = me.target; havePrior = true; }
        else if (other.init && other.conf > 0.3) { corridor = true; base = other.target.x(zref); want = base + sgn * m_width; }

        double xc = 0.0;
        if (!havePrior) {
            const int r1 = std::clamp(rowOf(zlo), 0, m_bh), r0 = std::clamp(rowOf(std::min(zhi, zlo + m_p.cold_hist_len_m)), 0, m_bh);
            double lo = side == 0 ? g.car_x - m_p.cold_hi_m : g.car_x + m_p.cold_lo_m;
            double hi = side == 0 ? g.car_x - m_p.cold_lo_m : g.car_x + m_p.cold_hi_m;
            if (corridor) {
                lo = side == 0 ? base - m_p.lane_width_max : base + m_p.lane_width_min;
                hi = side == 0 ? base - m_p.lane_width_min : base + m_p.lane_width_max;
            }
            const int c0 = std::clamp(colOf(lo), 0, m_bw - 1), c1 = std::clamp(colOf(hi), 0, m_bw - 1);
            if (r1 - r0 < 5 || c1 - c0 < 5) return Fit();
            m_hist.assign(m_bw, 0.f);
            for (int r = r0; r < r1; ++r) {
                const uchar* p = m_bev.ptr<uchar>(r);
                // corridor: shift each row by the other line's lateral course so a curve stays one column
                const int dc = corridor ? int(std::lround((other.target.x(zOf(r)) - base) / m_p.res_x)) : 0;
                for (int c = c0; c <= c1; ++c) {
                    const int cc = c + dc;
                    if (cc >= 0 && cc < m_bw && p[cc]) m_hist[c] += 1.f;
                }
            }
            // 7-tap box smoothing; take the INNERMOST strong peak (>= 50 % of the best):
            // the ego line, not a curb or a car edge further out
            m_sm.assign(m_bw, 0.f);
            double best = 0.0;
            for (int c = c0 + 3; c <= c1 - 3; ++c) {
                double s = 0.0;
                for (int k = -3; k <= 3; ++k) s += m_hist[c + k];
                m_sm[c] = float(s / 7.0);
                best = std::max(best, double(m_sm[c]));
            }
            if (best < m_p.min_hist_peak) return Fit();
            const float thr = float(std::max(m_p.min_hist_peak, 0.5 * best));
            int bc = -1;
            if (corridor) {                                 // strong local maximum nearest the learned width
                double bestD = 1e9;
                for (int c = c0 + 3; c <= c1 - 3; ++c) {
                    if (m_sm[c] < thr || m_sm[c] < m_sm[c - 1] || m_sm[c] < m_sm[c + 1]) continue;
                    const double d = std::abs(xOf(c) - want);
                    if (d < bestD) { bestD = d; bc = c; }
                }
                if (bc < 0) return Fit();
                prior = other.target;                       // follow the other line's shape from here
                prior.c0 += xOf(bc) - base;
                havePrior = true;
            } else {                                        // INNERMOST strong peak
                const int dir = side == 0 ? -1 : 1;         // outward direction
                bc = side == 0 ? c1 - 3 : c0 + 3;
                while (bc >= c0 + 3 && bc <= c1 - 3 && m_sm[bc] < thr) bc += dir;
                if (bc < c0 + 3 || bc > c1 - 3) return Fit();
                while (bc + dir >= c0 + 3 && bc + dir <= c1 - 3 && m_sm[bc + dir] >= m_sm[bc]) bc += dir;   // climb to the peak
            }
            xc = xOf(bc);
        }

        std::vector<cv::Point2d>& pts = m_pts[side];
        pts.clear();
        const double dz = (zhi - zlo) / m_p.n_windows;
        double shift = 0.0;              // tracked mode: learned offset between prior and paint
        int empty = 0, hit = 0;
        for (int i = 0; i < m_p.n_windows; ++i) {
            const double za = zlo + i * dz, zb = za + dz, zm = 0.5 * (za + zb);
            double half;
            double centre;
            if (havePrior) { centre = prior.x(zm) + shift; half = m_p.win_half_track_m + m_p.win_half_per_m * zm; }
            else           { centre = xc; half = m_p.win_half_cold_m; }
            const int ra = std::clamp(rowOf(zb), 0, m_bh), rb = std::clamp(rowOf(za), 0, m_bh);
            const int ca = std::clamp(colOf(centre - half), 0, m_bw), cb = std::clamp(colOf(centre + half) + 1, 0, m_bw);
            if (rb <= ra || cb <= ca) { ++empty; continue; }
            m_dbgWin[side].emplace_back(ca, ra, cb - ca, rb - ra);
            const size_t before = pts.size();
            for (int r = ra; r < rb; ++r) {
                const uchar* p = m_bev.ptr<uchar>(r);
                const double z = zOf(r);
                for (int c = ca; c < cb; ++c) if (p[c]) pts.emplace_back(xOf(c), z);
            }
            const int got = int(pts.size() - before);
            if (got < m_p.min_win_pix) { pts.resize(before); ++empty; continue; }
            {   // thickness = cells per occupied row * cell width; a vertical structure smears wide
                int rows = 0; double lastZ = 1e9;
                for (size_t k = before; k < pts.size(); ++k) if (pts[k].y != lastZ) { ++rows; lastZ = pts[k].y; }
                if (rows > 0 && double(got) / rows * m_p.res_x > m_p.max_thickness_m) { pts.resize(before); ++empty; continue; }
            }
            ++hit;
            // recentre on the median x of this window
            std::vector<double>& xs = m_xs; xs.clear();
            for (size_t k = before; k < pts.size(); ++k) xs.push_back(pts[k].x);
            std::nth_element(xs.begin(), xs.begin() + got / 2, xs.end());
            const double med = xs[got / 2];
            if (havePrior) shift = std::clamp(shift + 0.5 * (med - (prior.x(zm) + shift)), -m_p.max_shift_m, m_p.max_shift_m);
            else xc = med;
        }
        (void)empty;
        if (hit < (havePrior ? m_p.min_windows_prior : m_p.min_windows)) return Fit();
        Fit f = fitPoints(pts, side);
        f.win = hit;
        return f;
    }

    Fit fitPoints(const std::vector<cv::Point2d>& p, int side) {
        if (int(p.size()) < m_p.min_points) return Fit();
        double zmin = 1e9, zmax = -1e9;
        for (const auto& q : p) { zmin = std::min(zmin, q.y); zmax = std::max(zmax, q.y); }
        const double span = zmax - zmin;
        if (span < m_p.min_span_m) return Fit();
        // Curvature: fit the quadratic first (a straight robust fit would throw away the far,
        // bending paint as "outliers"), keep it only if the bend over the span is clearly
        // larger than the residual noise; otherwise refit as a straight line.
        Fit best;
        if (span >= m_p.curvature_span_m) {
            const Fit q = fitDeg(p, true, m_wRow, m_wRob[side]);
            const double bend = std::abs(q.m.c2) * span * span / 4.0;   // sagitta-like deviation [m]
            if (q.ok && bend > m_p.curv_sig * std::max(0.03, q.rms)) best = q;
        }
        if (!best.ok) best = fitDeg(p, false, m_wRow, m_wRob[side]);
        if (!best.ok) return Fit();
        best.span = span;
        best.ok = best.n >= m_p.min_points && best.rms < m_p.fit_rms_max && std::abs(best.m.c1) < m_p.heading_max &&
                  std::abs(best.m.c2) < m_p.curv_max;
        return best;
    }

    /**
     * Robust weighted least squares x(z):
     *   - every BEV row counts the same (a thick near stripe does not outvote thin far paint),
     *   - far rows are down-weighted (1 / (1 + 0.05 z)),
     *   - Tukey biweight IRLS (3 passes): clutter left in the windows gets weight 0 instead of
     *     dragging the line.
     * ok = solved (sanity checked by the caller).
     */
    Fit fitDeg(const std::vector<cv::Point2d>& p, bool curved, std::vector<double>& wRow, std::vector<double>& wRob) const {
        Fit f;
        const size_t N = p.size();
        wRow.assign(N, 1.0); wRob.assign(N, 1.0);
        for (size_t i = 0; i < N;) {                       // points of one BEV row are contiguous
            size_t j = i;
            while (j < N && p[j].y == p[i].y) ++j;
            const double w = 1.0 / double(j - i) / (1.0 + 0.05 * p[i].y);
            for (size_t k = i; k < j; ++k) wRow[k] = w;
            i = j;
        }
        double cT = 0.6;                                   // Tukey scale [m], tightened every pass
        for (int pass = 0; pass < 3; ++pass) {
            cv::Matx33d A = cv::Matx33d::zeros();
            cv::Matx31d b = cv::Matx31d::zeros();
            int n = 0;
            for (size_t i = 0; i < N; ++i) {
                const double w = wRow[i] * wRob[i];
                if (w <= 0) continue;
                const double z = p[i].y;
                const double r[3] = {1.0, z, z * z};
                for (int a = 0; a < 3; ++a) { b(a) += w * r[a] * p[i].x; for (int c = 0; c < 3; ++c) A(a, c) += w * r[a] * r[c]; }
                ++n;
            }
            if (n < m_p.min_points) return Fit();
            const double tr = A(0, 0);                          // ridge relative to the total weight
            A(2, 2) += curved ? 0.5 * tr : 1e9;
            A(1, 1) += 1e-3 * tr;
            const cv::Matx31d c = A.solve(b, cv::DECOMP_CHOLESKY);
            if (!std::isfinite(c(0)) || !std::isfinite(c(1)) || !std::isfinite(c(2))) return Fit();
            f.m.c0 = c(0); f.m.c1 = c(1); f.m.c2 = curved ? c(2) : 0.0;
            f.cov = A.inv(cv::DECOMP_CHOLESKY);           // scaled by rms^2 below
            // weighted residual + robust weights for the next pass
            double ss = 0.0, ws = 0.0; int m = 0, rows = 0; double lastY = 1e9;
            for (size_t i = 0; i < N; ++i) {
                const double e = p[i].x - f.m.x(p[i].y);
                const double w = wRow[i] * wRob[i];
                if (w > 0) { ss += w * e * e; ws += w; ++m; if (p[i].y != lastY) { ++rows; lastY = p[i].y; } }
            }
            f.rms = std::sqrt(ss / std::max(1e-9, ws));
            f.n = m; f.rows = rows;
            if (pass == 2) {
                // rows are not independent (paint edges, blur): inflate; floor the noise at 3 cm
                const double s2 = std::max(f.rms, 0.03) * std::max(f.rms, 0.03) * m_p.kf_r_infl;
                f.cov = f.cov * s2;
                if (!curved) { f.cov(2, 2) = 1e-10; f.cov(0, 2) = f.cov(2, 0) = f.cov(1, 2) = f.cov(2, 1) = 0.0; }
            }
            cT = std::max(0.12, 3.0 * f.rms);
            for (size_t i = 0; i < N; ++i) {
                const double u = std::abs(p[i].x - f.m.x(p[i].y)) / cT;
                wRob[i] = u < 1.0 ? (1.0 - u * u) * (1.0 - u * u) : 0.0;
            }
        }
        for (size_t i = 0; i < N; ++i) wRob[i] *= wRow[i];       // final combined weight
        f.pts = &p; f.w = &wRob;
        f.ok = true;
        return f;
    }

    /**
     * Joint "parallel lines" fit: x_L(z) = c0L + c1 z + c2 z^2, x_R(z) = c0R + c1 z + c2 z^2.
     * Both sides share heading and curvature, so a dashed / worn line borrows the shape of
     * the solid one instead of extrapolating its own noisy slope. Uses each side's robust
     * weights; returns false if the system is ill-conditioned.
     */
    bool jointFit(Fit& L, Fit& R) const {
        const bool curved = L.m.c2 != 0.0 || R.m.c2 != 0.0;
        cv::Matx44d A = cv::Matx44d::zeros();
        cv::Matx41d b = cv::Matx41d::zeros();
        auto acc = [&](const Fit& f, int side) {
            if (!f.pts || !f.w) return;
            const auto& P = *f.pts; const auto& Wt = *f.w;
            for (size_t i = 0; i < P.size(); ++i) {
                const double w = Wt[i];
                if (w <= 0) continue;
                const double z = P[i].y;
                const double r[4] = {side == 0 ? 1.0 : 0.0, side == 1 ? 1.0 : 0.0, z, z * z};
                for (int a = 0; a < 4; ++a) { b(a) += w * r[a] * P[i].x; for (int c = 0; c < 4; ++c) A(a, c) += w * r[a] * r[c]; }
            }
        };
        acc(L, 0); acc(R, 1);
        if (A(0, 0) <= 0 || A(1, 1) <= 0) return false;
        A(3, 3) += curved ? 0.5 * (A(0, 0) + A(1, 1)) : 1e9;
        A(2, 2) += 1e-3 * (A(0, 0) + A(1, 1));
        const cv::Matx41d c = A.solve(b, cv::DECOMP_CHOLESKY);
        if (!std::isfinite(c(0)) || !std::isfinite(c(1)) || !std::isfinite(c(2)) || !std::isfinite(c(3))) return false;
        const double c2 = curved ? c(3) : 0.0;
        double ss = 0.0, ws = 0.0;
        auto res = [&](const Fit& f, double c0) {
            const auto& P = *f.pts; const auto& Wt = *f.w;
            for (size_t i = 0; i < P.size(); ++i) {
                const double e = P[i].x - (c0 + c(2) * P[i].y + c2 * P[i].y * P[i].y);
                ss += Wt[i] * e * e; ws += Wt[i];
            }
        };
        res(L, c(0)); res(R, c(1));
        const double rms = std::sqrt(ss / std::max(1e-9, ws));
        if (rms > m_p.fit_rms_max) return false;                // the two lines are not parallel enough
        const cv::Matx44d C = A.inv(cv::DECOMP_CHOLESKY) * (std::max(rms, 0.03) * std::max(rms, 0.03) * m_p.kf_r_infl);
        const int idx[2][3] = {{0, 2, 3}, {1, 2, 3}};
        Fit* F[2] = {&L, &R};
        for (int s = 0; s < 2; ++s) {
            F[s]->m.c0 = c(s); F[s]->m.c1 = c(2); F[s]->m.c2 = c2;
            for (int a = 0; a < 3; ++a) for (int k = 0; k < 3; ++k) F[s]->cov(a, k) = C(idx[s][a], idx[s][k]);
            if (!curved) { F[s]->cov(2, 2) = 1e-10; F[s]->cov(0, 2) = F[s]->cov(2, 0) = F[s]->cov(1, 2) = F[s]->cov(2, 1) = 0.0; }
            F[s]->rms = rms;
        }
        return true;
    }

    void buildPolylines(const RoadGeometry& g, LaneOutput& o) const {
        const double zn = std::max(2.0, g.nearZ());
        double zf = std::max(zn + 2.0, m_p.z_far_draw);
        while (zf > zn + 2.0 && g.rowAtZ(zf) - g.vh < 6.0) zf -= 1.0;   // keep off the horizon
        const int N = 12;
        o.left_img.reserve(N); o.right_img.reserve(N);
        for (int i = 0; i < N; ++i) {
            const double z = zn * std::pow(zf / zn, double(i) / (N - 1));   // denser near the car
            const cv::Point2f pl = g.toImage(o.left.x(z), z), pr = g.toImage(o.right.x(z), z);
            o.left_img.emplace_back(cvRound(pl.x), cvRound(pl.y));
            o.right_img.emplace_back(cvRound(pr.x), cvRound(pr.y));
        }
        o.drivable_img = o.left_img;
        o.drivable_img.insert(o.drivable_img.end(), o.right_img.rbegin(), o.right_img.rend());
    }
};

// Drop-in alias: older code names the class LaneTracker.
using LaneTracker = LaneDetector;
