"""
=============================================================================
HỆ THỐNG THUẬT TOÁN ADAS (LDW + MULTI-OBJECT TRACKING + FCW)
  1. LDW: hành lang làn xe chủ từ vạch làn (RANSAC + điểm triệt tiêu), debounce theo
     thời gian, TLC (time-to-line-crossing) để cảnh báo sớm.
  2. Tracker: Kalman 8D, hysteresis làn, cut-in chuẩn hóa theo kích thước xe.
  3. FCW: cự ly (mặt phẳng đường + bề rộng xe), xe dẫn đầu cùng làn có hysteresis,
     TTC theo hồi quy tuyến tính trên timestamp thật; hỗ trợ THW nếu biết tốc độ xe chủ.
=============================================================================
"""
import os
import time
import math
import unicodedata

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


# =========================================================================
# VẼ CHỮ TIẾNG VIỆT (cv2.putText không hỗ trợ dấu)
# =========================================================================
_FONT_PATHS = [
    os.environ.get('ADAS_FONT', ''),
    r'C:\Windows\Fonts\segoeui.ttf',
    r'C:\Windows\Fonts\arial.ttf',
    r'C:\Windows\Fonts\tahoma.ttf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    '/usr/share/fonts/dejavu/DejaVuSans.ttf',
    '/usr/share/fonts/TTF/DejaVuSans.ttf',
    '/usr/share/fonts/truetype/liberation/LiberationSans-Regular.ttf',
    '/System/Library/Fonts/Supplemental/Arial.ttf',
]
_FONT_FILE = next((p for p in _FONT_PATHS if p and os.path.exists(p)), None)
_FONT_CACHE = {}


def _font(px):
    f = _FONT_CACHE.get(px)
    if f is None:
        f = ImageFont.truetype(_FONT_FILE, px)
        _FONT_CACHE[px] = f
    return f


def _ascii(text):
    t = text.replace('Đ', 'D').replace('đ', 'd')
    for a, b in (('→', '->'), ('←', '<-'), ('•', '*'), ('●', '*')):
        t = t.replace(a, b)
    return unicodedata.normalize('NFKD', t).encode('ascii', 'ignore').decode('ascii')


def _px(scale):
    return max(10, int(round(scale * 30)))


def text_size(text, scale=0.5, thickness=1):
    """Trả về (rộng, cao phần trên baseline) giống cv2.getTextSize."""
    if _FONT_FILE is None:
        (w, h), _ = cv2.getTextSize(_ascii(text), cv2.FONT_HERSHEY_SIMPLEX, scale, thickness)
        return w, h
    f = _font(_px(scale))
    asc, _desc = f.getmetrics()
    w = int(f.getlength(text)) if hasattr(f, 'getlength') else int(f.getsize(text)[0])
    return w, asc


def put_text(img, text, org, scale=0.5, color=(255, 255, 255), thickness=1):
    """Vẽ chữ (có dấu tiếng Việt) lên ảnh BGR tại chỗ. org = (x, y baseline)."""
    if _FONT_FILE is None:
        cv2.putText(img, _ascii(text), (int(org[0]), int(org[1])), cv2.FONT_HERSHEY_SIMPLEX,
                    scale, color, thickness, cv2.LINE_AA)
        return
    f = _font(_px(scale))
    asc, desc = f.getmetrics()
    sw = 1 if thickness >= 2 else 0
    txt_w = int(f.getlength(text)) if hasattr(f, 'getlength') else int(f.getsize(text)[0])
    w = txt_w + 2 * sw + 2
    h = asc + desc + 2 * sw + 2
    mask = Image.new('L', (w, h), 0)
    ImageDraw.Draw(mask).text((sw + 1, sw + 1), text, font=f, fill=255,
                              stroke_width=sw, stroke_fill=255)
    m = np.asarray(mask)
    x0 = int(org[0]) - (sw + 1)
    y0 = int(org[1]) - (sw + 1 + asc)
    H, W = img.shape[:2]
    x1, y1 = max(0, x0), max(0, y0)
    x2, y2 = min(W, x0 + w), min(H, y0 + h)
    if x2 <= x1 or y2 <= y1:
        return
    a = m[y1 - y0:y2 - y0, x1 - x0:x2 - x0].astype(np.float32)[..., None] / 255.0
    roi = img[y1:y2, x1:x2]
    col = np.array(color, dtype=np.float32)
    roi[:] = (roi.astype(np.float32) * (1.0 - a) + col * a).astype(np.uint8)


# =========================================================================
# LDW
# =========================================================================
class LaneDepartureWarning:
    def __init__(self, standard_lane_width_m=3.5, car_width_m=1.85,
                 warning_threshold_m=0.92, drift_threshold_m=0.70, depart_margin_m=0.05,
                 camera_height_m=1.35, default_horizon_ratio=0.50, bottom_ratio=0.85,
                 ego_x_ratio=0.5, debounce_up_s=0.25, debounce_down_s=0.20,
                 tlc_warn_s=0.5, tlc_margin_m=0.30):
        self.standard_lane_width_m = standard_lane_width_m
        self.car_width_m = car_width_m
        self.car_half_width_m = car_width_m / 2.0
        self.warning_threshold_m = warning_threshold_m
        self.drift_threshold_m = drift_threshold_m
        self.depart_margin_m = depart_margin_m
        self.depart_threshold_m = self.car_half_width_m + depart_margin_m
        self.camera_height_m = camera_height_m
        self.default_horizon_ratio = default_horizon_ratio
        self.bottom_ratio = bottom_ratio
        self.ego_x_ratio = ego_x_ratio
        self.debounce_up_s = debounce_up_s
        self.debounce_down_s = debounce_down_s
        self.tlc_warn_s = tlc_warn_s
        self.tlc_margin_m = tlc_margin_m
        self.alpha = 0.25
        self._rng = np.random.default_rng(12345)
        self.reset()

    def reset(self):
        self.smooth_horizon = None
        self.smooth_vp_x = None
        self._horizon_rejects = 0
        self.smooth_left = None
        self.smooth_right = None
        self.smooth_offset_m = 0.0
        self._lost_frames = 0
        self._last_good = None
        self._conf_level = 0
        self._conf_status = ("NORMAL", "ĐI ĐÚNG GIỮA LÀN")
        self._cand_level = None
        self._cand_t = 0.0
        self._prev_off = None
        self.offset_rate_mps = 0.0
        self.smooth_left_line = None
        self.smooth_right_line = None

    @staticmethod
    def _binary(mask, H, W):
        if mask is None:
            return None
        b = (mask > 0).astype(np.uint8)
        if b.shape[:2] != (H, W):
            b = cv2.resize(b, (W, H), interpolation=cv2.INTER_NEAREST)
        return b

    def detect_road_boundaries(self, ll_mask, da_mask, H, W):
        y_h = self.smooth_horizon if self.smooth_horizon is not None else self.default_horizon_ratio * H
        cap = int(H * self.bottom_ratio)
        da_bin = self._binary(da_mask, H, W)
        y_bottom = cap
        if da_bin is not None:
            valid_rows = np.where(np.sum(da_bin, axis=1) > W * 0.05)[0]
            if len(valid_rows) > 0:
                y_bottom = int(min(cap, valid_rows[-1] - 0.03 * H))
        y_bottom = int(max(y_bottom, y_h + 0.15 * H))
        y_bottom = int(min(y_bottom, H - 1))
        return int(round(y_h)), y_bottom

    def _collect_points(self, ll_bin, y0, y1, W, step=4):
        pts = []
        max_run = W * 0.08
        for y in range(int(y0), int(y1), step):
            idx = np.flatnonzero(ll_bin[y])
            if idx.size == 0:
                continue
            breaks = np.flatnonzero(np.diff(idx) > 1)
            starts = np.r_[0, breaks + 1]
            ends = np.r_[breaks, idx.size - 1]
            for s, e in zip(starts, ends):
                if idx[e] - idx[s] + 1 > max_run:
                    continue
                pts.append(((idx[s] + idx[e]) / 2.0, float(y)))
        return np.asarray(pts, dtype=np.float32) if pts else np.zeros((0, 2), np.float32)

    def _ransac_lines(self, pts, W, max_lines=6, tol=5.0, min_inliers=10, iters=80):
        lines = []
        pts = pts.copy()
        if len(pts) > 700:
            pts = pts[self._rng.choice(len(pts), 700, replace=False)]
        for _ in range(max_lines):
            n = len(pts)
            if n < min_inliers:
                break
            best_inl, best_cnt = None, 0
            for _ in range(iters):
                i, j = self._rng.choice(n, 2, replace=False)
                (x1, y1), (x2, y2) = pts[i], pts[j]
                if abs(y2 - y1) < 15:
                    continue
                a = (x2 - x1) / (y2 - y1)
                if not (0.2 <= abs(a) <= 8.0):
                    continue
                b = x1 - a * y1
                inl = np.abs(pts[:, 0] - (a * pts[:, 1] + b)) < tol
                cnt = int(inl.sum())
                if cnt > best_cnt:
                    best_cnt, best_inl = cnt, inl
            if best_inl is None or best_cnt < min_inliers:
                break
            sel = pts[best_inl]
            if sel[:, 1].max() - sel[:, 1].min() < 30:
                pts = pts[~best_inl]
                continue
            a, b = np.polyfit(sel[:, 1], sel[:, 0], 1)
            inl2 = np.abs(pts[:, 0] - (a * pts[:, 1] + b)) < tol * 1.5
            sel = pts[inl2]
            a, b = np.polyfit(sel[:, 1], sel[:, 0], 1)
            lines.append({'a': float(a), 'b': float(b), 'n': int(len(sel)), 'pts': sel})
            pts = pts[~inl2]
        return lines

    def _merge_close_lines(self, lines, y_ref, W):
        if len(lines) < 2:
            return lines
        thr = W * 0.025
        lines = sorted(lines, key=lambda L: L['a'] * y_ref + L['b'])
        merged = [lines[0]]
        for L in lines[1:]:
            P = merged[-1]
            if abs((L['a'] * y_ref + L['b']) - (P['a'] * y_ref + P['b'])) < thr:
                pts = np.vstack([P['pts'], L['pts']])
                a, b = np.polyfit(pts[:, 1], pts[:, 0], 1)
                merged[-1] = {'a': float(a), 'b': float(b), 'n': len(pts), 'pts': pts}
            else:
                merged.append(L)
        return merged

    def _update_horizon(self, lines, H):
        ys, xs, ws = [], [], []
        for i in range(len(lines)):
            for j in range(i + 1, len(lines)):
                Li, Lj = lines[i], lines[j]
                da = Li['a'] - Lj['a']
                if abs(da) < 0.35:
                    continue
                y = (Lj['b'] - Li['b']) / da
                if not (0.20 * H <= y <= 0.80 * H):
                    continue
                ys.append(y)
                xs.append(Li['a'] * y + Li['b'])
                ws.append(min(Li['n'], Lj['n']))
        if not ys:
            return
        order = np.argsort(ys)
        ys, xs, ws = np.array(ys)[order], np.array(xs)[order], np.array(ws)[order]
        cw = np.cumsum(ws)
        k = int(np.searchsorted(cw, cw[-1] / 2.0))
        y_meas, x_meas = float(ys[k]), float(xs[k])

        if self.smooth_horizon is None:
            self.smooth_horizon, self.smooth_vp_x = y_meas, x_meas
            return
        if abs(y_meas - self.smooth_horizon) > 0.10 * H:
            self._horizon_rejects += 1
            if self._horizon_rejects < 20:
                return
            self.smooth_horizon, self.smooth_vp_x = y_meas, x_meas
            self._horizon_rejects = 0
            return
        self._horizon_rejects = 0
        self.smooth_horizon = 0.08 * y_meas + 0.92 * self.smooth_horizon
        self.smooth_vp_x = 0.08 * x_meas + 0.92 * self.smooth_vp_x

    def extract_ego_lane_boundaries(self, ll_mask, H, W, y_h, y_bottom):
        cx = W * self.ego_x_ratio
        dy = max(y_bottom - y_h, 0.10 * H)
        expected_w = self.standard_lane_width_m * dy / self.camera_height_m

        ll_bin = self._binary(ll_mask, H, W)
        lines = []
        if ll_bin is not None:
            y0 = int(min(y_h + 0.06 * H, y_bottom - 30))
            pts = self._collect_points(ll_bin, y0, y_bottom, W)
            if len(pts) >= 12:
                lines = self._merge_close_lines(self._ransac_lines(pts, W), y_bottom, W)
                if len(lines) >= 2:
                    self._update_horizon(lines, H)
                    y_h = float(self.smooth_horizon) if self.smooth_horizon is not None else y_h
                    dy = max(y_bottom - y_h, 0.10 * H)
                    expected_w = self.standard_lane_width_m * dy / self.camera_height_m

        cands = [(L['a'] * y_bottom + L['b'], L) for L in lines]
        # Vạch trái phải có a < 0 (x giảm khi xuống đáy), vạch phải a > 0 (cho phép sai số nhỏ)
        left_c = [c for c in cands if c[0] <= cx and c[1]['a'] < 0.15]
        right_c = [c for c in cands if c[0] > cx and c[1]['a'] > -0.15]
        Lc = max(left_c, key=lambda c: c[0]) if left_c else None
        Rc = min(right_c, key=lambda c: c[0]) if right_c else None

        def pack(c):
            return {'xb': float(c[0]), 'a': float(c[1]['a'])}

        vp_x = self.smooth_vp_x if self.smooth_vp_x is not None else cx

        def synth(xb):
            return {'xb': float(xb), 'a': float((xb - vp_x) / max(1.0, y_bottom - y_h))}

        if Lc is not None and Rc is not None:
            w = Rc[0] - Lc[0]
            ratio = w / expected_w
            if 0.65 <= ratio <= 1.45:
                return pack(Lc), pack(Rc), 'BOTH', float(w), expected_w
            if (cx - Lc[0]) <= (Rc[0] - cx):
                return pack(Lc), synth(Lc[0] + expected_w), 'NEAREST', expected_w, expected_w
            return synth(Rc[0] - expected_w), pack(Rc), 'NEAREST', expected_w, expected_w
        if Lc is not None:
            return pack(Lc), synth(Lc[0] + expected_w), 'LEFT_ONLY', expected_w, expected_w
        if Rc is not None:
            return synth(Rc[0] - expected_w), pack(Rc), 'RIGHT_ONLY', expected_w, expected_w
        return None, None, 'NONE', expected_w, expected_w

    def _smooth_side(self, prev, cur):
        if prev is None:
            return dict(cur)
        al = self.alpha
        return {'xb': al * cur['xb'] + (1 - al) * prev['xb'],
                'a': al * cur['a'] + (1 - al) * prev['a']}

    def process(self, ll_mask, da_mask, frame_shape, timestamp=None):
        if timestamp is None:
            timestamp = time.time()
        H, W = frame_shape[:2]
        center_x = W * self.ego_x_ratio

        y_h_guess, y_bottom = self.detect_road_boundaries(ll_mask, da_mask, H, W)
        cur_left, cur_right, mode, lane_w_px, expected_w = self.extract_ego_lane_boundaries(
            ll_mask, H, W, y_h_guess, y_bottom)

        y_h = self.smooth_horizon if self.smooth_horizon is not None else self.default_horizon_ratio * H
        y_h = float(y_h)
        y_bottom = int(max(y_bottom, y_h + 0.15 * H))
        y_bottom = min(y_bottom, H - 1)
        dy = max(y_bottom - y_h, 0.10 * H)
        expected_w = self.standard_lane_width_m * dy / self.camera_height_m

        lane_ok = mode != 'NONE'
        if lane_ok:
            self._lost_frames = 0
            self.smooth_left = self._smooth_side(self.smooth_left, cur_left)
            self.smooth_right = self._smooth_side(self.smooth_right, cur_right)
            self._last_good = (dict(self.smooth_left), dict(self.smooth_right))
        else:
            self._lost_frames += 1
            if self._last_good is not None and self._lost_frames <= 15:
                self.smooth_left, self.smooth_right = (dict(self._last_good[0]), dict(self._last_good[1]))
                lane_ok = True
                mode = 'HOLD'
            else:
                vp_x = self.smooth_vp_x if self.smooth_vp_x is not None else center_x
                half = expected_w / 2.0
                self.smooth_left = {'xb': center_x - half, 'a': (center_x - half - vp_x) / max(1.0, y_bottom - y_h)}
                self.smooth_right = {'xb': center_x + half, 'a': (center_x + half - vp_x) / max(1.0, y_bottom - y_h)}
                mode = 'NONE'

        xl_bot, al_ = self.smooth_left['xb'], self.smooth_left['a']
        xr_bot, ar_ = self.smooth_right['xb'], self.smooth_right['a']
        left_eq = (al_, xl_bot - al_ * y_bottom)
        right_eq = (ar_, xr_bot - ar_ * y_bottom)

        y_top = int(min(y_h + 0.05 * H, y_bottom - 20))
        xl_top = left_eq[0] * y_top + left_eq[1]
        xr_top = right_eq[0] * y_top + right_eq[1]

        measured_w = max(20.0, xr_bot - xl_bot)
        if mode == 'BOTH' and 0.65 <= measured_w / expected_w <= 1.45:
            m_per_px = self.standard_lane_width_m / measured_w
        else:
            m_per_px = self.standard_lane_width_m / expected_w
        lane_center_bot = (xl_bot + xr_bot) / 2.0

        raw_offset_m = (center_x - lane_center_bot) * m_per_px
        dist_left_m = (center_x - xl_bot) * m_per_px
        dist_right_m = (xr_bot - center_x) * m_per_px

        self.smooth_offset_m = self.alpha * raw_offset_m + (1 - self.alpha) * self.smooth_offset_m
        offset_m = self.smooth_offset_m

        wheel_margin_left = dist_left_m - self.car_half_width_m
        wheel_margin_right = dist_right_m - self.car_half_width_m

        # --- Vận tốc dịch ngang & TLC (time-to-line-crossing) ---
        tlc, tlc_side = None, None
        if mode in ('BOTH', 'NEAREST', 'LEFT_ONLY', 'RIGHT_ONLY'):
            if self._prev_off is not None:
                dt = timestamp - self._prev_off[0]
                if 0.02 < dt < 1.0:
                    rate = float(np.clip((offset_m - self._prev_off[1]) / dt, -3.0, 3.0))
                    self.offset_rate_mps = 0.3 * rate + 0.7 * self.offset_rate_mps
            self._prev_off = (timestamp, offset_m)
            r = self.offset_rate_mps
            if r > 0.05:
                tlc, tlc_side = max(0.0, wheel_margin_right) / r, 'RIGHT'
            elif r < -0.05:
                tlc, tlc_side = max(0.0, wheel_margin_left) / (-r), 'LEFT'
        else:
            self._prev_off = None
            self.offset_rate_mps = 0.0

        status, status_text, alert_level = "NORMAL", "ĐI ĐÚNG GIỮA LÀN", 0
        if mode == 'NONE':
            status, status_text, alert_level = "NO_LANE", "KHÔNG NHẬN DIỆN ĐƯỢC VẠCH LÀN", 0
        elif mode == 'HOLD':
            status, status_text, alert_level = "HOLD", "ĐANG GIỮ VẠCH LÀN", 0
        else:
            is_excessive_left = (offset_m < -self.warning_threshold_m) or (wheel_margin_left <= self.depart_margin_m)
            is_excessive_right = (offset_m > self.warning_threshold_m) or (wheel_margin_right <= self.depart_margin_m)
            pred_left = (tlc_side == 'LEFT' and tlc is not None and tlc < self.tlc_warn_s
                         and wheel_margin_left < self.tlc_margin_m)
            pred_right = (tlc_side == 'RIGHT' and tlc is not None and tlc < self.tlc_warn_s
                          and wheel_margin_right < self.tlc_margin_m)

            if is_excessive_left:
                status, status_text, alert_level = "DEPARTURE_LEFT", f"CẢNH BÁO: LỆCH TRÁI ({abs(offset_m):.2f}m)", 2
            elif is_excessive_right:
                status, status_text, alert_level = "DEPARTURE_RIGHT", f"CẢNH BÁO: LỆCH PHẢI ({abs(offset_m):.2f}m)", 2
            elif pred_left:
                status, status_text, alert_level = "DEPARTURE_LEFT", f"CẢNH BÁO: SẮP LẤN VẠCH TRÁI (TLC {tlc:.1f}s)", 2
            elif pred_right:
                status, status_text, alert_level = "DEPARTURE_RIGHT", f"CẢNH BÁO: SẮP LẤN VẠCH PHẢI (TLC {tlc:.1f}s)", 2
            elif abs(offset_m) >= self.drift_threshold_m:
                if offset_m < 0:
                    status, status_text = "DRIFT_LEFT", f"Theo dõi: Bám mép trái ({abs(offset_m):.2f}m)"
                else:
                    status, status_text = "DRIFT_RIGHT", f"Theo dõi: Bám mép phải ({abs(offset_m):.2f}m)"
                alert_level = 1

        # Debounce theo THỜI GIAN (không phụ thuộc cadence cập nhật làn)
        if alert_level == self._conf_level:
            self._cand_level = None
            self._conf_status = (status, status_text)
        else:
            if self._cand_level != alert_level:
                self._cand_level = alert_level
                self._cand_t = timestamp
            need = self.debounce_up_s if alert_level > self._conf_level else self.debounce_down_s
            if timestamp - self._cand_t >= need:
                self._conf_level = alert_level
                self._conf_status = (status, status_text)
                self._cand_level = None

        alert_level = self._conf_level
        status, status_text = self._conf_status

        left_pts = np.array([[int(xl_top), y_top], [int(xl_bot), y_bottom]], dtype=np.int32)
        right_pts = np.array([[int(xr_top), y_top], [int(xr_bot), y_bottom]], dtype=np.int32)
        self.smooth_left_line = (xl_top, xl_bot)
        self.smooth_right_line = (xr_top, xr_bot)

        return {
            'lane_detected': mode not in ('NONE',),
            'lane_mode': mode,
            'status': status,
            'status_text': status_text,
            'alert_level': alert_level,
            'offset_m': offset_m,
            'offset_rate_mps': self.offset_rate_mps,
            'tlc_s': tlc,
            'dist_left_m': dist_left_m,
            'dist_right_m': dist_right_m,
            'meter_per_pixel': m_per_px,
            'left_pts': left_pts,
            'right_pts': right_pts,
            'left_line': (xl_top, xl_bot),
            'right_line': (xr_top, xr_bot),
            'left_eq': left_eq,
            'right_eq': right_eq,
            'lane_width_px': measured_w,
            'expected_lane_width_px': expected_w,
            'y_horizon': y_h,
            'y_top': y_top,
            'y_bottom': y_bottom,
            'ego_pos': (int(center_x), y_bottom)
        }


# =========================================================================
# MULTI-OBJECT TRACKING
# =========================================================================
class SingleVehicleTracker:
    """Kalman 8D, cự ly mượt từ bbox đã lọc, v_rel/TTC hồi quy, hysteresis làn, cut-in chuẩn hóa."""
    _count = 0
    CUT_VX_NORM = 0.02     # bề rộng xe / frame
    CUT_GAP_MAX = 0.6      # khoảng cách mép xe tới vạch, tính theo bề rộng làn
    CUT_FRAMES = 3

    def __init__(self, bbox, conf=0.5):
        SingleVehicleTracker._count += 1
        self.track_id = SingleVehicleTracker._count
        self.bbox = [float(x) for x in bbox]
        self.conf = conf

        self.hits = 0                      # tăng trong update(); min_hits mới có tác dụng
        self.time_since_update = 0

        self.kf = cv2.KalmanFilter(8, 4)
        self.kf.transitionMatrix = np.eye(8, dtype=np.float32)
        for i in range(4):
            self.kf.transitionMatrix[i, i + 4] = 1.0
        self.kf.measurementMatrix = np.zeros((4, 8), dtype=np.float32)
        for i in range(4):
            self.kf.measurementMatrix[i, i] = 1.0
        self.kf.processNoiseCov = np.eye(8, dtype=np.float32) * 1.0
        for i in range(4, 8):
            self.kf.processNoiseCov[i, i] = 0.05
        self.kf.measurementNoiseCov = np.eye(4, dtype=np.float32) * 9.0     # sigma ~3px
        self.kf.errorCovPost = np.eye(8, dtype=np.float32) * 10.0
        for i in range(4, 8):
            self.kf.errorCovPost[i, i] = 100.0                              # chưa biết vận tốc
        self.kf.statePost = np.array([bbox[0], bbox[1], bbox[2], bbox[3], 0, 0, 0, 0],
                                     dtype=np.float32).reshape(-1, 1)
        self.kf.statePre = self.kf.statePost.copy()
        self.kf.errorCovPre = self.kf.errorCovPost.copy()

        self.dist_m = 0.0
        self.smooth_dist_m = None
        self.v_rel_mps = 0.0
        self.ttc = None
        self.dist_hist = []

        self.raw_lane_pos = 'UNKNOWN'
        self.confirmed_lane_pos = 'UNKNOWN'
        self.lane_history = []
        self.lateral_velocity_px = 0.0
        self.is_cut_in = False
        self._cut_cnt = 0
        self.trail = []

    def predict(self):
        pred = self.kf.predict()
        self.time_since_update += 1
        self.bbox = [float(pred[0, 0]), float(pred[1, 0]), float(pred[2, 0]), float(pred[3, 0])]
        return self.bbox

    def update(self, bbox, conf, classify_fn, dist_fn, H, W, now_time):
        self.time_since_update = 0
        self.hits += 1
        self.conf = conf

        measurement = np.array([bbox[0], bbox[1], bbox[2], bbox[3]], dtype=np.float32).reshape(-1, 1)
        corrected = self.kf.correct(measurement)
        self.bbox = [float(corrected[0, 0]), float(corrected[1, 0]),
                     float(corrected[2, 0]), float(corrected[3, 0])]
        fb = self.bbox

        # 1. Cự ly từ bbox ĐÃ LỌC, chặn outlier, làm mượt
        dist_m = dist_fn(fb, H, W)
        self.dist_m = dist_m
        if self.smooth_dist_m is None:
            self.smooth_dist_m = dist_m
        else:
            d = min(max(dist_m, self.smooth_dist_m * 0.8), self.smooth_dist_m * 1.25)
            self.smooth_dist_m = 0.3 * d + 0.7 * self.smooth_dist_m

        # 2. Vận tốc tiếp cận (hồi quy tuyến tính trên timestamp thật)
        if now_time is not None and (not self.dist_hist or now_time > self.dist_hist[-1][0]):
            self.dist_hist.append((now_time, self.smooth_dist_m))
            while self.dist_hist and now_time - self.dist_hist[0][0] > 1.5:
                self.dist_hist.pop(0)
            if len(self.dist_hist) >= 4 and self.dist_hist[-1][0] - self.dist_hist[0][0] >= 0.5:
                t_arr = np.array([p[0] for p in self.dist_hist])
                d_arr = np.array([p[1] for p in self.dist_hist])
                slope = np.polyfit(t_arr - t_arr[0], d_arr, 1)[0]
                self.v_rel_mps = 0.5 * (-slope) + 0.5 * self.v_rel_mps
                if self.v_rel_mps > 1.0 and self.smooth_dist_m < 90.0:
                    self.ttc = self.smooth_dist_m / self.v_rel_mps
                else:
                    self.ttc = None

        # 3. Làn + hysteresis
        raw_lane_pos, gap = classify_fn(fb)
        self.raw_lane_pos = raw_lane_pos
        self.lane_history.append(raw_lane_pos)
        if len(self.lane_history) > 10:
            self.lane_history.pop(0)

        in_lane_count = self.lane_history.count('IN_LANE')
        right_lane_count = self.lane_history.count('RIGHT_LANE')
        left_lane_count = self.lane_history.count('LEFT_LANE')

        # 4. Cut-in: vận tốc ngang chuẩn hóa theo bề rộng xe, phải sát làn và kéo dài vài frame
        self.lateral_velocity_px = float((corrected[4, 0] + corrected[6, 0]) / 2.0)
        bw = max(1.0, fb[2] - fb[0])
        vx_norm = self.lateral_velocity_px / bw
        toward = ((raw_lane_pos == 'RIGHT_LANE' and vx_norm < -self.CUT_VX_NORM) or
                  (raw_lane_pos == 'LEFT_LANE' and vx_norm > self.CUT_VX_NORM))
        if toward and gap <= self.CUT_GAP_MAX:
            self._cut_cnt += 1
        else:
            self._cut_cnt = 0
        self.is_cut_in = self._cut_cnt >= self.CUT_FRAMES

        if self.confirmed_lane_pos == 'UNKNOWN' or len(self.lane_history) < 3:
            self.confirmed_lane_pos = raw_lane_pos
        elif self.confirmed_lane_pos == 'IN_LANE':
            if right_lane_count >= 4:
                self.confirmed_lane_pos = 'RIGHT_LANE'
            elif left_lane_count >= 4:
                self.confirmed_lane_pos = 'LEFT_LANE'
        else:
            if in_lane_count >= 3 or (self.is_cut_in and in_lane_count >= 1):
                self.confirmed_lane_pos = 'IN_LANE'
            elif right_lane_count > left_lane_count:
                self.confirmed_lane_pos = 'RIGHT_LANE'
            elif left_lane_count > right_lane_count:
                self.confirmed_lane_pos = 'LEFT_LANE'

        # 5. Motion trail
        self.trail.append((int((fb[0] + fb[2]) / 2.0), int(fb[3])))
        if len(self.trail) > 25:
            self.trail.pop(0)


class MultiVehicleTracker:
    """SORT-like: ghép detection-track bằng IoU + độ gần tâm (cho bbox nhỏ ở xa)."""

    def __init__(self, max_age=8, min_hits=2, iou_threshold=0.30):
        self.max_age = max_age
        self.min_hits = min_hits
        self.iou_threshold = iou_threshold
        self.trackers = []

    def reset(self):
        self.trackers = []

    def bbox_iou(self, boxA, boxB):
        xA = max(boxA[0], boxB[0])
        yA = max(boxA[1], boxB[1])
        xB = min(boxA[2], boxB[2])
        yB = min(boxA[3], boxB[3])
        inter = max(0, xB - xA) * max(0, yB - yA)
        a = max(1.0, (boxA[2] - boxA[0]) * (boxA[3] - boxA[1]))
        b = max(1.0, (boxB[2] - boxB[0]) * (boxB[3] - boxB[1]))
        return inter / float(a + b - inter)

    def affinity(self, trk_box, det_box):
        iou = self.bbox_iou(trk_box, det_box)
        tcx, tcy = (trk_box[0] + trk_box[2]) / 2.0, (trk_box[1] + trk_box[3]) / 2.0
        dcx, dcy = (det_box[0] + det_box[2]) / 2.0, (det_box[1] + det_box[3]) / 2.0
        size = max(trk_box[2] - trk_box[0], trk_box[3] - trk_box[1],
                   det_box[2] - det_box[0], det_box[3] - det_box[1], 8.0)
        prox = max(0.0, 1.0 - math.hypot(tcx - dcx, tcy - dcy) / size)
        return max(iou, 0.5 * prox)

    def update(self, detections, classify_fn, dist_fn, H, W, now_time=None):
        if now_time is None:
            now_time = time.time()

        for trk in self.trackers:
            trk.predict()

        N, M = len(self.trackers), len(detections)
        matched_trks, matched_dets, matches = set(), set(), []

        if N > 0 and M > 0:
            aff = np.zeros((N, M), dtype=np.float32)
            for i, trk in enumerate(self.trackers):
                for j, det in enumerate(detections):
                    aff[i, j] = self.affinity(trk.bbox, det['bbox'])
            for idx in np.argsort(-aff, axis=None):
                i, j = idx // M, idx % M
                if aff[i, j] < self.iou_threshold:
                    break
                if i not in matched_trks and j not in matched_dets:
                    matched_trks.add(i)
                    matched_dets.add(j)
                    matches.append((i, j))

        for i, j in matches:
            det = detections[j]
            self.trackers[i].update(det['bbox'], det.get('conf', 0.5), classify_fn, dist_fn, H, W, now_time)

        for j, det in enumerate(detections):
            if j not in matched_dets:
                new_trk = SingleVehicleTracker(det['bbox'], det.get('conf', 0.5))
                new_trk.update(det['bbox'], det.get('conf', 0.5), classify_fn, dist_fn, H, W, now_time)
                self.trackers.append(new_trk)

        alive = []
        for t in self.trackers:
            if t.time_since_update > self.max_age:
                continue
            if t.hits < self.min_hits and t.time_since_update > 1:
                continue                       # track tạm (nhiễu 1 frame) bỏ ngay
            x1, y1, x2, y2 = t.bbox
            if x2 <= 0 or y2 <= 0 or x1 >= W or y1 >= H or (x2 - x1) < 2 or (y2 - y1) < 2:
                continue
            alive.append(t)
        self.trackers = alive

        return [t for t in self.trackers
                if t.hits >= self.min_hits and t.time_since_update <= 2]


# =========================================================================
# FCW
# =========================================================================
class ForwardCollisionWarning:
    def __init__(self, camera_height_m=1.35, f_pixel=850.0,
                 real_vehicle_width_m=1.82, safe_dist_m=25.0, danger_dist_m=12.0, danger_ttc_s=1.8):
        self.camera_height_m = camera_height_m
        self.f_pixel = f_pixel
        self.real_vehicle_width_m = real_vehicle_width_m
        self.safe_dist_m = safe_dist_m
        self.danger_dist_m = danger_dist_m
        self.danger_ttc_s = danger_ttc_s
        self.y_horizon = None
        self.tracker = MultiVehicleTracker(max_age=8, min_hits=2, iou_threshold=0.30)
        self._lead_id = None
        self._lead_chg = 0

    def reset(self):
        self.tracker.reset()
        self._lead_id = None
        self._lead_chg = 0

    def estimate_distance(self, bbox, H, W):
        x1, y1, x2, y2 = bbox
        bbox_w = max(1.0, float(x2 - x1))
        bottom_y = float(y2)
        f_eff = self.f_pixel * (W / 1280.0)
        y_h = self.y_horizon if self.y_horizon is not None else H * 0.50

        # (1) theo bề rộng xe: sai số tương đối ~ sqrt((1.5px/w)^2 + 10%^2)
        z_w = (self.real_vehicle_width_m * f_eff) / bbox_w
        rel_w = math.hypot(1.5 / bbox_w, 0.10)

        # (2) theo điểm tiếp đất so với chân trời: sai số tương đối ~ 5px/dy
        dy = bottom_y - y_h
        if dy >= 3.0 and bottom_y < H - 2:
            z_g = (self.camera_height_m * f_eff) / dy
            rel_g = 5.0 / dy
            wg, ww = 1.0 / (rel_g ** 2), 1.0 / (rel_w ** 2)      # trọng số nghịch phương sai
            dist = (wg * z_g + ww * z_w) / (wg + ww)
        else:
            dist = z_w
        return max(2.0, min(120.0, float(dist)))

    def classify_vehicle_position(self, bbox, ldw_res, frame_shape):
        """Trả về (lane_pos, gap). gap = khoảng cách từ mép xe tới làn chủ / bề rộng làn (0 nếu trong làn)."""
        H, W = frame_shape[:2]
        x1, y1, x2, y2 = bbox
        center_x = (x1 + x2) / 2.0
        bottom_y = float(y2)

        left_eq = ldw_res.get('left_eq')
        right_eq = ldw_res.get('right_eq')
        y_h = ldw_res.get('y_horizon', H * 0.5)

        if left_eq is not None and right_eq is not None:
            yy = max(bottom_y, y_h + 6.0)
            lane_left_x = left_eq[0] * yy + left_eq[1]
            lane_right_x = right_eq[0] * yy + right_eq[1]
            lane_w = max(4.0, lane_right_x - lane_left_x)
            margin = lane_w * 0.08

            bw = max(1.0, x2 - x1)
            overlap = max(0.0, min(x2, lane_right_x) - max(x1, lane_left_x)) / bw
            if (lane_left_x - margin) <= center_x <= (lane_right_x + margin) or overlap >= 0.6:
                return 'IN_LANE', 0.0
            if center_x > lane_right_x:
                return 'RIGHT_LANE', max(0.0, x1 - lane_right_x) / lane_w
            return 'LEFT_LANE', max(0.0, lane_left_x - x2) / lane_w

        corridor_w = W * 0.28
        lo, hi = W / 2.0 - corridor_w / 2.0, W / 2.0 + corridor_w / 2.0
        if lo <= center_x <= hi:
            return 'IN_LANE', 0.0
        if center_x > W / 2.0:
            return 'RIGHT_LANE', max(0.0, x1 - hi) / corridor_w
        return 'LEFT_LANE', max(0.0, lo - x2) / corridor_w

    def _pick_lead(self, in_lane_vehicles):
        """Chọn xe gần nhất; chỉ đổi lead khi xe khác gần hơn rõ rệt trong 5 frame liên tiếp."""
        cand = min(in_lane_vehicles, key=lambda v: v['dist_m'], default=None)
        cur = next((v for v in in_lane_vehicles if v['track_id'] == self._lead_id), None)
        if cur is None:
            self._lead_id = cand['track_id'] if cand else None
            self._lead_chg = 0
            return cand
        if cand is not None and cand['track_id'] != cur['track_id'] and cand['dist_m'] < cur['dist_m'] - 2.0:
            self._lead_chg += 1
            if self._lead_chg >= 5:
                self._lead_id = cand['track_id']
                self._lead_chg = 0
                return cand
            return cur
        self._lead_chg = 0
        return cur

    def process(self, vehicle_dets, ldw_res, frame_shape, now_time=None, ego_speed_mps=None):
        H, W = frame_shape[:2]
        self.y_horizon = ldw_res.get('y_horizon')

        def _classify(box):
            return self.classify_vehicle_position(box, ldw_res, frame_shape)

        dets = [d for d in vehicle_dets if (d['bbox'][2] - d['bbox'][0]) >= 6]
        active_tracks = self.tracker.update(dets, _classify, self.estimate_distance, H, W, now_time)

        processed_vehicles, in_lane_vehicles = [], []

        for trk in active_tracks:
            if trk.time_since_update > 1:
                continue                       # không dùng track "bóng ma" (chỉ Kalman trôi)
            bbox = [int(x) for x in trk.bbox]
            dist_m = trk.smooth_dist_m if trk.smooth_dist_m is not None else trk.dist_m
            lane_pos = trk.confirmed_lane_pos
            in_lane = (lane_pos == 'IN_LANE') or trk.is_cut_in

            v_info = {
                'track_id': trk.track_id,
                'bbox': bbox,
                'conf': trk.conf,
                'dist_m': dist_m,
                'in_lane': in_lane,
                'lane_pos': 'CUT_IN' if trk.is_cut_in else lane_pos,
                'ttc': trk.ttc,
                'v_rel_kmh': trk.v_rel_mps * 3.6,
                'trail': list(trk.trail),
            }
            processed_vehicles.append(v_info)
            if in_lane:
                in_lane_vehicles.append(v_info)

        lead_vehicle = self._pick_lead(in_lane_vehicles)

        threat_level, warning_text, ttc = 0, "KHOẢNG CÁCH AN TOÀN", None

        if lead_vehicle is not None:
            lead_dist = lead_vehicle['dist_m']
            ttc = lead_vehicle['ttc']
            ttc_str = f" | TTC: {ttc:.1f}s" if ttc is not None else ""
            cut_str = " [TẠT ĐẦU!]" if lead_vehicle['lane_pos'] == 'CUT_IN' else ""

            if ego_speed_mps is not None and ego_speed_mps > 1.0:
                thw = lead_dist / ego_speed_mps
                ttc_str += f" | THW: {thw:.1f}s"
                is_danger = thw < 0.8 or lead_dist <= 4.0 or (ttc is not None and ttc < self.danger_ttc_s)
                is_caution = thw < 1.6 or (ttc is not None and ttc < 3.2)
            else:
                is_danger = lead_dist <= self.danger_dist_m or (ttc is not None and ttc < self.danger_ttc_s)
                is_caution = lead_dist <= self.safe_dist_m or (ttc is not None and ttc < 3.2)

            if is_danger:
                threat_level = 2
                warning_text = f"NGUY HIỂM: GIẢM TỐC / PHANH GẤP! ({lead_dist:.1f}m{ttc_str}){cut_str}"
            elif is_caution:
                threat_level = 1
                warning_text = f"CHÚ Ý: GIỮ KHOẢNG CÁCH AN TOÀN ({lead_dist:.1f}m{ttc_str}){cut_str}"
            else:
                warning_text = f"AN TOÀN: Xe cùng làn [ID:{lead_vehicle['track_id']}] ({lead_dist:.1f}m)"

        return {
            'all_vehicles': processed_vehicles,
            'in_lane_vehicles': in_lane_vehicles,
            'lead_vehicle': lead_vehicle,
            'threat_level': threat_level,
            'warning_text': warning_text,
            'ttc': ttc
        }


# =========================================================================
# CONTROLLER + HUD
# =========================================================================
class ADASController:
    def __init__(self):
        self.ldw = LaneDepartureWarning()
        self.fcw = ForwardCollisionWarning()
        self._last_ts = None
        self._cached_ldw_res = None
        self._reset_req = False

    def request_reset(self):
        """An toàn khi gọi từ luồng khác: reset sẽ được thực hiện ở đầu process_frame kế tiếp."""
        self._reset_req = True

    def reset(self):
        self.ldw.reset()
        self.fcw.reset()
        self._last_ts = None
        self._cached_ldw_res = None
        self._reset_req = False

    def process_frame(self, frame, ll_mask, da_mask, vehicle_dets, timestamp=None,
                      update_lane=True, ego_speed_mps=None):
        """timestamp: giây (thời gian video hoặc perf_counter). None -> time.time()."""
        if timestamp is None:
            timestamp = time.time()
        if self._reset_req:
            self.reset()
        if self._last_ts is not None and (timestamp < self._last_ts or timestamp - self._last_ts > 1.5):
            self.reset()
        self._last_ts = timestamp

        if update_lane or self._cached_ldw_res is None:
            ldw_res = self.ldw.process(ll_mask, da_mask, frame.shape, timestamp)
            self._cached_ldw_res = ldw_res
        else:
            ldw_res = self._cached_ldw_res

        fcw_res = self.fcw.process(vehicle_dets, ldw_res, frame.shape, timestamp, ego_speed_mps)

        master_alerts = []
        if fcw_res['threat_level'] == 2:
            master_alerts.append((fcw_res['warning_text'], (0, 0, 255), 'FCW_DANGER'))
        elif fcw_res['threat_level'] == 1:
            master_alerts.append((fcw_res['warning_text'], (0, 165, 255), 'FCW_CAUTION'))

        if ldw_res.get('alert_level', 0) == 2:
            master_alerts.append((ldw_res['status_text'], (0, 0, 255), 'LDW_DANGER'))

        return {'ldw': ldw_res, 'fcw': fcw_res, 'alerts': master_alerts}

    @staticmethod
    def _corners(canvas, x1, y1, x2, y2, col, length, thick):
        for cx, cy, dx, dy in [(x1, y1, 1, 1), (x2, y1, -1, 1), (x1, y2, 1, -1), (x2, y2, -1, -1)]:
            cv2.line(canvas, (cx, cy), (cx + dx * length, cy), col, thick)
            cv2.line(canvas, (cx, cy), (cx, cy + dy * length), col, thick)

    @staticmethod
    def _tag(canvas, lbl, x1, y1, scale, fg, bg, border=None, thick=1):
        lw, lh = text_size(lbl, scale, thick)
        label_y = max(lh + 6, y1 - 6)
        cv2.rectangle(canvas, (x1, label_y - lh - 4), (x1 + lw + 8, label_y + 4), bg, -1)
        if border is not None:
            cv2.rectangle(canvas, (x1, label_y - lh - 4), (x1 + lw + 8, label_y + 4), border, 1)
        put_text(canvas, lbl, (x1 + 4, label_y), scale, fg, thick)

    def render_hud(self, frame, adas_results, draw_lane_corridor=True, draw_vehicle_hud=True, draw_all_tracks=True):
        canvas = frame.copy()
        ldw = adas_results['ldw']
        fcw = adas_results['fcw']

        # 1. Thảm làn đường
        if draw_lane_corridor and ldw['left_pts'] is not None and ldw['right_pts'] is not None:
            left_pts, right_pts = ldw['left_pts'], ldw['right_pts']
            if ldw['alert_level'] == 2:
                carpet_color, line_color = (0, 0, 220), (0, 0, 255)
            elif ldw['alert_level'] == 1:
                carpet_color, line_color = (0, 165, 255), (0, 215, 255)
            else:
                carpet_color, line_color = (0, 190, 80), (50, 255, 120)

            poly_pts = np.vstack([left_pts, np.flipud(right_pts)])
            carpet_layer = np.zeros_like(canvas)
            cv2.fillPoly(carpet_layer, [poly_pts], carpet_color)
            canvas = cv2.addWeighted(canvas, 1.0, carpet_layer, 0.22, 0)
            cv2.polylines(canvas, [left_pts], False, line_color, 3, cv2.LINE_AA)
            cv2.polylines(canvas, [right_pts], False, line_color, 3, cv2.LINE_AA)

        # 2. Tâm xe chủ
        ego_x, ego_y = ldw['ego_pos']
        cv2.circle(canvas, (ego_x, ego_y), 4, (0, 255, 255), -1, cv2.LINE_AA)
        cv2.circle(canvas, (ego_x, ego_y), 9, (0, 255, 255), 2, cv2.LINE_AA)

        # 3. Xe + Track ID
        if draw_vehicle_hud:
            lead = fcw['lead_vehicle']
            targets = fcw.get('all_vehicles', []) if draw_all_tracks else fcw.get('in_lane_vehicles', [])

            threat_col = ((0, 255, 120) if fcw['threat_level'] == 0 else
                          ((0, 165, 255) if fcw['threat_level'] == 1 else (0, 0, 255)))

            for v in targets:
                trail = v.get('trail', [])
                if len(trail) < 2:
                    continue
                is_lead = lead is not None and v.get('track_id') == lead.get('track_id')
                if is_lead:
                    t_col = threat_col
                elif v.get('lane_pos') == 'CUT_IN':
                    t_col = (0, 140, 255)
                elif v.get('in_lane'):
                    t_col = (0, 220, 255)
                else:
                    t_col = (255, 185, 40)
                for k in range(1, len(trail)):
                    alpha = k / len(trail)
                    cv2.line(canvas, trail[k - 1], trail[k], t_col, 1 if alpha < 0.6 else 2, cv2.LINE_AA)

            for v in targets:
                x1, y1, x2, y2 = v['bbox']
                dist = v['dist_m']
                lane_pos = v.get('lane_pos', 'IN_LANE')
                tid = v.get('track_id', 0)
                is_lead = lead is not None and tid == lead.get('track_id')

                cv2.circle(canvas, ((x1 + x2) // 2, y2), 3, (0, 255, 255), -1, cv2.LINE_AA)

                if is_lead:
                    if fcw['threat_level'] == 2:
                        box_col, tag_bg = (0, 0, 255), (0, 0, 220)
                    elif fcw['threat_level'] == 1:
                        box_col, tag_bg = (0, 165, 255), (0, 140, 230)
                    else:
                        box_col, tag_bg = (0, 255, 0), (0, 180, 50)
                    cv2.rectangle(canvas, (x1, y1), (x2, y2), box_col, 3)
                    self._corners(canvas, x1, y1, x2, y2, box_col, max(8, min(20, (x2 - x1) // 4)), 4)
                    ttc_text = f" | TTC: {v['ttc']:.1f}s" if v.get('ttc') is not None else ""
                    cut_tag = " [TẠT ĐẦU!]" if lane_pos == 'CUT_IN' else ""
                    self._tag(canvas, f"LEAD #{tid}: {dist:.1f}m{ttc_text}{cut_tag}", x1, y1,
                              0.50, (255, 255, 255), tag_bg, None, 2)
                    cv2.line(canvas, (ego_x, ego_y), ((x1 + x2) // 2, y2), box_col, 2, cv2.LINE_AA)

                elif lane_pos == 'CUT_IN':
                    cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 140, 255), 2)
                    self._corners(canvas, x1, y1, x2, y2, (0, 140, 255), max(6, min(16, (x2 - x1) // 4)), 3)
                    self._tag(canvas, f"TẠT ĐẦU #{tid}: {dist:.1f}m", x1, y1,
                              0.44, (255, 255, 255), (0, 100, 200), None, 2)

                elif v.get('in_lane'):
                    cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 220, 255), 2)
                    self._tag(canvas, f"CÙNG LÀN #{tid}: {dist:.1f}m", x1, y1,
                              0.42, (0, 220, 255), (15, 23, 42), (0, 220, 255), 1)

                else:
                    box_col = (255, 185, 40)
                    cv2.rectangle(canvas, (x1, y1), (x2, y2), box_col, 1)
                    self._corners(canvas, x1, y1, x2, y2, box_col, max(5, min(14, (x2 - x1) // 5)), 2)
                    pos_txt = "TRÁI" if lane_pos == 'LEFT_LANE' else ("PHẢI" if lane_pos == 'RIGHT_LANE' else "XE")
                    self._tag(canvas, f"#{tid} {pos_txt}: {dist:.1f}m", x1, y1,
                              0.40, (230, 240, 255), (15, 23, 42), box_col, 1)

        canvas = self._draw_telemetry_gauge(canvas, ldw, fcw)
        return canvas

    def _draw_telemetry_gauge(self, canvas, ldw, fcw):
        H, W = canvas.shape[:2]
        gw, gh = 250, 80
        gx, gy = W - gw - 16, 20

        # Chỉ blend vùng widget thay vì toàn ảnh
        x1, y1 = max(0, gx), max(0, gy)
        x2, y2 = min(W, gx + gw), min(H, gy + gh)
        if x2 <= x1 or y2 <= y1:
            return canvas
        roi = canvas[y1:y2, x1:x2]
        bg = np.full_like(roi, (42, 23, 15))
        cv2.addWeighted(bg, 0.75, roi, 0.25, 0, dst=roi)
        cv2.rectangle(canvas, (gx, gy), (gx + gw, gy + gh), (248, 189, 56), 1)

        put_text(canvas, "ADAS TELEMETRY RADAR", (gx + 10, gy + 18), 0.42, (248, 189, 56), 1)

        offset = ldw['offset_m']
        ldw_col = (0, 255, 120) if ldw['alert_level'] == 0 else ((0, 215, 255) if ldw['alert_level'] == 1 else (0, 0, 255))
        sign = "→" if offset > 0 else ("←" if offset < 0 else "•")
        put_text(canvas, f"Lệch tâm: {sign} {abs(offset):.2f}m", (gx + 10, gy + 42), 0.46, ldw_col, 1)

        lead = fcw['lead_vehicle']
        if lead is not None:
            fcw_col = (0, 255, 120) if fcw['threat_level'] == 0 else ((0, 165, 255) if fcw['threat_level'] == 1 else (0, 0, 255))
            ttc_str = f" | TTC: {lead['ttc']:.1f}s" if lead.get('ttc') is not None else ""
            dist_text = f"Xe #{lead['track_id']}: {lead['dist_m']:.1f}m{ttc_str}"
        else:
            fcw_col = (184, 163, 148)
            dist_text = "Xe trước: -- (Trống làn)"
        put_text(canvas, dist_text, (gx + 10, gy + 64), 0.46, fcw_col, 1)
        return canvas


# =========================================================================
# PIPELINE ĐỘC LẬP (video test / streaming)
# =========================================================================
class ADASPipelineResult:
    def __init__(self, fps=0.0, lane_status="NORMAL", lane_offset_m=0.0, lane_mode="NONE",
                 has_lead=False, lead_dist_m=0.0, threat_level=0,
                 annotated_frame=None, adas_res=None):
        self.fps = float(fps)
        self.lane_status = str(lane_status)
        self.lane_mode = str(lane_mode)
        self.lane_offset_m = float(lane_offset_m)
        self.has_lead = bool(has_lead)
        self.lead_dist_m = float(lead_dist_m)
        self.threat_level = threat_level
        self.annotated_frame = annotated_frame
        self.adas_res = adas_res or {}


class ADASAlgorithmPipeline:
    """YOLOPv2 + ADAS. Weights: tham số `weights`, biến môi trường ADAS_WEIGHTS, hoặc file ONNX cạnh script."""

    def __init__(self, weights=None, device='cpu', lane_cadence=5, conf_thresh=0.35, iou_thresh=0.45):
        self.lane_cadence = lane_cadence
        self.conf = conf_thresh
        self.iou = iou_thresh
        self.controller = ADASController()
        self.frame_idx = 0
        self._last_fps_time = time.perf_counter()
        self._fps_counter = 0
        self.fps = 30.0
        self.cached_ll_mask = None
        self.yolop_engine = None

        candidates = []
        if weights:
            candidates.append(weights)
        if os.environ.get('ADAS_WEIGHTS'):
            candidates.append(os.environ['ADAS_WEIGHTS'])
        curr_dir = os.path.dirname(os.path.abspath(__file__))
        candidates.extend([
            os.path.join(curr_dir, 'adas_pi4', 'models', 'yolopv2_192x320_int8.onnx'),
            os.path.join(curr_dir, 'yolopv2_192x320_int8.onnx'),
            os.path.join(curr_dir, 'yolopv2_192x320.onnx'),
            os.path.join(curr_dir, 'yolopv2.onnx'),
        ])

        chosen = next((p for p in candidates if os.path.exists(p) and os.path.getsize(p) > 1000000), None)
        if chosen is None:
            print("[ADAS Pipeline] KHÔNG tìm thấy file weights (dùng --weights hoặc ADAS_WEIGHTS).")
            return
        try:
            from yolop_engine import YOLOPv2Engine
            self.yolop_engine = YOLOPv2Engine(chosen, device_id=device, conf=self.conf, iou=self.iou)
            print(f"[ADAS Pipeline] Đã kết nối YOLOPv2 Engine ({chosen})")
        except Exception as e:
            import traceback
            traceback.print_exc()
            print(f"[ADAS Pipeline] Không thể khởi tạo YOLOPv2Engine: {e}")
            self.yolop_engine = None

    def reset(self):
        self.controller.reset()
        self.cached_ll_mask = None
        self.frame_idx = 0

    def process_frame(self, frame, timestamp=None, ego_speed_mps=None):
        """timestamp: giây. Với video file hãy truyền frame_idx / fps để kết quả lặp lại được."""
        self.frame_idx += 1
        self._fps_counter += 1
        t_now = time.perf_counter()
        dt = t_now - self._last_fps_time
        if dt >= 0.5:
            self.fps = self._fps_counter / dt
            self._fps_counter = 0
            self._last_fps_time = t_now
        ts = timestamp if timestamp is not None else t_now

        should_infer_lane = (self.frame_idx % self.lane_cadence == 0) or (self.cached_ll_mask is None)

        ll_mask, da_mask, vehicle_dets = None, None, []

        if self.yolop_engine is not None:
            try:
                da_m, ll_m, vehs = self.yolop_engine.infer(frame, infer_lane=should_infer_lane)
                if should_infer_lane and ll_m is not None:
                    self.cached_ll_mask = ll_m
                elif self.cached_ll_mask is not None:
                    ll_m = self.cached_ll_mask
                ll_mask, da_mask, vehicle_dets = ll_m, da_m, vehs
            except Exception as e:
                print(f"[ADAS Pipeline] Lỗi inference: {e}")
        else:
            ll_mask = self.cached_ll_mask

        adas_res = self.controller.process_frame(
            frame, ll_mask, da_mask, vehicle_dets, timestamp=ts,
            update_lane=should_infer_lane, ego_speed_mps=ego_speed_mps
        )
        annotated = self.controller.render_hud(frame, adas_res)

        ldw = adas_res.get('ldw', {})
        fcw = adas_res.get('fcw', {})
        lead = fcw.get('lead_vehicle')

        has_lead = lead is not None
        lead_dist = float(lead['dist_m']) if has_lead else -1.0

        threat_level = fcw.get('threat_level', 0)
        if ldw.get('alert_level', 0) == 2:
            threat_level = max(threat_level, 2)
        elif ldw.get('alert_level', 0) == 1:
            threat_level = max(threat_level, 1)

        return ADASPipelineResult(
            fps=self.fps,
            lane_status=ldw.get('status', 'NORMAL'),
            lane_offset_m=ldw.get('offset_m', 0.0),
            lane_mode=ldw.get('lane_mode', 'NONE'),
            has_lead=has_lead,
            lead_dist_m=lead_dist,
            threat_level=threat_level,
            annotated_frame=annotated,
            adas_res=adas_res
        )