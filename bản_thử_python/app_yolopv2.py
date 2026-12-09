import os
import sys

# Khóa DPI Scaling cho Qt để khớp với Win32 HWND của Tkinter
os.environ["QT_ENABLE_HIGHDPI_SCALING"] = "0"
os.environ["QT_AUTO_SCREEN_SCALE_FACTOR"] = "0"
os.environ["QT_SCALE_FACTOR"] = "1"

import time
import threading
import io
import subprocess
import tkinter as tk
from tkinter import filedialog, messagebox, ttk, font as tkfont
import cv2
import numpy as np
from PIL import Image, ImageTk
import torch

# Hỗ trợ Qt/QML cho màn hình HMI ADAS HUD Cockpit
try:
    from PySide6.QtCore import QUrl, QObject, Signal, Property, Slot
    from PySide6.QtWidgets import QApplication
    from PySide6.QtQuick import QQuickView
    from PySide6.QtGui import QWindow
    HAS_PYSIDE6 = True
except ImportError:
    HAS_PYSIDE6 = False

if HAS_PYSIDE6:
    class ADASBackend(QObject):
        dataChanged = Signal()

        def __init__(self):
            super().__init__()
            self._speed = 0.0
            self._leadDist = 0.0
            self._hasLead = False
            self._laneStatus = 'NORMAL'
            self._laneOffset = 0.0
            self._hasSign = False
            self._signCode = ''
            self._threatLevel = 'NORMAL'
            self._fps = 0.0

        @Property(float, notify=dataChanged)
        def speed(self): return self._speed

        @Property(float, notify=dataChanged)
        def leadDist(self): return self._leadDist

        @Property(bool, notify=dataChanged)
        def hasLead(self): return self._hasLead

        @Property(str, notify=dataChanged)
        def laneStatus(self): return self._laneStatus

        @Property(float, notify=dataChanged)
        def laneOffset(self): return self._laneOffset

        @Property(bool, notify=dataChanged)
        def hasSign(self): return self._hasSign

        @Property(str, notify=dataChanged)
        def signCode(self): return self._signCode

        @Property(str, notify=dataChanged)
        def threatLevel(self): return self._threatLevel

        @Property(float, notify=dataChanged)
        def fps(self): return self._fps

        def update_metrics(self, speed=0.0, lead_dist=0.0, has_lead=False,
                           lane_status='NORMAL', lane_offset=0.0,
                           has_sign=False, sign_code='', threat='NORMAL', fps=0.0):
            self._speed = float(speed)
            self._leadDist = float(lead_dist)
            self._hasLead = bool(has_lead)
            self._laneStatus = str(lane_status)
            self._laneOffset = float(lane_offset)
            self._hasSign = bool(has_sign)
            self._signCode = str(sign_code)
            self._threatLevel = str(threat)
            self._fps = float(fps)
            self.dataChanged.emit()

# Tối ưu CUDA/cuDNN cho PyTorch
if torch.cuda.is_available():
    torch.backends.cudnn.benchmark = True
    torch.backends.cuda.matmul.allow_tf32 = True
    torch.backends.cudnn.allow_tf32 = True

# Fix Unicode Windows console
if sys.stdout.encoding != 'utf-8':
    try:
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace')
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace')
    except Exception:
        pass

# =========================================================================
# CẤU HÌNH ĐƯỜNG DẪN VÀ TÀI NGUYÊN
# =========================================================================
BASE_DIR = os.path.dirname(os.path.abspath(__file__))
PARENT_DIR = os.path.dirname(BASE_DIR)
sys.path.insert(0, BASE_DIR)

YOLOPV2_ONNX_192_WEIGHTS  = os.path.join(BASE_DIR, 'yolopv2_192x320.onnx')
YOLOPV2_ONNX_INT8_WEIGHTS = os.path.join(BASE_DIR, 'yolopv2_192x320_int8.onnx')
YOLOPV2_ONNX_WEIGHTS      = os.path.join(BASE_DIR, 'yolopv2.onnx')

CANDIDATE_PT_MODELS = [
    os.path.join(PARENT_DIR, 'summary', 'model', 'yolopv2.pt'),
    os.path.join(BASE_DIR, 'model', 'yolopv2.pt'),
    os.path.join(PARENT_DIR, 'model', 'yolopv2.pt'),
    os.path.join(BASE_DIR, 'yolopv2.pt'),
]
YOLOPV2_PT_WEIGHTS = None
for p in CANDIDATE_PT_MODELS:
    if os.path.exists(p):
        YOLOPV2_PT_WEIGHTS = os.path.abspath(p)
        break
if YOLOPV2_PT_WEIGHTS is None:
    YOLOPV2_PT_WEIGHTS = os.path.join(PARENT_DIR, 'summary', 'model', 'yolopv2.pt')

if os.path.exists(YOLOPV2_ONNX_192_WEIGHTS):
    YOLOPV2_WEIGHTS = YOLOPV2_ONNX_192_WEIGHTS
elif os.path.exists(YOLOPV2_ONNX_WEIGHTS):
    YOLOPV2_WEIGHTS = YOLOPV2_ONNX_WEIGHTS
else:
    YOLOPV2_WEIGHTS = YOLOPV2_PT_WEIGHTS

CANDIDATE_SOUNDS = [
    os.path.join(PARENT_DIR, 'summary', 'warnSound.ogg'),
    os.path.join(BASE_DIR, 'warnSound.ogg'),
    os.path.join(PARENT_DIR, 'warnSound.ogg')
]
WARN_SOUND_PATH = None
for s in CANDIDATE_SOUNDS:
    if os.path.exists(s):
        WARN_SOUND_PATH = os.path.abspath(s)
        break

buzzer_sound = None
try:
    import pygame
    pygame.mixer.init()
    if WARN_SOUND_PATH and os.path.exists(WARN_SOUND_PATH):
        buzzer_sound = pygame.mixer.Sound(WARN_SOUND_PATH)
        print(f"[AUDIO] Đã nạp âm thanh cảnh báo: {WARN_SOUND_PATH}")
except Exception as e:
    print(f"[AUDIO] Không thể nạp âm thanh: {e}")
    buzzer_sound = None

# Engine và thuật toán (không còn try/except nuốt lỗi: lỗi import phải hiện rõ)
from yolop_engine import YOLOPv2Engine
from adas_algorithm import ADASController, put_text, text_size

# Tốc độ xe chủ: hệ thống CHƯA có nguồn tốc độ thật (CAN/GPS/optical flow).
# Đặt số (km/h) chỉ để demo giao diện; None = hiển thị "--" / 0.
HUD_SIMULATED_SPEED = None

# =========================================================================
# THIẾT KẾ GIAO DIỆN & MÀU SẮC
# =========================================================================
COLOR_BG          = '#0a0e17'
COLOR_HEADER      = '#0a0e17'
COLOR_PANEL       = '#111726'
COLOR_PANEL_ALT   = '#182036'
COLOR_BORDER      = '#222c42'
COLOR_BORDER_HOT  = '#38bdf8'
COLOR_TEXT_MAIN   = '#e8edf7'
COLOR_TEXT_MUTED  = '#94a3b8'
COLOR_TEXT_DIM    = '#64748b'

COLOR_ACCENT      = '#38bdf8'
COLOR_CYAN        = COLOR_ACCENT
COLOR_GREEN       = '#22c55e'
COLOR_AMBER       = '#f59e0b'
COLOR_RED         = '#ef4444'
COLOR_PURPLE      = '#a78bfa'

BTN_PRIMARY       = '#0284c7'
BTN_PAUSE         = '#b45309'
BTN_RESUME        = '#15803d'
SIDEBAR_W         = 232
HUD_W             = 380

APP_TITLE         = 'YOLOPv2 ADAS PRO'
APP_SUBTITLE      = 'Panoptic Perception & ADAS Telemetry Dashboard'
VIDEO_EXT = {'.avi', '.mp4', '.webm', '.m4v', '.wmv', '.flv', '.mkv', '.mov'}
IMAGE_EXT = {'.jpg', '.png', '.jpeg', '.bmp', '.webp', '.tif', '.tiff'}


# =========================================================================
# WIDGET TUỲ BIẾN
# =========================================================================
def _shade(hex_color, amount):
    h = hex_color.lstrip('#')
    r, g, b = (int(h[i:i + 2], 16) for i in (0, 2, 4))
    f = (lambda v: int(v + (255 - v) * amount)) if amount >= 0 else (lambda v: int(v * (1 + amount)))
    return '#%02x%02x%02x' % (f(r), f(g), f(b))


class FlatButton(tk.Label):
    def __init__(self, master, text, command=None, bg=COLOR_PANEL_ALT, fg=COLOR_TEXT_MAIN,
                 font=('Segoe UI', 9, 'bold'), padx=12, pady=7, **kw):
        super().__init__(master, text=text, bg=bg, fg=fg, font=font, padx=padx, pady=pady,
                         cursor='hand2', **kw)
        self._base, self._hover, self._cmd = bg, _shade(bg, 0.14), command
        self.bind('<Enter>', lambda e: tk.Label.configure(self, bg=self._hover))
        self.bind('<Leave>', lambda e: tk.Label.configure(self, bg=self._base))
        self.bind('<ButtonRelease-1>', self._click)

    def _click(self, e):
        if self._cmd and 0 <= e.x < self.winfo_width() and 0 <= e.y < self.winfo_height():
            self._cmd()

    def configure(self, cnf=None, **kw):
        if 'bg' in kw:
            self._base, self._hover = kw['bg'], _shade(kw['bg'], 0.14)
        return super().configure(cnf, **kw)
    config = configure


class ToggleSwitch(tk.Frame):
    def __init__(self, master, text, variable, accent=COLOR_ACCENT, bg=COLOR_PANEL):
        super().__init__(master, bg=bg, cursor='hand2')
        self.var, self.accent = variable, accent
        self.cv = tk.Canvas(self, width=30, height=16, bg=bg, highlightthickness=0, bd=0)
        self.cv.pack(side=tk.LEFT)
        self.lbl = tk.Label(self, text=text, bg=bg, fg=COLOR_TEXT_MAIN, font=('Segoe UI', 9), anchor='w')
        self.lbl.pack(side=tk.LEFT, padx=(8, 0))
        for w in (self, self.cv, self.lbl):
            w.bind('<Button-1>', lambda e: self.var.set(not self.var.get()))
        self.var.trace_add('write', lambda *a: self._draw())
        self._draw()

    def _draw(self):
        on = bool(self.var.get())
        track = self.accent if on else '#2a3550'
        c = self.cv
        c.delete('all')
        c.create_oval(0, 0, 16, 16, fill=track, outline=track)
        c.create_oval(14, 0, 30, 16, fill=track, outline=track)
        c.create_rectangle(8, 0, 22, 16, fill=track, outline=track)
        kx = 16 if on else 2
        c.create_oval(kx, 2, kx + 12, 14, fill='#ffffff' if on else '#94a3b8', outline='')
        self.lbl.config(fg=COLOR_TEXT_MAIN if on else COLOR_TEXT_MUTED)


class SeekBar(tk.Canvas):
    """Thanh tua video (0-100). command gọi khi kéo; on_release gọi khi thả chuột."""
    def __init__(self, master, variable, command=None, on_press=None, on_release=None):
        super().__init__(master, height=18, bg=COLOR_PANEL, highlightthickness=0, bd=0, cursor='hand2')
        self.var, self.command, self.on_press, self.on_release = variable, command, on_press, on_release
        self._drag = False
        self.bind('<Configure>', lambda e: self._draw())
        self.bind('<ButtonPress-1>', self._press)
        self.bind('<B1-Motion>', self._motion)
        self.bind('<ButtonRelease-1>', self._release)
        self.var.trace_add('write', lambda *a: self._draw())

    def _press(self, e):
        self._drag = True
        if self.on_press:
            self.on_press(e)
        self._motion(e)

    def _motion(self, e):
        if not self._drag:
            return
        v = max(0.0, min(100.0, (e.x - 8) / max(1, self.winfo_width() - 16) * 100.0))
        self.var.set(v)
        if self.command:
            self.command(v)

    def _release(self, e):
        self._drag = False
        self._draw()
        if self.on_release:
            self.on_release(e)

    def _draw(self):
        w, h = self.winfo_width(), self.winfo_height()
        if w < 20:
            return
        self.delete('all')
        cy = h // 2
        x = 8 + (w - 16) * float(self.var.get()) / 100.0
        self.create_line(8, cy, w - 8, cy, fill='#26324a', width=4, capstyle='round')
        if x > 8:
            self.create_line(8, cy, x, cy, fill=COLOR_ACCENT, width=4, capstyle='round')
        r = 7 if self._drag else 6
        self.create_oval(x - r, cy - r, x + r, cy + r, fill='#ffffff', outline=COLOR_ACCENT, width=2)


BANNER_STYLES = {
    'ok':     ('#0e2a22', '#15803d', '#22c55e', '#04210f', 'AN TOÀN',   'NOMINAL'),
    'track':  ('#0d2236', '#1d4ed8', '#38bdf8', '#06263a', 'GIÁM SÁT',  'TRACKING'),
    'warn':   ('#2b2008', '#b45309', '#f59e0b', '#2b1a02', 'CHÚ Ý',     'WARNING'),
    'danger': ('#2c0f13', '#b91c1c', '#ef4444', '#2a0508', 'NGUY HIỂM', 'CRITICAL'),
}


def apply_seg_masks(bgr_img, da_mask, ll_mask, show_da=False, show_ll=True):
    """Phủ mặt nạ vạch làn lên bgr_img TẠI CHỖ và trả về chính ảnh đó."""
    if not show_ll or ll_mask is None:
        return bgr_img
    H, W = bgr_img.shape[:2]
    if ll_mask.shape[:2] != (H, W):
        ll_bin = cv2.resize((ll_mask > 0).astype(np.uint8) * 255, (W, H), interpolation=cv2.INTER_NEAREST)
    else:
        ll_bin = (ll_mask > 0).astype(np.uint8) * 255

    color_layer = np.zeros_like(bgr_img)
    color_layer[ll_bin > 0] = (0, 0, 255)
    blended = cv2.addWeighted(bgr_img, 0.45, color_layer, 0.55, 0)
    cv2.copyTo(blended, ll_bin, bgr_img)
    return bgr_img


# =========================================================================
# ỨNG DỤNG CHÍNH
# =========================================================================
class ADASPanopticApp:
    def __init__(self, root):
        self.root = root
        self.root.title(f"{APP_TITLE} - ADAS Driving Cockpit")
        self.root.geometry('1400x880')
        self.root.minsize(1200, 720)
        self.root.configure(bg=COLOR_BG)

        # Threading & Playback
        self.running = False
        self.paused = False
        self.stop_event = threading.Event()
        self.lock = threading.Lock()
        self.cap = None
        self.worker_thread = None
        self.current_source = None
        self.is_video_file = False
        self.total_frames = 0
        self.current_frame_idx = 0
        self.is_user_scrubbing = False
        self._seek_target = None          # worker thread sẽ thực hiện seek + reset
        self.current_fps = 0.0

        self.yolop_engine = None

        self.current_pil_img = None
        self.photo_ref = None
        self.canvas_img_id = None
        self._render_busy = False
        self.canvas_width = 880
        self.canvas_height = 540
        self._last_info_time = 0
        self._last_result_time = 0
        self.last_audio_alert_time = 0

        self.var_conf_yolop = tk.StringVar(value='0.30')
        self.var_iou        = tk.StringVar(value='0.45')
        self.var_device     = tk.StringVar(value='0' if torch.cuda.is_available() else 'cpu')
        self.var_resolution = tk.StringVar(value='720p (Chuẩn nét)')
        if YOLOPV2_WEIGHTS == YOLOPV2_ONNX_192_WEIGHTS:
            init_engine = 'ONNX 192x320 (Siêu tốc)'
        elif YOLOPV2_WEIGHTS == YOLOPV2_ONNX_INT8_WEIGHTS:
            init_engine = 'ONNX INT8 (Nhẹ 37MB)'
        elif YOLOPV2_WEIGHTS.endswith('.onnx'):
            init_engine = 'ONNX 640x640'
        else:
            init_engine = 'PyTorch CUDA (.pt)'
        self.var_engine     = tk.StringVar(value=init_engine)
        self.var_video_pos  = tk.DoubleVar(value=0.0)
        self.var_engine.trace_add('write', self._on_engine_change)

        self.enable_drivable = tk.BooleanVar(value=False)
        self.enable_lane     = tk.BooleanVar(value=True)
        self.enable_veh      = tk.BooleanVar(value=True)
        self.enable_tracking = tk.BooleanVar(value=True)
        self.enable_sound    = tk.BooleanVar(value=True)
        self.enable_turbo    = tk.BooleanVar(value=False)
        self.enable_ldw      = tk.BooleanVar(value=True)
        self.enable_fcw      = tk.BooleanVar(value=True)
        self.adas_controller = ADASController()
        self.lane_cadence = 5
        self._cached_ll_mask = None

        try:
            import ctypes
            ctypes.windll.winmm.timeBeginPeriod(1)
        except Exception:
            pass

        self._init_ttk_styles()
        self._build_ui()
        self._render_standby_view()
        self._placeholder_results()

        self.root.after(200, self._load_models_async)

    def _init_ttk_styles(self):
        style = ttk.Style(self.root)
        try:
            style.theme_use('clam')
        except Exception:
            pass

        style.configure('TCombobox',
                        fieldbackground=COLOR_PANEL_ALT, background=COLOR_PANEL_ALT,
                        foreground=COLOR_TEXT_MAIN, arrowcolor=COLOR_ACCENT,
                        bordercolor=COLOR_BORDER, lightcolor=COLOR_PANEL_ALT,
                        darkcolor=COLOR_PANEL_ALT, padding=4)
        style.map('TCombobox',
                  fieldbackground=[('readonly', COLOR_PANEL_ALT)],
                  foreground=[('readonly', COLOR_TEXT_MAIN)],
                  selectbackground=[('readonly', COLOR_PANEL_ALT)],
                  selectforeground=[('readonly', COLOR_TEXT_MAIN)],
                  bordercolor=[('focus', COLOR_ACCENT)])
        self.root.option_add('*TCombobox*Listbox.background', COLOR_PANEL_ALT)
        self.root.option_add('*TCombobox*Listbox.foreground', COLOR_TEXT_MAIN)
        self.root.option_add('*TCombobox*Listbox.selectBackground', COLOR_ACCENT)
        self.root.option_add('*TCombobox*Listbox.selectForeground', '#06111c')
        self.root.option_add('*TCombobox*Listbox.font', ('Segoe UI', 9))

    def _build_ui(self):
        self._build_header_bar()
        tk.Frame(self.root, bg=COLOR_BORDER, height=1).pack(fill=tk.X)

        body = tk.Frame(self.root, bg=COLOR_BG)
        body.pack(fill=tk.BOTH, expand=True, padx=12, pady=12)

        self._build_control_panel(body)
        self._build_result_panel(body)

        center = tk.Frame(body, bg=COLOR_BG)
        center.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=10)
        self._build_telemetry_and_safety_panel(center)
        self._build_view_panel(center)

    def _build_header_bar(self):
        hdr = tk.Frame(self.root, bg=COLOR_HEADER, height=52)
        hdr.pack(fill=tk.X, side=tk.TOP)
        hdr.pack_propagate(False)

        brand = tk.Frame(hdr, bg=COLOR_HEADER)
        brand.pack(side=tk.LEFT, padx=(16, 0))
        tk.Frame(brand, bg=COLOR_ACCENT, width=4, height=22).pack(side=tk.LEFT, padx=(0, 10))
        tk.Label(brand, text="ADAS PRO", font=('Segoe UI', 13, 'bold'),
                 bg=COLOR_HEADER, fg=COLOR_TEXT_MAIN).pack(side=tk.LEFT)
        tk.Label(brand, text="YOLOPv2 Panoptic Perception & ADAS", font=('Segoe UI', 9),
                 bg=COLOR_HEADER, fg=COLOR_TEXT_DIM).pack(side=tk.LEFT, padx=(12, 0), pady=(3, 0))

        right = tk.Frame(hdr, bg=COLOR_HEADER)
        right.pack(side=tk.RIGHT, padx=16)

        self.lbl_clock = tk.Label(right, text="00:00:00", font=('Consolas', 10, 'bold'),
                                  bg=COLOR_HEADER, fg=COLOR_TEXT_MUTED)
        self.lbl_clock.pack(side=tk.RIGHT, padx=(10, 0))

        cuda = torch.cuda.is_available()
        self.lbl_device_pill = tk.Label(
            right, text=" ● CUDA GPU " if cuda else " ● CPU ",
            font=('Segoe UI', 9, 'bold'), padx=6, pady=3,
            bg='#064e3b' if cuda else COLOR_PANEL_ALT,
            fg='#6ee7b7' if cuda else COLOR_TEXT_MUTED)
        self.lbl_device_pill.pack(side=tk.RIGHT, padx=6)

        self.lbl_model_pill = tk.Label(
            right, text=" ĐANG NẠP MÔ HÌNH... ", font=('Segoe UI', 9, 'bold'),
            bg=COLOR_PANEL_ALT, fg=COLOR_TEXT_MUTED, padx=6, pady=3)
        self.lbl_model_pill.pack(side=tk.RIGHT, padx=6)
        self._update_clock()

    def _update_clock(self):
        self.lbl_clock.config(text=time.strftime('%H:%M:%S'))
        self.root.after(1000, self._update_clock)

    def _build_view_panel(self, parent):
        vframe = tk.Frame(parent, bg=COLOR_PANEL, highlightbackground=COLOR_BORDER, highlightthickness=1)
        vframe.pack(fill=tk.BOTH, expand=True, pady=10)

        vhdr = tk.Frame(vframe, bg=COLOR_PANEL, height=36)
        vhdr.pack(fill=tk.X, side=tk.TOP)
        vhdr.pack_propagate(False)
        self.lbl_stream_source = tk.Label(
            vhdr, text="● VIEWPORT: CHỜ NGUỒN PHÁT (STANDBY)",
            font=('Segoe UI', 9, 'bold'), bg=COLOR_PANEL, fg=COLOR_ACCENT, padx=12)
        self.lbl_stream_source.pack(side=tk.LEFT)
        self.lbl_stream_specs = tk.Label(
            vhdr, text="Độ phân giải: -- x -- | AI: YOLOPv2 ADAS",
            font=('Segoe UI', 8), bg=COLOR_PANEL, fg=COLOR_TEXT_DIM, padx=12)
        self.lbl_stream_specs.pack(side=tk.RIGHT)

        self.scrub_frame = tk.Frame(vframe, bg=COLOR_PANEL)
        self.scrub_frame.pack(fill=tk.X, side=tk.BOTTOM, padx=10, pady=(4, 10))
        self.btn_scrub_play = FlatButton(self.scrub_frame, "▶", self.on_pause,
                                         bg=COLOR_PANEL_ALT, fg=COLOR_ACCENT, padx=9, pady=2)
        self.btn_scrub_play.pack(side=tk.LEFT, padx=(0, 8))
        self.lbl_video_time = tk.Label(self.scrub_frame, text="00:00 / 00:00 [F: 0/0]",
                                       font=('Consolas', 9), bg=COLOR_PANEL, fg=COLOR_TEXT_MUTED, padx=8)
        self.lbl_video_time.pack(side=tk.RIGHT)
        self.scale_video = SeekBar(self.scrub_frame, self.var_video_pos,
                                   command=self._on_scale_slide,
                                   on_press=self._on_scale_press,
                                   on_release=self._on_scale_release)
        self.scale_video.pack(side=tk.LEFT, fill=tk.X, expand=True)

        self.view_canvas = tk.Canvas(vframe, bg='#05070d', highlightthickness=0)
        self.view_canvas.pack(fill=tk.BOTH, expand=True, padx=8, pady=(0, 2))
        self.view_canvas.bind('<Configure>', self._on_canvas_configure)

    def _on_canvas_configure(self, e):
        if e.width > 30 and e.height > 30:
            self.canvas_width = e.width
            self.canvas_height = e.height
            if self.current_pil_img is not None:
                self._render_view()
            elif not self.running:
                self._render_standby_view()

    def _render_standby_view(self):
        c = self.view_canvas
        cw, ch = max(200, self.canvas_width), max(200, self.canvas_height)
        c.delete('all')
        self.canvas_img_id = None
        self.photo_ref = None
        cx = cw // 2

        top, bot = int(ch * 0.12), int(ch * 0.50)
        half = min(cw * 0.20, 150)
        for sgn in (-1, 1):
            c.create_line(cx + sgn * 8, top, cx + sgn * half, bot, fill='#24334f', width=3, capstyle='round')
        for i in range(5):
            y0 = top + ((i / 5) ** 1.6) * (bot - top)
            y1 = top + (((i + 0.55) / 5) ** 1.6) * (bot - top)
            c.create_line(cx, y0, cx, y1, fill='#1d5f7e', width=1 + i)

        ty = int(ch * 0.60)
        c.create_text(cx, ty, text="Sẵn sàng phân tích", font=('Segoe UI', 18, 'bold'), fill=COLOR_TEXT_MAIN)
        c.create_text(cx, ty + 34, text="Mở video / ảnh hoặc bật webcam để bắt đầu nhận diện",
                      font=('Segoe UI', 10), fill=COLOR_TEXT_MUTED)

        f = tkfont.Font(family='Segoe UI', size=9)
        chips = ["YOLOPv2 · Phân đoạn làn đường & Xe", "ADAS · Cảnh báo lệch làn (LDW) & Va chạm (FCW)"]
        widths = [f.measure(t) + 24 for t in chips]
        x = cx - (sum(widths) + 10 * (len(chips) - 1)) / 2
        for t, w in zip(chips, widths):
            c.create_rectangle(x, ty + 62, x + w, ty + 90, fill=COLOR_PANEL_ALT, outline=COLOR_BORDER)
            c.create_text(x + w / 2, ty + 76, text=t, font=f, fill=COLOR_TEXT_MUTED)
            x += w + 10

    def _build_result_panel(self, parent):
        self.hud_wrap = tk.Frame(parent, bg=COLOR_PANEL, highlightbackground=COLOR_BORDER,
                                 highlightthickness=1, width=HUD_W)
        self.hud_wrap.pack(side=tk.RIGHT, fill=tk.BOTH)
        self.hud_wrap.pack_propagate(False)

        rhdr = tk.Frame(self.hud_wrap, bg=COLOR_PANEL, height=40)
        rhdr.pack(fill=tk.X, side=tk.TOP)
        rhdr.pack_propagate(False)
        tk.Label(rhdr, text="HMI HUD", font=('Segoe UI', 10, 'bold'),
                 bg=COLOR_PANEL, fg=COLOR_TEXT_MAIN, padx=12).pack(side=tk.LEFT)
        FlatButton(rhdr, "Cửa sổ rời ↗", self._open_standalone_hmi, bg=COLOR_PANEL_ALT, fg=COLOR_ACCENT,
                   font=('Segoe UI', 8, 'bold'), padx=8, pady=3).pack(side=tk.RIGHT, padx=10)
        self.lbl_target_count_badge = tk.Label(
            rhdr, text="● STANDBY", font=('Segoe UI', 8, 'bold'),
            bg='#1e293b', fg='#94a3b8', padx=8, pady=2)
        self.lbl_target_count_badge.pack(side=tk.RIGHT)
        tk.Frame(self.hud_wrap, bg=COLOR_BORDER, height=1).pack(fill=tk.X)

        strip = tk.Frame(self.hud_wrap, bg=COLOR_PANEL)
        strip.pack(fill=tk.X, side=tk.BOTTOM, padx=8, pady=(0, 8))
        for i in range(3):
            strip.columnconfigure(i, weight=1, uniform='hudstat')

        def make_hud_stat(col, title, init_val, color):
            f = tk.Frame(strip, bg=COLOR_PANEL_ALT)
            f.grid(row=0, column=col, sticky='nsew', padx=(0 if col == 0 else 6, 0))
            tk.Label(f, text=title, font=('Segoe UI', 7, 'bold'), bg=COLOR_PANEL_ALT,
                     fg=COLOR_TEXT_DIM, anchor='w').pack(fill=tk.X, padx=8, pady=(6, 0))
            lbl = tk.Label(f, text=init_val, font=('Segoe UI', 9, 'bold'), bg=COLOR_PANEL_ALT, fg=color,
                           anchor='nw', justify='left', wraplength=92, height=2)
            lbl.pack(fill=tk.X, padx=8, pady=(0, 6))
            return lbl

        self.hud_stat_fcw = make_hud_stat(0, "CỰ LY XE TRƯỚC", "Xe trước: --", '#38bdf8')
        self.hud_stat_ldw = make_hud_stat(1, "GIỮ LÀN XE", "Chờ dữ liệu làn", '#4ade80')
        self.hud_stat_status = make_hud_stat(2, "TRẠNG THÁI ADAS", "AN TOÀN", '#22c55e')
        self.hud_stat_tsr = self.hud_stat_status

        self.hud_embed_frame = tk.Frame(self.hud_wrap, bg='#020408')
        self.hud_embed_frame.pack(fill=tk.BOTH, expand=True, padx=8, pady=(8, 8))

        self.hud_backend = None
        self.hud_view = None
        self.hud_canvas_fallback = None

        if HAS_PYSIDE6:
            try:
                if not hasattr(self, 'qapp') or self.qapp is None:
                    self.qapp = QApplication.instance() or QApplication(sys.argv)
                self.hud_backend = ADASBackend()
                self.hud_view = QQuickView()
                self.hud_view.setResizeMode(QQuickView.ResizeMode.SizeRootObjectToView)
                self.hud_view.rootContext().setContextProperty('adasBackend', self.hud_backend)
                qml_path = os.path.join(BASE_DIR, 'hmi_qt', 'HudDevice.qml')
                if os.path.exists(qml_path):
                    self.hud_view.setSource(QUrl.fromLocalFile(qml_path))

                    self.root.update_idletasks()
                    hwnd = self.hud_embed_frame.winfo_id()
                    self.hud_qwindow = QWindow.fromWinId(hwnd)
                    self.hud_view.setParent(self.hud_qwindow)
                    dpr = self.hud_view.devicePixelRatio() or 1.0
                    init_w = int(max(200, self.hud_embed_frame.winfo_width()) / dpr)
                    init_h = int(max(200, self.hud_embed_frame.winfo_height()) / dpr)
                    self.hud_view.resize(init_w, init_h)
                    if self.hud_view.rootObject():
                        self.hud_view.rootObject().setWidth(init_w)
                        self.hud_view.rootObject().setHeight(init_h)
                    self.hud_view.show()

                    def _on_hud_configure(e):
                        if e.width > 20 and e.height > 20 and self.hud_view:
                            cdpr = self.hud_view.devicePixelRatio() or 1.0
                            tw = int(e.width / cdpr)
                            th = int(e.height / cdpr)
                            self.hud_view.resize(tw, th)
                            if self.hud_view.rootObject():
                                self.hud_view.rootObject().setWidth(tw)
                                self.hud_view.rootObject().setHeight(th)

                    self.hud_embed_frame.bind('<Configure>', _on_hud_configure)
                    print("[HUD] Đã nhúng thành công Qt/QML HudDevice!")
                else:
                    self._setup_canvas_hud_fallback()
            except Exception as e:
                print(f"[HUD WARN] Lỗi nhúng QQuickView: {e}, kích hoạt Canvas HUD")
                self.hud_view = None
                self._setup_canvas_hud_fallback()
        else:
            self._setup_canvas_hud_fallback()

        self._tick_qt()

    def _open_standalone_hmi(self):
        try:
            hmi_script = os.path.join(BASE_DIR, 'hmi_qt', 'hmi_app.py')
            if os.path.exists(hmi_script):
                subprocess.Popen([sys.executable, hmi_script])
                print("[HMI] Đã mở cửa sổ HMI Qt/QML rời!")
            else:
                messagebox.showinfo("HMI", "Không tìm thấy script hmi_app.py")
        except Exception as e:
            messagebox.showwarning("HMI Qt/QML", f"Không thể khởi chạy cửa sổ HMI rời: {e}")

    def _tick_qt(self):
        if hasattr(self, 'qapp') and self.qapp is not None:
            self.qapp.processEvents()
        if hasattr(self, 'root') and self.root.winfo_exists():
            self.root.after(20, self._tick_qt)

    def _setup_canvas_hud_fallback(self):
        self.hud_canvas_fallback = tk.Canvas(self.hud_embed_frame, bg='#020408', highlightthickness=0)
        self.hud_canvas_fallback.pack(fill=tk.BOTH, expand=True)
        self._draw_hud_canvas_fallback()

    def _draw_hud_canvas_fallback(self, speed=None, lead_dist=0.0, has_lead=False,
                                  lane_status='NORMAL', lane_offset=0.0, threat='NORMAL'):
        if not self.hud_canvas_fallback:
            return
        c = self.hud_canvas_fallback
        c.delete('all')
        cw = max(200, c.winfo_width())
        ch = max(200, c.winfo_height())

        margin = 12
        x0, y0 = margin, margin
        x1, y1 = cw - margin, ch - margin
        c.create_rectangle(x0, y0, x1, y1, fill='#282e3a', outline='#9ca3af', width=4)

        mid_x = cw // 2
        top_y = y0 + 10
        c.create_line(mid_x - 50, top_y, mid_x - 34, top_y, fill='#cbd5e1', width=3)
        for dx in (-3, 3):
            for dy in (-3, 3):
                c.create_rectangle(mid_x + dx - 1, top_y + dy - 1, mid_x + dx + 1, top_y + dy + 1, fill='#cbd5e1', outline='')
        c.create_line(mid_x + 35, top_y, mid_x + 49, top_y, fill='#cbd5e1', width=3)
        c.create_line(mid_x + 42, top_y - 7, mid_x + 42, top_y + 7, fill='#cbd5e1', width=3)

        sx0, sy0 = x0 + 10, y0 + 22
        sx1, sy1 = x1 - 10, y1 - 10
        c.create_rectangle(sx0, sy0, sx1, sy1, fill='#020408', outline='#1e293b', width=1)

        c.create_text(sx0 + 32, sy0 + 26, text="ADAS", font=('Arial', 12, 'bold'), fill='#38bdf8')
        c.create_text(sx0 + 32, sy0 + 42, text="ACTIVE", font=('Arial', 8, 'bold'), fill='#4ade80')

        c.create_text(mid_x - 28, sy0 + 18, text="📡", font=('Segoe UI', 10), fill='#00e676')
        c.create_oval(mid_x - 7, sy0 + 15, mid_x - 1, sy0 + 21, fill='#ef4444', outline='')
        c.create_text(mid_x + 10, sy0 + 18, text="REC", font=('Arial', 8, 'bold'), fill='#ef4444')
        c.create_text(mid_x + 35, sy0 + 18, text="🎙️", font=('Segoe UI', 10), fill='#00e676')

        speed_txt = f"{int(speed)}" if speed is not None else "--"
        c.create_text(sx1 - 28, sy0 + 24, text=speed_txt, font=('Arial', 24, 'bold italic'), fill='#ffffff')
        c.create_text(sx1 - 28, sy0 + 44, text="km/h", font=('Arial', 8, 'bold'), fill='#94a3b8')

        vx = (sx0 + sx1) // 2
        vy = sy0 + int((sy1 - sy0) * 0.38)
        col_l = '#ff1744' if lane_status == 'DEPART_LEFT' else '#00e676'
        col_r = '#ff1744' if lane_status == 'DEPART_RIGHT' else '#00e676'

        for i in range(12):
            t = i / 11.0
            y = vy + (t * t * 0.8 + t * 0.2) * (sy1 * 0.82 - vy)
            spread = 30 + t * 75
            bw = 6 + t * 18
            c.create_line(vx - spread - bw, y, vx - spread + bw, y, fill=col_l, width=int(2 + t * 3))
            c.create_line(vx + spread - bw, y, vx + spread + bw, y, fill=col_r, width=int(2 + t * 3))

        cy = vy + int((sy1 - vy) * 0.42)
        car_col = '#ff1744' if threat == 'DANGER' else ('#f59e0b' if threat == 'WARNING' else '#00e676')
        c.create_rectangle(vx - 36, cy - 20, vx + 36, cy + 18, fill='#182234', outline=car_col, width=3)
        c.create_rectangle(vx - 24, cy - 16, vx + 24, cy - 2, fill='#0a0f1d', outline=car_col, width=1)
        c.create_rectangle(vx - 30, cy + 6, vx - 18, cy + 12, fill='#ef4444', outline='')
        c.create_rectangle(vx + 18, cy + 6, vx + 30, cy + 12, fill='#ef4444', outline='')

        dist_str = f"{lead_dist:.1f}".replace('.', ',') if has_lead else "--"
        c.create_text(vx, cy + 44, text=dist_str, font=('Arial', 32, 'bold'),
                      fill='#ffffff' if threat != 'DANGER' else '#ff1744')

        c.create_oval(sx1 - 32, sy1 - 24, sx1 - 4, sy1 - 4, fill='#166534', outline='#4ade80', width=1)
        c.create_text(sx1 - 18, sy1 - 14, text="QC\nPASS", font=('Arial', 5, 'bold'), fill='#bbf7d0')

    def _build_telemetry_and_safety_panel(self, parent):
        self.safety_banner = tk.Frame(parent, bg=COLOR_PANEL, highlightthickness=1, height=42)
        self.safety_banner.pack(fill=tk.X, side=tk.TOP)
        self.safety_banner.pack_propagate(False)
        self.lbl_safety_icon = tk.Label(self.safety_banner, font=('Segoe UI', 9, 'bold'), padx=10)
        self.lbl_safety_icon.pack(side=tk.LEFT, fill=tk.Y)
        self.lbl_safety_time = tk.Label(self.safety_banner, font=('Consolas', 9, 'bold'), padx=12)
        self.lbl_safety_time.pack(side=tk.RIGHT)
        self.lbl_safety_text = tk.Label(self.safety_banner, font=('Segoe UI', 10, 'bold'), anchor='w')
        self.lbl_safety_text.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=12)
        self._set_banner('ok', "Đường thông thoáng, không có cảnh báo nguy hiểm")

        grid = tk.Frame(parent, bg=COLOR_BG)
        grid.pack(fill=tk.X, side=tk.BOTTOM)
        for i in range(4):
            grid.columnconfigure(i, weight=1, uniform='tele')

        def make_card(col, title, accent):
            card = tk.Frame(grid, bg=COLOR_PANEL, highlightbackground=COLOR_BORDER, highlightthickness=1)
            card.grid(row=0, column=col, sticky='nsew', padx=(0 if col == 0 else 8, 0))
            tk.Frame(card, bg=accent, width=3).pack(side=tk.LEFT, fill=tk.Y)
            body = tk.Frame(card, bg=COLOR_PANEL)
            body.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=10, pady=7)
            tk.Label(body, text=title, font=('Segoe UI', 8, 'bold'), bg=COLOR_PANEL,
                     fg=COLOR_TEXT_DIM, anchor='w').pack(fill=tk.X)
            val = tk.Label(body, text="--", font=('Segoe UI', 12, 'bold'), bg=COLOR_PANEL,
                           fg=COLOR_TEXT_MAIN, anchor='w', justify='left', wraplength=150)
            val.pack(fill=tk.X, pady=(2, 0))
            sub = tk.Label(body, text="--", font=('Segoe UI', 8), bg=COLOR_PANEL, fg=COLOR_TEXT_DIM,
                           anchor='nw', justify='left', wraplength=150, height=2)
            sub.pack(fill=tk.X)
            return val, sub

        self.tele_exec, self.tele_exec_sub = make_card(0, "ĐỘ TRỄ SUY LUẬN", COLOR_ACCENT)
        self.tele_fps, self.tele_fps_sub   = make_card(1, "TỐC ĐỘ XỬ LÝ", COLOR_GREEN)
        self.tele_env, self.tele_env_sub   = make_card(2, "MÔI TRƯỜNG ÁNH SÁNG", COLOR_AMBER)
        self.tele_obj, self.tele_obj_sub   = make_card(3, "MỤC TIÊU THEO DÕI", COLOR_PURPLE)

    def _set_banner(self, level, message):
        bg, border, pill_bg, pill_fg, title, status = BANNER_STYLES[level]
        self.safety_banner.config(bg=bg, highlightbackground=border)
        self.lbl_safety_icon.config(text=f" {title} ", bg=pill_bg, fg=pill_fg)
        self.lbl_safety_text.config(text=message, bg=bg, fg=COLOR_TEXT_MAIN)
        self.lbl_safety_time.config(text=status, bg=bg, fg=pill_bg)

    def _build_control_panel(self, parent):
        wrap = tk.Frame(parent, bg=COLOR_PANEL, highlightbackground=COLOR_BORDER,
                        highlightthickness=1, width=SIDEBAR_W)
        wrap.pack(side=tk.LEFT, fill=tk.Y)
        wrap.pack_propagate(False)

        self.btn_exit = FlatButton(wrap, "Thoát", self.on_exit, bg='#2a141a', fg='#f87171')
        self.btn_exit.pack(side=tk.BOTTOM, fill=tk.X, padx=14, pady=(6, 14))

        inner = tk.Frame(wrap, bg=COLOR_PANEL)
        inner.pack(fill=tk.BOTH, expand=True, padx=14, pady=(12, 0))

        def section(title, first=False):
            tk.Label(inner, text=title, font=('Segoe UI', 8, 'bold'), bg=COLOR_PANEL,
                     fg=COLOR_TEXT_DIM, anchor='w').pack(fill=tk.X, pady=(0 if first else 14, 5))

        def field_label(p, text):
            tk.Label(p, text=text, font=('Segoe UI', 8), bg=COLOR_PANEL,
                     fg=COLOR_TEXT_MUTED, anchor='w').pack(fill=tk.X, pady=(0, 2))

        section("NGUỒN VÀO", first=True)
        self.btn_load = FlatButton(inner, "Mở Video / Ảnh", self.on_load, bg=BTN_PRIMARY, fg='#ffffff')
        self.btn_load.pack(fill=tk.X)
        self.btn_webcam = FlatButton(inner, "Bật Webcam", self._on_webcam)
        self.btn_webcam.pack(fill=tk.X, pady=(6, 0))

        section("PHÁT")
        row = tk.Frame(inner, bg=COLOR_PANEL)
        row.pack(fill=tk.X)
        row.columnconfigure((0, 1), weight=1, uniform='play')
        self.btn_pause = FlatButton(row, "⏸ Tạm dừng", self.on_pause, bg=BTN_PAUSE, fg='#ffffff', padx=6)
        self.btn_pause.grid(row=0, column=0, sticky='ew', padx=(0, 3))
        self.btn_stop = FlatButton(row, "⏹ Dừng", lambda: self._stop_processing(True), padx=6)
        self.btn_stop.grid(row=0, column=1, sticky='ew', padx=(3, 0))

        section("MÔ HÌNH & HIỆU NĂNG")
        for label, var, vals in (
            ("Động cơ AI", self.var_engine, ['ONNX 192x320 (Siêu tốc)', 'ONNX INT8 (Nhẹ 37MB)',
                                             'ONNX 640x640', 'PyTorch CUDA (.pt)']),
            ("Độ phân giải", self.var_resolution, ['720p (Chuẩn nét)', '540p (Nhanh)', '480p (Siêu tốc)']),
        ):
            field_label(inner, label)
            ttk.Combobox(inner, textvariable=var, values=vals, state='readonly',
                         font=('Segoe UI', 9)).pack(fill=tk.X, pady=(0, 6))

        section("NGƯỠNG PHÁT HIỆN")
        th = tk.Frame(inner, bg=COLOR_PANEL)
        th.pack(fill=tk.X)
        th.columnconfigure(0, weight=1, uniform='th')
        th.columnconfigure(1, weight=1, uniform='th')
        for i, (label, var, vals) in enumerate((
            ("Conf xe", self.var_conf_yolop, ['0.20', '0.25', '0.30', '0.40', '0.50']),
            ("IOU", self.var_iou, ['0.30', '0.40', '0.45', '0.50']),
        )):
            f = tk.Frame(th, bg=COLOR_PANEL)
            f.grid(row=0, column=i, sticky='ew', padx=(0 if i == 0 else 6, 0))
            field_label(f, label)
            ttk.Combobox(f, textvariable=var, values=vals, state='readonly', width=6,
                         font=('Segoe UI', 9)).pack(fill=tk.X)

        section("MODULE")
        for text, var, color in (
            ("Vạch làn", self.enable_lane, COLOR_ACCENT),
            ("Phát hiện xe", self.enable_veh, COLOR_ACCENT),
            ("Theo vết xe (Tracking)", self.enable_tracking, COLOR_CYAN),
            ("Lệch làn (LDW)", self.enable_ldw, COLOR_ACCENT),
            ("Cự ly (FCW)", self.enable_fcw, COLOR_ACCENT),
            ("Còi báo", self.enable_sound, COLOR_AMBER),
            ("Turbo FPS", self.enable_turbo, COLOR_PURPLE),
        ):
            ToggleSwitch(inner, text, var, accent=color).pack(fill=tk.X, pady=2)

    def _engine_label(self, weights):
        if weights == YOLOPV2_ONNX_192_WEIGHTS:
            return "ONNX 192x320"
        if weights == YOLOPV2_ONNX_INT8_WEIGHTS:
            return "ONNX INT8"
        if weights.endswith('.onnx'):
            return "ONNX 640x640"
        return "PyTorch"

    def _load_models_async(self):
        def _loader():
            yolop_ok = False
            eng_name = self._engine_label(YOLOPV2_WEIGHTS)
            if os.path.exists(YOLOPV2_WEIGHTS):
                try:
                    self.root.after(0, lambda: self._update_model_pill(
                        f"Đang nạp YOLOPv2 ({eng_name})...", '#0284c7', '#ffffff'))
                    eng = YOLOPv2Engine(YOLOPV2_WEIGHTS, self.var_device.get(),
                                        float(self.var_conf_yolop.get()), float(self.var_iou.get()))
                    with self.lock:
                        self.yolop_engine = eng
                    yolop_ok = True
                except Exception as e:
                    print(f"[ERROR] Lỗi nạp YOLOPv2: {e}")

            if yolop_ok:
                txt, bg, fg = f"● HỆ THỐNG SẴN SÀNG ({eng_name})", '#065f46', '#6ee7b7'
            else:
                txt, bg, fg = "● LỖI: CHƯA NẠP ĐƯỢC MÔ HÌNH YOLOPv2", '#991b1b', '#fecaca'
            self.root.after(0, lambda: self._update_model_pill(txt, bg, fg))

        threading.Thread(target=_loader, daemon=True).start()

    def _update_model_pill(self, text, bg='#1e293b', fg='#94a3b8'):
        self.lbl_model_pill.config(text=f" {text} ", bg=bg, fg=fg)

    def _on_engine_change(self, *args):
        choice = self.var_engine.get()
        if '192x320' in choice:
            target_weights, tag = YOLOPV2_ONNX_192_WEIGHTS, "ONNX 192x320 (Siêu tốc)"
        elif 'INT8' in choice:
            target_weights, tag = YOLOPV2_ONNX_INT8_WEIGHTS, "ONNX INT8 192x320"
        elif '640' in choice or 'ONNX' in choice:
            target_weights, tag = YOLOPV2_ONNX_WEIGHTS, "ONNX 640x640"
        else:
            target_weights, tag = YOLOPV2_PT_WEIGHTS, "PyTorch CUDA"

        if not os.path.exists(target_weights):
            print(f"[WARN] Không tìm thấy file trọng số: {target_weights}")
            return

        dev, conf, iou = self.var_device.get(), float(self.var_conf_yolop.get()), float(self.var_iou.get())

        def _switcher():
            try:
                self.root.after(0, lambda: self._update_model_pill(f"Đang đổi sang {tag}...", '#0284c7', '#ffffff'))
                eng = YOLOPv2Engine(target_weights, dev, conf, iou)
                with self.lock:
                    self.yolop_engine = eng
                self._cached_ll_mask = None
                self.adas_controller.request_reset()
                self.root.after(0, lambda: self._update_model_pill(f"● ĐANG CHẠY: {tag}", '#065f46', '#6ee7b7'))
                print(f"[ENGINE] Đã chuyển đổi thành công sang {tag}!")
            except Exception as e:
                print(f"[ERROR] Lỗi khi đổi engine: {e}")

        threading.Thread(target=_switcher, daemon=True).start()

    def _render_view(self):
        if self.current_pil_img is None:
            return
        cw = max(10, self.canvas_width)
        ch = max(10, self.canvas_height)
        iw, ih = self.current_pil_img.size
        sc = min(cw / iw, ch / ih)
        dw = max(1, int(iw * sc))
        dh = max(1, int(ih * sc))

        if (dw, dh) != (iw, ih):
            img = self.current_pil_img.resize((dw, dh), Image.BILINEAR)
        else:
            img = self.current_pil_img

        self.photo_ref = ImageTk.PhotoImage(img)
        self.view_canvas.image = self.photo_ref
        px = max(0, (cw - dw) // 2)
        py = max(0, (ch - dh) // 2)

        if self.canvas_img_id is None or not self.view_canvas.find_withtag(self.canvas_img_id):
            self.view_canvas.delete('all')
            self.canvas_img_id = self.view_canvas.create_image(px, py, anchor='nw', image=self.photo_ref)
        else:
            self.view_canvas.coords(self.canvas_img_id, px, py)
            self.view_canvas.itemconfig(self.canvas_img_id, image=self.photo_ref)

    def _placeholder_results(self):
        if self.hud_backend:
            self.hud_backend.update_metrics(speed=0.0, lead_dist=0.0, has_lead=False,
                                            lane_status='NORMAL', lane_offset=0.0,
                                            threat='NORMAL', fps=0.0)
        if hasattr(self, 'hud_stat_fcw') and self.hud_stat_fcw:
            self.hud_stat_fcw.config(text="Xe trước: --", fg='#64748b')
            self.hud_stat_ldw.config(text="Chờ dữ liệu làn", fg='#64748b')
            self.hud_stat_status.config(text="SẴN SÀNG", fg='#64748b')
        if hasattr(self, 'lbl_target_count_badge') and self.lbl_target_count_badge:
            self.lbl_target_count_badge.config(text="● STANDBY", bg='#1e293b', fg='#94a3b8')
        if self.hud_canvas_fallback:
            self._draw_hud_canvas_fallback(speed=None, lead_dist=0, has_lead=False,
                                           lane_status='NORMAL', lane_offset=0.0, threat='NORMAL')

    def on_load(self):
        path = filedialog.askopenfilename(
            title='Chọn File Video hoặc Ảnh',
            filetypes=[
                ('Tất cả file media', '*.mp4 *.avi *.mov *.mkv *.jpg *.png *.jpeg *.webp'),
                ('Video Files', '*.mp4 *.avi *.mov *.mkv *.wmv'),
                ('Image Files', '*.jpg *.png *.jpeg *.bmp *.webp'),
                ('All files', '*.*')
            ]
        )
        if not path:
            return
        ext = os.path.splitext(path)[1].lower()
        if ext in VIDEO_EXT:
            self._load_video(path)
        elif ext in IMAGE_EXT:
            self._load_image(path)

    def _on_webcam(self):
        self._stop_processing()
        cap = cv2.VideoCapture(0, cv2.CAP_DSHOW)
        try:
            cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        except Exception:
            pass
        if not cap.isOpened():
            cap = cv2.VideoCapture(0)
        if not cap.isOpened():
            messagebox.showerror('Lỗi Webcam', 'Không thể kết nối với Webcam thiết bị!')
            return
        with self.lock:
            self.cap = cap
        self.is_video_file = False
        self.current_source = "Webcam Thiết Bị (0)"
        self.lbl_stream_source.config(text=f"● VIEWPORT: {self.current_source}", fg='#10b981')
        self._start_loop("Webcam")

    def _load_image(self, path):
        self._stop_processing()
        frame = cv2.imread(path)
        if frame is None:
            messagebox.showerror('Lỗi', f'Không mở được file ảnh:\n{path}')
            return
        self.current_source = os.path.basename(path)
        self.is_video_file = False
        self.lbl_stream_source.config(text=f"● VIEWPORT: ẢNH TĨNH [{self.current_source}]", fg='#38bdf8')

        self.adas_controller.reset()
        self._cached_ll_mask = None
        t0 = time.perf_counter()
        # Xử lý 2 lượt: tracker cần min_hits=2 mới hiển thị xe (ảnh tĩnh chỉ có 1 frame)
        for _ in range(2):
            ann, veh_dets, env, alerts, t_yolop, adas_res = self._process_frame(frame, 1)
        elapsed = time.perf_counter() - t0

        self.current_pil_img = Image.fromarray(cv2.cvtColor(ann, cv2.COLOR_BGR2RGB))
        self._render_view()
        self._update_telemetry(elapsed, env, 0, len(veh_dets), alerts, t_yolop, adas_res)
        self._update_results(veh_dets, adas_res)

    def _load_video(self, path):
        self._stop_processing()
        cap = cv2.VideoCapture(path)
        if not cap.isOpened():
            messagebox.showerror('Lỗi', f'Không mở được file video:\n{path}')
            return
        with self.lock:
            self.cap = cap
        self.is_video_file = True
        self.total_frames = int(cap.get(cv2.CAP_PROP_FRAME_COUNT) or 1)
        self.current_source = os.path.basename(path)
        self.lbl_stream_source.config(text=f"● VIEWPORT: VIDEO [{self.current_source}]", fg='#00f0ff')
        self._start_loop(path)

    def _start_loop(self, src):
        self.running = True
        self.paused = False
        self.stop_event.clear()
        self._seek_target = None
        self._cached_ll_mask = None
        self.adas_controller.reset()
        self._reset_play_buttons()
        self.worker_thread = threading.Thread(target=self._video_loop, args=(src,), daemon=True)
        self.worker_thread.start()

    def _reset_play_buttons(self):
        if self.btn_pause:
            self.btn_pause.config(text='⏸ Tạm dừng', bg=BTN_PAUSE)
        if self.btn_scrub_play:
            self.btn_scrub_play.config(text='⏸' if self.running else '▶')

    def on_pause(self):
        self.paused = not self.paused
        if self.btn_pause:
            self.btn_pause.config(
                text='▶ Tiếp tục' if self.paused else '⏸ Tạm dừng',
                bg=BTN_RESUME if self.paused else BTN_PAUSE
            )
        if self.btn_scrub_play:
            self.btn_scrub_play.config(text='▶' if self.paused else '⏸')

    def _on_scale_press(self, e):
        self.is_user_scrubbing = True

    def _on_scale_slide(self, val):
        """Khi kéo: chỉ cập nhật nhãn thời gian, KHÔNG seek (seek codec rất chậm)."""
        if self.is_video_file and self.total_frames > 0:
            fps = getattr(self, '_src_fps', 25.0) or 25.0
            target = int(float(val) / 100.0 * self.total_frames)
            cur, tot = int(target / fps), int(self.total_frames / fps)
            self.lbl_video_time.config(
                text=f"{cur // 60:02d}:{cur % 60:02d} / {tot // 60:02d}:{tot % 60:02d} [F: {target}/{self.total_frames}]")

    def _on_scale_release(self, e):
        """Khi thả chuột: yêu cầu worker thread seek một lần."""
        self.is_user_scrubbing = False
        if self.is_video_file and self.running and self.total_frames > 0:
            self._seek_target = int(float(self.var_video_pos.get()) / 100.0 * self.total_frames)

    def _video_loop(self, src):
        fps_target = self.cap.get(cv2.CAP_PROP_FPS) or 25.0
        if fps_target <= 0 or fps_target > 120:
            fps_target = 25.0
        frame_delay = 1.0 / fps_target
        self._src_fps = fps_target
        frame_idx = 0
        fps_counter = 0
        current_fps = fps_target
        fps_timer = time.perf_counter()
        next_frame_time = time.perf_counter()
        is_live = (src == "Webcam")

        while self.running and not self.stop_event.is_set():
            # Seek + reset thực hiện NGAY TRONG worker thread -> không race với process_frame
            seek = self._seek_target
            if seek is not None:
                self._seek_target = None
                with self.lock:
                    if self.cap is not None:
                        self.cap.set(cv2.CAP_PROP_POS_FRAMES, max(0, min(seek, self.total_frames - 1)))
                self._cached_ll_mask = None
                self.adas_controller.reset()
                next_frame_time = time.perf_counter()
            elif self.paused:
                time.sleep(0.04)
                next_frame_time = time.perf_counter()
                continue

            with self.lock:
                if self.cap is None or not self.cap.isOpened():
                    break
                ret, frame = self.cap.read()
                if self.is_video_file:
                    self.current_frame_idx = int(self.cap.get(cv2.CAP_PROP_POS_FRAMES) or 0)

            if not ret or frame is None:
                if is_live:
                    break
                with self.lock:
                    if self.cap:
                        self.cap.set(cv2.CAP_PROP_POS_FRAMES, 0)
                self._cached_ll_mask = None
                self.adas_controller.reset()
                next_frame_time = time.perf_counter()
                continue

            frame_idx += 1
            t0 = time.perf_counter()
            ann, veh_dets, env, alerts, t_yolop, adas_res = self._process_frame(frame, frame_idx)
            elapsed = time.perf_counter() - t0

            fps_counter += 1
            now = time.perf_counter()
            if now - fps_timer >= 0.5:
                current_fps = fps_counter / (now - fps_timer)
                fps_counter = 0
                fps_timer = now
                self.current_fps = current_fps

            cw = max(10, self.canvas_width)
            ch = max(10, self.canvas_height)
            fh, fw = ann.shape[:2]
            scale = min(cw / fw, ch / fh)
            dw = max(1, int(fw * scale))
            dh = max(1, int(fh * scale))
            resized_bgr = cv2.resize(ann, (dw, dh), interpolation=cv2.INTER_LINEAR)
            pil = Image.fromarray(cv2.cvtColor(resized_bgr, cv2.COLOR_BGR2RGB))

            if not self._render_busy:
                self._render_busy = True
                self.root.after(0, self._render_frame_callback,
                                pil, veh_dets, elapsed, env, current_fps, alerts, t_yolop, adas_res)

            if self.is_video_file and not self.is_user_scrubbing and self.total_frames > 0:
                pos_percent = (self.current_frame_idx / self.total_frames) * 100.0
                curr_sec = int(self.current_frame_idx / fps_target)
                tot_sec = int(self.total_frames / fps_target)
                time_str = (f"{curr_sec // 60:02d}:{curr_sec % 60:02d} / {tot_sec // 60:02d}:{tot_sec % 60:02d} "
                            f"[F: {self.current_frame_idx}/{self.total_frames}]")
                self.root.after(0, self._update_scrubber, pos_percent, time_str)

            if not is_live and not self.enable_turbo.get():
                next_frame_time += frame_delay
                sl = next_frame_time - time.perf_counter()
                if sl > 0.001:
                    time.sleep(sl)
                elif sl < -frame_delay * 2:
                    next_frame_time = time.perf_counter()

        # Kết thúc worker: không đụng widget Tk từ luồng này
        self.running = False
        with self.lock:
            if self.cap:
                self.cap.release()
                self.cap = None
        try:
            self.root.after(0, self._reset_play_buttons)
        except Exception:
            pass

    def _update_scrubber(self, percent, time_str):
        if not self.is_user_scrubbing:
            self.var_video_pos.set(percent)
            self.lbl_video_time.config(text=time_str)

    def _process_frame(self, frame, fidx):
        res_mode = self.var_resolution.get()
        if '480p' in res_mode:
            frame = cv2.resize(frame, (854, 480), interpolation=cv2.INTER_LINEAR)
        elif '540p' in res_mode:
            frame = cv2.resize(frame, (960, 540), interpolation=cv2.INTER_LINEAR)
        elif frame.shape[1] > 1280 or frame.shape[0] > 720:
            frame = cv2.resize(frame, (1280, 720), interpolation=cv2.INTER_LINEAR)

        H, W = frame.shape[:2]
        if self.enable_turbo.get() and (fidx % 10 != 0):
            env, mean_val = getattr(self, '_cached_env_tuple', ('Ban ngày (Chuẩn)', 135))
        else:
            env, mean_val = self._estimate_env(frame)
            self._cached_env_tuple = (env, mean_val)

        ann = frame.copy()
        veh_dets = []
        alerts = []
        t_yolop = 0.0
        adas_res = None

        with self.lock:
            y_eng = self.yolop_engine

        if y_eng is not None:
            t0 = time.perf_counter()
            try:
                y_eng.conf = float(self.var_conf_yolop.get())
                y_eng.iou = float(self.var_iou.get())
                y_eng.turbo = self.enable_turbo.get()

                lane_cad = self.lane_cadence
                should_infer_lane = (self.enable_lane.get() or self.enable_ldw.get()) and (
                    fidx % lane_cad == 0 or self._cached_ll_mask is None
                )

                da_mask, ll_mask, veh_dets = y_eng.infer(frame, infer_lane=should_infer_lane)

                if should_infer_lane and ll_mask is not None:
                    self._cached_ll_mask = ll_mask
                elif self._cached_ll_mask is not None:
                    ll_mask = self._cached_ll_mask

                if self.enable_lane.get() and ll_mask is not None:
                    ann = apply_seg_masks(ann, None, ll_mask, show_da=False, show_ll=True)

                should_run_adas = (
                    self.enable_ldw.get() or self.enable_fcw.get() or
                    self.enable_tracking.get() or self.enable_veh.get()
                )

                if should_run_adas:
                    src_fps = getattr(self, '_src_fps', 0) or 0
                    if self.is_video_file and src_fps > 0:
                        adas_ts = self.current_frame_idx / src_fps
                    else:
                        adas_ts = time.perf_counter()
                    adas_res = self.adas_controller.process_frame(
                        frame, ll_mask, da_mask, veh_dets, timestamp=adas_ts,
                        update_lane=should_infer_lane,
                        ego_speed_mps=(HUD_SIMULATED_SPEED / 3.6) if HUD_SIMULATED_SPEED else None
                    )

                    draw_veh = self.enable_veh.get()
                    draw_trk = self.enable_tracking.get()

                    if draw_veh and not draw_trk and not self.enable_fcw.get():
                        for vd in veh_dets:
                            x1, y1, x2, y2 = vd['bbox']
                            conf = vd['conf']
                            cv2.rectangle(ann, (x1, y1), (x2, y2), (0, 240, 255), 2)
                            tag = f"Xe ({conf * 100:.0f}%)"
                            (tw, th), _ = cv2.getTextSize(tag, cv2.FONT_HERSHEY_SIMPLEX, 0.45, 1)
                            cv2.rectangle(ann, (x1, max(0, y1 - th - 6)), (x1 + tw + 6, y1), (0, 240, 255), -1)
                            cv2.putText(ann, tag, (x1 + 3, max(th + 2, y1 - 3)),
                                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (11, 15, 25), 1, cv2.LINE_AA)
                        ann = self.adas_controller.render_hud(
                            ann, adas_res, draw_lane_corridor=self.enable_ldw.get(),
                            draw_vehicle_hud=False, draw_all_tracks=False)
                    else:
                        ann = self.adas_controller.render_hud(
                            ann, adas_res, draw_lane_corridor=self.enable_ldw.get(),
                            draw_vehicle_hud=draw_veh, draw_all_tracks=draw_trk)

                    if self.enable_fcw.get() or self.enable_ldw.get():
                        for alert_msg, alert_col, alert_type in adas_res['alerts']:
                            if 'FCW' in alert_type and not self.enable_fcw.get():
                                continue
                            if 'LDW' in alert_type and not self.enable_ldw.get():
                                continue
                            alerts.append((alert_msg, alert_col, alert_type))
            except Exception as e:
                import traceback
                traceback.print_exc()
                print(f"[WARN] Lỗi YOLOPv2 / ADAS: {e}")
            t_yolop = time.perf_counter() - t0

        for idx, alert_info in enumerate(alerts[:2]):
            alert_txt, alert_col = alert_info[0], alert_info[1]
            atw, ath = text_size(alert_txt, 0.8, 2)
            cv2.rectangle(ann, (16, 16 + idx * 46), (28 + atw, 56 + idx * 46), (15, 23, 42), -1)
            cv2.rectangle(ann, (16, 16 + idx * 46), (28 + atw, 56 + idx * 46), alert_col, 2)
            put_text(ann, alert_txt, (22, 46 + idx * 46), 0.8, alert_col, 2)

        # Còi theo mức độ: nguy hiểm dồn dập hơn cảnh báo thường
        now = time.time()
        if self.enable_sound.get() and buzzer_sound and alerts:
            critical = any(len(a) > 2 and a[2].endswith('DANGER') for a in alerts)
            cooldown = 0.9 if critical else 2.0
            if now - self.last_audio_alert_time > cooldown:
                self.last_audio_alert_time = now
                try:
                    buzzer_sound.play()
                except Exception:
                    pass

        # Thanh thông tin dưới: chỉ blend vùng ROI
        roi = ann[H - 30:H]
        cv2.addWeighted(np.full_like(roi, (25, 15, 11)), 0.8, roi, 0.2, 0, dst=roi)

        hud_info = f"FRAME: #{fidx} | YOLOPv2 PANOPTIC DRIVING PERCEPTION & ADAS"
        cv2.putText(ann, hud_info, (14, H - 9), cv2.FONT_HERSHEY_SIMPLEX, 0.44, (241, 245, 249), 1, cv2.LINE_AA)

        legend = "ĐỎ: Vạch làn | XANH/CAM/ĐỎ: Xe dẫn đầu | VÀNG: Cùng làn"
        lw, _ = text_size(legend, 0.42, 1)
        put_text(ann, legend, (max(10, W - lw - 14), H - 9), 0.42, (184, 163, 148), 1)

        return ann, veh_dets, env, alerts, t_yolop, adas_res

    def _estimate_env(self, bgr):
        s = cv2.resize(bgr, (64, 36), interpolation=cv2.INTER_NEAREST)
        m = float(np.mean(cv2.cvtColor(s, cv2.COLOR_BGR2GRAY)))
        if m < 65:
            return 'Ban đêm / Thiếu sáng', int(m)
        if m > 185:
            return 'Nắng gắt / Chói sáng', int(m)
        return 'Ban ngày (Chuẩn)', int(m)

    def _render_frame_callback(self, pil, veh_dets, elapsed, env, fps, alerts, t_yolop, adas_res=None):
        self.current_pil_img = pil
        self._render_view()
        self._render_busy = False

        now = time.time()
        if now - self._last_info_time >= 0.2:
            self._last_info_time = now
            self._update_telemetry(elapsed, env, fps, len(veh_dets), alerts, t_yolop, adas_res)

        if now - self._last_result_time >= 0.25:
            self._last_result_time = now
            self._update_results(veh_dets, adas_res)

    def _update_telemetry(self, elapsed, env, fps, n_veh=0, alerts=None, t_yolop=0.0, adas_res=None):
        tot_ms = elapsed * 1000
        y_ms = t_yolop * 1000

        self.tele_exec.config(text=f"{tot_ms:.1f} ms")
        self.tele_exec_sub.config(text=f"YOLOPv2+ADAS: {y_ms:.1f}ms")

        fps_color = COLOR_GREEN if fps >= 28 else (COLOR_AMBER if fps >= 15 else COLOR_RED)
        self.tele_fps.config(text=f"{fps:.1f} FPS" if fps > 0 else "-- FPS", fg=fps_color)
        self.tele_fps_sub.config(text="Mượt mà (Thời gian thực)" if fps >= 25 else "Đang xử lý luồng AI")

        mean_val = getattr(self, '_cached_env_tuple', ('', 135))[1]
        self.tele_env.config(text=env)
        self.tele_env_sub.config(text=f"Cảm biến độ sáng: {mean_val}/255")

        fcw = adas_res.get('fcw') if adas_res else None
        n_tracks = len(fcw.get('all_vehicles', [])) if fcw else 0
        n_in_lane = len(fcw.get('in_lane_vehicles', [])) if fcw else 0

        off_str, dist_str = "", "Xe trước: --"
        if adas_res:
            off_m = adas_res.get('ldw', {}).get('offset_m', 0.0)
            off_str = f"Lệch: {off_m:+.2f}m"
            lead = fcw.get('lead_vehicle') if fcw else None
            if lead:
                dist_str = f"Xe trước: {lead['dist_m']:.1f}m"

        if self.enable_tracking.get() and n_tracks > 0:
            self.tele_obj.config(text=f"{n_tracks} xe [Track ID]")
            self.tele_obj_sub.config(text=f"{n_in_lane} cùng làn • {dist_str}")
        else:
            self.tele_obj.config(text=f"{n_in_lane} xe cùng làn ({n_veh} tổng)")
            if adas_res:
                self.tele_obj_sub.config(text=f"{off_str} • {dist_str}")
            else:
                self.tele_obj_sub.config(text=f"Theo dõi tổng cộng: {n_veh} phương tiện")

        if alerts:
            is_critical = any(len(a) > 2 and a[2] in ('FCW_DANGER', 'LDW_DANGER') for a in alerts)
            self._set_banner('danger' if is_critical else 'warn', alerts[0][0])
        elif self.enable_tracking.get() and n_tracks > 0:
            self._set_banner('track', f"Đang theo vết {n_tracks} phương tiện (Active Track IDs)")
        elif n_veh > 0:
            self._set_banner('track', f"Theo dõi {n_veh} phương tiện trên cung đường")
        else:
            self._set_banner('ok', "Đường thông thoáng, không có cảnh báo nguy hiểm")

    def _update_results(self, veh_dets, adas_res=None):
        lead, lead_dist, ttc = None, 0.0, None
        fcw_level, ldw_level = 0, 0
        lane_status, lane_offset, lane_mode = 'NORMAL', 0.0, 'NONE'

        if adas_res:
            fcw = adas_res.get('fcw') or {}
            ldw = adas_res.get('ldw') or {}
            lead = fcw.get('lead_vehicle')
            fcw_level = fcw.get('threat_level', 0)
            if lead:
                lead_dist = float(lead['dist_m'])
                ttc = lead.get('ttc')
            lane_status = ldw.get('status', 'NORMAL')       # NORMAL/DRIFT_*/DEPARTURE_*/HOLD/NO_LANE
            lane_offset = float(ldw.get('offset_m', 0.0))
            ldw_level = ldw.get('alert_level', 0)
            lane_mode = ldw.get('lane_mode', 'NONE')

        has_lead = lead is not None
        departing = lane_status.startswith('DEPARTURE')

        if fcw_level >= 2 or ldw_level >= 2:
            threat_level = 'DANGER'
        elif fcw_level == 1:
            threat_level = 'WARNING'
        else:
            threat_level = 'NORMAL'

        # QML/fallback HUD dùng 'DEPART_LEFT' / 'DEPART_RIGHT'
        if lane_status == 'DEPARTURE_LEFT':
            hud_lane = 'DEPART_LEFT'
        elif lane_status == 'DEPARTURE_RIGHT':
            hud_lane = 'DEPART_RIGHT'
        else:
            hud_lane = 'NORMAL'

        speed = float(HUD_SIMULATED_SPEED) if HUD_SIMULATED_SPEED is not None else None

        if self.hud_backend:
            self.hud_backend.update_metrics(
                speed=speed or 0.0,
                lead_dist=lead_dist if has_lead else 0.0,
                has_lead=has_lead,
                lane_status=hud_lane,
                lane_offset=lane_offset,
                has_sign=False, sign_code="",
                threat=threat_level,
                fps=self.current_fps
            )

        if self.hud_canvas_fallback:
            self._draw_hud_canvas_fallback(
                speed=speed, lead_dist=lead_dist if has_lead else 0.0, has_lead=has_lead,
                lane_status=hud_lane, lane_offset=lane_offset, threat=threat_level)

        if hasattr(self, 'hud_stat_fcw') and self.hud_stat_fcw:
            if has_lead:
                ttc_str = f" • TTC: {ttc:.1f}s" if ttc is not None else ""
                fcw_col = '#ef4444' if fcw_level >= 2 else ('#f59e0b' if fcw_level == 1 else '#38bdf8')
                self.hud_stat_fcw.config(text=f"{lead_dist:.1f}m{ttc_str}", fg=fcw_col)
            else:
                self.hud_stat_fcw.config(text="Không có xe trước", fg='#94a3b8')

            if lane_status == 'DEPARTURE_LEFT':
                self.hud_stat_ldw.config(text=f"LỆCH TRÁI ({lane_offset:+.2f}m)", fg='#ef4444')
            elif lane_status == 'DEPARTURE_RIGHT':
                self.hud_stat_ldw.config(text=f"LỆCH PHẢI ({lane_offset:+.2f}m)", fg='#ef4444')
            elif lane_status in ('DRIFT_LEFT', 'DRIFT_RIGHT'):
                side = 'trái' if lane_status == 'DRIFT_LEFT' else 'phải'
                self.hud_stat_ldw.config(text=f"Bám mép {side} ({lane_offset:+.2f}m)", fg='#f59e0b')
            elif lane_status == 'HOLD':
                self.hud_stat_ldw.config(text="Đang giữ vạch làn", fg='#94a3b8')
            elif lane_status == 'NO_LANE' or lane_mode == 'NONE':
                self.hud_stat_ldw.config(text="Không thấy vạch làn", fg='#94a3b8')
            else:
                self.hud_stat_ldw.config(text=f"Giữ làn tốt ({lane_offset:+.2f}m)", fg='#4ade80')

            status_col = '#ef4444' if threat_level == 'DANGER' else ('#f59e0b' if threat_level == 'WARNING' else '#22c55e')
            status_text = "NGUY HIỂM" if threat_level == 'DANGER' else ("CẢNH BÁO" if threat_level == 'WARNING' else "AN TOÀN")
            self.hud_stat_status.config(text=status_text, fg=status_col)

        if hasattr(self, 'lbl_target_count_badge') and self.lbl_target_count_badge:
            badge_txt = "● NGUY HIỂM" if threat_level == 'DANGER' else ("● CHÚ Ý" if threat_level == 'WARNING' else "● AN TOÀN")
            badge_col = '#ef4444' if threat_level == 'DANGER' else ('#f59e0b' if threat_level == 'WARNING' else '#22c55e')
            self.lbl_target_count_badge.config(text=badge_txt, fg=badge_col)

    def _stop_processing(self, clear_ui=True):
        self.running = False
        self.stop_event.set()
        self._seek_target = None
        if self.worker_thread and self.worker_thread.is_alive():
            if threading.current_thread() != self.worker_thread:
                self.worker_thread.join(timeout=1.5)
        with self.lock:
            if self.cap:
                self.cap.release()
                self.cap = None
        self._reset_play_buttons()
        if clear_ui:
            self.current_pil_img = None
            self._render_standby_view()
            self._placeholder_results()
            self.lbl_stream_source.config(text="● VIEWPORT: CHỜ NGUỒN PHÁT (STANDBY)", fg='#38bdf8')
            self.var_video_pos.set(0)
            self.lbl_video_time.config(text="00:00 / 00:00 [F: 0/0]")

    def on_exit(self):
        try:
            import ctypes
            ctypes.windll.winmm.timeEndPeriod(1)
        except Exception:
            pass
        self._stop_processing()
        if hasattr(self, 'hud_view') and self.hud_view:
            try:
                self.hud_view.close()
            except Exception:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    app = ADASPanopticApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_exit)
    root.mainloop()


if __name__ == '__main__':
    main()