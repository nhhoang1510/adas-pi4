"""ONNX -> ncnn for the app's detectors, with the INT8 recipe that keeps the detections.

  to_ncnn.py <model.onnx> <W>x<H> <out_base> [frames_dir]

Writes <out_base>.ncnn.param/.bin (float) next to the model, and, with frames_dir,
<out_base>_int8.ncnn.param/.bin as well. The app loads the float pair by default and the INT8
pair only with ADAS_NCNN_INT8=1 (CameraWorker.h: adas_ncnn_model).

Why the INT8 pair needs care: ncnn quantizes activations per layer, not per channel like the ORT
QDQ models, and depthwise convolutions suffer most from that. Leaving every depthwise layer in
float cost little time and brought NanoDet back from 205 to 398 boxes on test_chuan.mp4 (float
ncnn: 491, ORT INT8: 471), so this script drops them from the calibration table.

Needs: pip install pnnx, and ncnn's ncnn2table / ncnn2int8 / ncnnoptimize on PATH or in NCNN_BIN.
Calibration frames are 640x360 dashcam jpgs, letterboxed here exactly as the app does it.
"""
import os
import subprocess
import sys

import cv2
import numpy as np

onnx_path, size, out_base = sys.argv[1], sys.argv[2], sys.argv[3]
frames_dir = sys.argv[4] if len(sys.argv) > 4 else ''
W, H = (int(v) for v in size.lower().split('x'))
NCNN_BIN = os.environ.get('NCNN_BIN', '')
work = os.path.dirname(os.path.abspath(out_base)) or '.'
nanodet = H == W                                    # NanoDet: square input, caffe-style mean/std


def tool(name):
    return os.path.join(NCNN_BIN, name) if NCNN_BIN else name


def pnnx_bin():
    """The pip package ships the converter as a binary, not as a runnable module."""
    try:
        import pnnx
        cand = os.path.join(os.path.dirname(pnnx.__file__), "pnnx")
        if os.access(cand, os.X_OK):
            return cand
    except ImportError:
        pass
    return "pnnx"


def run(*cmd):
    subprocess.run([str(c) for c in cmd], check=True, stdout=subprocess.DEVNULL)


def letterbox(frame, fill):
    s = min(W / frame.shape[1], H / frame.shape[0])
    nw, nh = round(frame.shape[1] * s), round(frame.shape[0] * s)
    out = np.full((H, W, 3), fill, np.uint8)
    out[:nh, :nw] = cv2.resize(frame, (nw, nh), interpolation=cv2.INTER_LINEAR)
    return out


# 1. ONNX -> ncnn (pnnx names the blobs in0 / out0, which is what the engines ask for)
run(pnnx_bin(), onnx_path, 'inputshape=[1,3,%d,%d]' % (H, W), 'fp16=0')
stem = os.path.splitext(onnx_path)[0].replace('-', '_').replace('.', '_')
param, binf = stem + '.ncnn.param', stem + '.ncnn.bin'
os.replace(param, out_base + '.ncnn.param')
os.replace(binf, out_base + '.ncnn.bin')
print('float model ->', out_base + '.ncnn.param/.bin')
if not frames_dir:
    sys.exit(0)

# 2. calibration images, letterboxed like the app (and channel-swapped for the RGB models,
#    because ncnn2table only reads files as BGR)
calib = os.path.join(work, 'calib_' + os.path.basename(out_base))
os.makedirs(calib, exist_ok=True)
frames = sorted(f for f in os.listdir(frames_dir) if f.endswith('.jpg'))
for i, name in enumerate(frames):
    frame = cv2.imread(os.path.join(frames_dir, name))
    if frame is None:
        continue
    band = frame if nanodet else frame[16:16 + 224]          # the app's sign band at the default horizon
    img = letterbox(band, 0 if nanodet else 114)
    cv2.imwrite('%s/%04d.png' % (calib, i), img if nanodet else cv2.cvtColor(img, cv2.COLOR_BGR2RGB))
listfile = os.path.join(work, os.path.basename(out_base) + '_list.txt')
with open(listfile, 'w') as fh:
    fh.writelines(os.path.join(calib, n) + '\n' for n in sorted(os.listdir(calib)))

# 3. fuse, calibrate, quantize - with every depthwise layer dropped from the table
opt_param, opt_bin = os.path.join(work, 'opt.param'), os.path.join(work, 'opt.bin')
run(tool('ncnnoptimize'), out_base + '.ncnn.param', out_base + '.ncnn.bin', opt_param, opt_bin, 0)
mean = '[103.53,116.28,123.675]' if nanodet else '[0,0,0]'
norm = '[0.017429,0.017507,0.017125]' if nanodet else '[0.003922,0.003922,0.003922]'
table = os.path.join(work, os.path.basename(out_base) + '.table')
run(tool('ncnn2table'), opt_param, opt_bin, listfile, table,
    'mean=' + mean, 'norm=' + norm, 'shape=[0,0,3]', 'pixel=BGR', 'thread=%d' % (os.cpu_count() or 4), 'method=kl')
depthwise = {l.split()[1] for l in open(opt_param) if l.startswith('ConvolutionDepthWise')}
kept = [l for l in open(table) if l.split()[0] not in depthwise]
with open(table, 'w') as fh:
    fh.writelines(kept)
run(tool('ncnn2int8'), opt_param, opt_bin, out_base + '_int8.ncnn.param', out_base + '_int8.ncnn.bin', table)
for f in (opt_param, opt_bin):
    os.remove(f)
print('INT8 model ->', out_base + '_int8.ncnn.param/.bin  (%d depthwise layers left float)' % len(depthwise))
