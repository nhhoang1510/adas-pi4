import os
import cv2
import numpy as np
import torch
from PIL import Image

from utils.utils import (
    select_device, letterbox, split_for_trace_model,
    non_max_suppression, scale_coords, lane_line_mask, driving_area_mask
)

ANCHORS = [
    [[12, 16], [19, 36], [40, 28]],
    [[36, 75], [76, 55], [72, 146]],
    [[142, 110], [192, 243], [459, 401]]
]


class YOLOPv2Engine:
    """Động cơ suy luận YOLOPv2 đa nền tảng (ONNX Runtime / PyTorch)."""

    def __init__(self, weights, device_id='cpu', conf=0.3, iou=0.45, imgsz=640):
        self.conf = conf
        self.iou = iou
        self.imgsz = imgsz
        self.stride = 32
        self.weights = weights
        self.is_onnx = weights.endswith('.onnx')
        self.turbo = False
        self.turbo_imgsz = 512

        self.is_int8 = ('int8' in os.path.basename(weights).lower())

        if self.is_onnx:
            import onnxruntime as ort
            so = ort.SessionOptions()
            so.graph_optimization_level = ort.GraphOptimizationLevel.ORT_ENABLE_ALL
            providers = ['DmlExecutionProvider', 'CPUExecutionProvider'] if device_id != 'cpu' else ['CPUExecutionProvider']
            available = ort.get_available_providers()
            active_providers = [p for p in providers if p in available] or ['CPUExecutionProvider']
            print(f"[YOLOPv2 ONNX] Đang nạp weights: {weights} ({active_providers}) (INT8: {self.is_int8})")
            self.session = ort.InferenceSession(weights, so, providers=active_providers)
            self.input_name = self.session.get_inputs()[0].name

            in_shape = self.session.get_inputs()[0].shape
            if len(in_shape) == 4 and isinstance(in_shape[2], int) and isinstance(in_shape[3], int):
                self.infer_shape = (in_shape[2], in_shape[3])
                dummy_h, dummy_w = in_shape[2], in_shape[3]
            else:
                self.infer_shape = None
                dummy_h, dummy_w = imgsz, imgsz

            self.device = torch.device('cuda' if torch.cuda.is_available() and device_id != 'cpu' else 'cpu')
            self.half = False
            dummy = np.zeros((1, 3, dummy_h, dummy_w), dtype=np.float32)
            self.session.run(None, {self.input_name: dummy})
            provider_name = active_providers[0].replace('ExecutionProvider', '')
            shape_str = f"{dummy_h}x{dummy_w}" if self.infer_shape else f"{imgsz}x{imgsz}"
            print(f"[YOLOPv2 ONNX] Sẵn sàng hoạt động với {provider_name}! Độ phân giải: {shape_str}")
        else:
            self.infer_shape = None
            self.device = select_device(str(device_id))
            self.half = self.device.type != 'cpu'
            print(f"[YOLOPv2 PyTorch] Đang nạp weights: {weights} ({self.device})")
            self.model = torch.jit.load(weights, map_location=self.device)
            self.model.to(self.device)
            if self.half:
                self.model.half()
            self.model.eval()
            dummy = torch.zeros(1, 3, imgsz, imgsz).to(self.device)
            dummy = dummy.half() if self.half else dummy.float()
            with torch.inference_mode():
                self.model(dummy)
            print("[YOLOPv2 PyTorch] Sẵn sàng hoạt động!")

    def infer(self, bgr_frame, infer_lane=True):
        orig = bgr_frame
        H0, W0 = orig.shape[:2]
        if hasattr(self, 'infer_shape') and self.infer_shape:
            infer_size = self.infer_shape
        else:
            infer_size = self.turbo_imgsz if getattr(self, 'turbo', False) else self.imgsz
        img = letterbox(orig, infer_size, stride=self.stride)[0]

        if self.is_onnx:
            img_in = img[:, :, ::-1].transpose(2, 0, 1)
            norm = 1.0 if self.is_int8 else (1.0 / 255.0)
            img_in = np.ascontiguousarray(img_in, dtype=np.float32) * norm
            img_in = np.expand_dims(img_in, axis=0)

            res = self.session.run(None, {self.input_name: img_in})

            # 3 detection heads
            det_heads = [torch.from_numpy(res[0]).to(self.device),
                         torch.from_numpy(res[1]).to(self.device),
                         torch.from_numpy(res[2]).to(self.device)]
            anc_tensors = [torch.tensor(a, device=self.device).float() for a in ANCHORS]
            pred_cat = split_for_trace_model(det_heads, anc_tensors)
            pred_res = non_max_suppression(pred_cat, self.conf, self.iou)

            da_mask = driving_area_mask(torch.from_numpy(res[3])) if len(res) > 3 else None
            ll_mask = lane_line_mask(torch.from_numpy(res[4])) if (len(res) > 4 and infer_lane) else None
            input_shape = img_in.shape[2:]
        else:
            img = img[:, :, ::-1].transpose(2, 0, 1)
            img = np.ascontiguousarray(img)
            img_t = torch.from_numpy(img).to(self.device)
            img_t = img_t.half() if self.half else img_t.float()
            img_t /= 255.0
            if img_t.ndimension() == 3:
                img_t = img_t.unsqueeze(0)
            with torch.inference_mode():
                [pred, anchor_grid], seg, ll = self.model(img_t)
            pred_cat = split_for_trace_model(pred, anchor_grid)
            pred_res = non_max_suppression(pred_cat, self.conf, self.iou)
            da_mask = driving_area_mask(seg) if seg is not None else None
            ll_mask = lane_line_mask(ll) if infer_lane else None
            input_shape = img_t.shape[2:]

        vehicle_dets = []
        for det in pred_res:
            if det is not None and len(det):
                det[:, :4] = scale_coords(input_shape, det[:, :4], orig.shape).round()
                for *xyxy, conf, cls in reversed(det):
                    x1 = int(xyxy[0]); y1 = int(xyxy[1])
                    x2 = int(xyxy[2]); y2 = int(xyxy[3])
                    vehicle_dets.append({
                        'conf': float(conf),
                        'cls': int(cls),
                        'bbox': (x1, y1, x2, y2),
                    })
        return da_mask, ll_mask, vehicle_dets
