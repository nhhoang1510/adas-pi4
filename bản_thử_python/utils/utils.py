import torch
import numpy as np
import cv2

def select_device(device=''):
    if device == 'cpu':
        return torch.device('cpu')
    if torch.cuda.is_available():
        return torch.device('cuda:0')
    return torch.device('cpu')

def letterbox(img, new_shape=(640, 640), color=(114, 114, 114), auto=True, scaleFill=False, scaleup=True, stride=32):
    shape = img.shape[:2]  # current shape [height, width]
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)

    # Scale ratio (new / old)
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    if not scaleup:
        r = min(r, 1.0)

    # Compute padding
    ratio = r, r
    new_unpad = int(round(shape[1] * r)), int(round(shape[0] * r))
    dw, dh = new_shape[1] - new_unpad[0], new_shape[0] - new_unpad[1]
    if auto:
        dw, dh = np.mod(dw, stride), np.mod(dh, stride)
    elif scaleFill:
        dw, dh = 0.0, 0.0
        new_unpad = (new_shape[1], new_shape[0])
        ratio = new_shape[1] / shape[1], new_shape[0] / shape[0]

    dw /= 2
    dh /= 2

    if shape[::-1] != new_unpad:
        img = cv2.resize(img, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    img = cv2.copyMakeBorder(img, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return img, ratio, (dw, dh)

def _make_grid(nx=20, ny=20):
    yv, xv = torch.meshgrid([torch.arange(ny), torch.arange(nx)], indexing='ij')
    return torch.stack((xv, yv), 2).view((1, 1, ny, nx, 2)).float()

def split_for_trace_model(pred=None, anchor_grid=None):
    z = []
    st = [8, 16, 32]
    for i in range(3):
        bs, _, ny, nx = pred[i].shape
        p = pred[i].view(bs, 3, 85, ny, nx).permute(0, 1, 3, 4, 2).contiguous()
        y = p.sigmoid()
        grid = _make_grid(nx, ny).to(p.device)
        y[..., 0:2] = (y[..., 0:2] * 2.0 - 0.5 + grid) * int(st[i])
        
        anc = anchor_grid[i]
        if not isinstance(anc, torch.Tensor):
            anc = torch.tensor(anc, device=p.device)
        if anc.shape != (1, 3, 1, 1, 2):
            anc = anc.view(1, 3, 1, 1, 2).to(p.device)
            
        y[..., 2:4] = (y[..., 2:4] * 2.0) ** 2 * anc
        z.append(y.view(bs, -1, 85))
    return torch.cat(z, 1)

def box_iou(box1, box2):
    def box_area(box):
        return (box[2] - box[0]) * (box[3] - box[1])

    area1 = box_area(box1.T)
    area2 = box_area(box2.T)

    inter = (torch.min(box1[:, None, 2:], box2[:, 2:]) - torch.max(box1[:, None, :2], box2[:, :2])).clamp(0).prod(2)
    return inter / (area1[:, None] + area2 - inter)

def xywh2xyxy(x):
    y = x.clone() if isinstance(x, torch.Tensor) else np.copy(x)
    y[:, 0] = x[:, 0] - x[:, 2] / 2
    y[:, 1] = x[:, 1] - x[:, 3] / 2
    y[:, 2] = x[:, 0] + x[:, 2] / 2
    y[:, 3] = x[:, 1] + x[:, 3] / 2
    return y

def non_max_suppression(prediction, conf_thres=0.25, iou_thres=0.45, max_det=300):
    candidates = prediction[..., 4] > conf_thres
    output = [torch.zeros((0, 6), device=prediction.device)] * prediction.shape[0]

    for xi, x in enumerate(prediction):
        x = x[candidates[xi]]
        if not x.shape[0]:
            continue

        x[:, 5:] *= x[:, 4:5]  # conf = obj_conf * cls_conf
        box = xywh2xyxy(x[:, :4])

        conf, j = x[:, 5:].max(1, keepdim=True)
        x = torch.cat((box, conf, j.float()), 1)[conf.view(-1) > conf_thres]

        if not x.shape[0]:
            continue

        # Lọc các class phương tiện giao thông (0=person, 1=bicycle, 2=car, 3=motorcycle, 5=bus, 7=truck)
        traffic_mask = (x[:, 5] == 0) | (x[:, 5] == 1) | (x[:, 5] == 2) | (x[:, 5] == 3) | (x[:, 5] == 5) | (x[:, 5] == 7)
        x = x[traffic_mask]
        if not x.shape[0]:
            continue

        boxes, scores = x[:, :4], x[:, 4]
        try:
            import torchvision
            i = torchvision.ops.nms(boxes, scores, iou_thres)
        except Exception:
            # Fallback CPU PyTorch NMS
            order = scores.sort(descending=True)[1]
            keep = []
            while order.numel() > 0:
                if order.numel() == 1:
                    keep.append(order.item())
                    break
                k = order[0].item()
                keep.append(k)
                ious = box_iou(boxes[k].unsqueeze(0), boxes[order[1:]])[0]
                idx = (ious <= iou_thres).nonzero(as_tuple=False).squeeze()
                if idx.numel() == 0:
                    break
                order = order[idx + 1]
            i = torch.tensor(keep, dtype=torch.long, device=prediction.device)

        if i.shape[0] > max_det:
            i = i[:max_det]
        output[xi] = x[i]

    return output

def scale_coords(img1_shape, coords, img0_shape, ratio_pad=None):
    if ratio_pad is None:
        gain = min(img1_shape[0] / img0_shape[0], img1_shape[1] / img0_shape[1])
        pad = (img1_shape[1] - img0_shape[1] * gain) / 2, (img1_shape[0] - img0_shape[0] * gain) / 2
    else:
        gain = ratio_pad[0][0]
        pad = ratio_pad[1]

    coords[:, [0, 2]] -= pad[0]
    coords[:, [1, 3]] -= pad[1]
    coords[:, :4] /= gain
    coords[:, 0].clamp_(0, img0_shape[1])
    coords[:, 1].clamp_(0, img0_shape[0])
    coords[:, 2].clamp_(0, img0_shape[1])
    coords[:, 3].clamp_(0, img0_shape[0])
    return coords

def lane_line_mask(ll=None):
    if isinstance(ll, torch.Tensor):
        ll = ll.cpu().numpy()
    if ll.ndim == 4:
        ll = ll[0]
    if ll.shape[0] == 2:
        mask = (ll[1] > ll[0]).astype(np.uint8) * 255
    else:
        mask = (ll[0] > 0.35).astype(np.uint8) * 255
    return mask

def driving_area_mask(seg=None):
    if isinstance(seg, torch.Tensor):
        seg = seg.cpu().numpy()
    if seg.ndim == 4:
        seg = seg[0]
    if seg.shape[0] == 2:
        mask = (seg[1] > seg[0]).astype(np.uint8) * 255
    else:
        mask = (seg[0] > 0.5).astype(np.uint8) * 255
    return mask

def plot_one_box(x, img, color=None, label=None, line_thickness=None):
    pass

def show_seg_result(img, result, is_demo=False):
    pass
