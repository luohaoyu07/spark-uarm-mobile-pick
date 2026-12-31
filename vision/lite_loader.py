"""Self-contained loader for YOLOv5-Lite best.pt without pandas/seaborn/torchvision.
Injects minimal stubs only for unused plotting / augmentation imports and supplies pure-torch NMS.
"""
import os
import sys
import types
import numpy as np
import cv2
import torch


def _nms_pytorch(boxes, scores, iou_threshold):
    if boxes.numel() == 0:
        return torch.empty((0,), dtype=torch.int64, device=boxes.device)
    x1, y1, x2, y2 = boxes.unbind(1)
    areas = (x2 - x1).clamp(min=0) * (y2 - y1).clamp(min=0)
    order = scores.argsort(descending=True)
    keep = []
    while order.numel() > 0:
        i = order[0].item()
        keep.append(i)
        if order.numel() == 1:
            break
        rest = order[1:]
        xx1 = torch.clamp(x1[rest], min=x1[i].item() if False else x1[i])
        yy1 = torch.clamp(y1[rest], min=y1[i])
        xx2 = torch.clamp(x2[rest], max=x2[i])
        yy2 = torch.clamp(y2[rest], max=y2[i])
        w = (xx2 - xx1).clamp(min=0)
        h = (yy2 - yy1).clamp(min=0)
        inter = w * h
        iou = inter / (areas[i] + areas[rest] - inter + 1e-7)
        keep_next = torch.nonzero(iou <= iou_threshold, as_tuple=False).squeeze(1)
        order = rest[keep_next]
    return torch.tensor(keep, dtype=torch.long, device=boxes.device)


def _letterbox(im, new_shape=(640, 640), color=(114, 114, 114), auto=True, scaleup=True, stride=32):
    shape = im.shape[:2]  # (h, w)
    if isinstance(new_shape, int):
        new_shape = (new_shape, new_shape)
    r = min(new_shape[0] / shape[0], new_shape[1] / shape[1])
    if not scaleup:
        r = min(r, 1.0)
    ratio = r, r
    new_unpad = (int(round(shape[1] * r)), int(round(shape[0] * r)))
    dw = new_shape[1] - new_unpad[0]
    dh = new_shape[0] - new_unpad[1]
    if auto:
        dw, dh = np.mod(dw, stride), np.mod(dh, stride)
    dw /= 2
    dh /= 2
    if shape[::-1] != new_unpad:
        im = cv2.resize(im, new_unpad, interpolation=cv2.INTER_LINEAR)
    top, bottom = int(round(dh - 0.1)), int(round(dh + 0.1))
    left, right = int(round(dw - 0.1)), int(round(dw + 0.1))
    im = cv2.copyMakeBorder(im, top, bottom, left, right, cv2.BORDER_CONSTANT, value=color)
    return im, ratio, (dw, dh)


def setup_lite_env(lite_dir):
    if lite_dir not in sys.path:
        sys.path.insert(0, lite_dir)
    # Stub pandas (only used in AutoShape AutoShape dataframe wrapper)
    if "pandas" not in sys.modules:
        pd = types.ModuleType("pandas")
        class _DF:
            def __init__(self, *a, **k): pass
        pd.DataFrame = _DF
        pd.options = types.SimpleNamespace(display=types.SimpleNamespace(max_columns=10, max_rows=10))
        sys.modules["pandas"] = pd
    # Stub seaborn (only used in plots)
    if "seaborn" not in sys.modules:
        sys.modules["seaborn"] = types.ModuleType("seaborn")
    # Stub torchvision with pure-torch nms
    if "torchvision" not in sys.modules:
        tv = types.ModuleType("torchvision")
        ops = types.ModuleType("torchvision.ops")
        ops.nms = _nms_pytorch
        tv.ops = ops
        sys.modules["torchvision"] = tv
        sys.modules["torchvision.ops"] = ops
    # Stub utils.datasets.letterbox to avoid heavy dataset imports
    import importlib.util
    if "utils.datasets" not in sys.modules:
        spec = importlib.util.find_spec("utils.datasets")
        ud = types.ModuleType("utils.datasets")
        ud.letterbox = _letterbox
        sys.modules["utils.datasets"] = ud


def load_lite_model(pt_path, lite_dir=None):
    lite_dir = lite_dir or os.path.join(os.path.dirname(os.path.abspath(__file__)), "yolov5lite")
    setup_lite_env(lite_dir)
    orig_load = torch.load
    def compat_load(*a, **kw):
        kw["weights_only"] = False
        return orig_load(*a, **kw)
    torch.load = compat_load
    from models.experimental import attempt_load
    model = attempt_load(pt_path, map_location="cpu")
    model.eval()
    model.float()
    names = model.names if hasattr(model, "names") else model.module.names
    return model, names


def infer_bgr(model, names, bgr, conf_thres=0.25, iou_thres=0.45, imgsz=640):
    from utils.general import non_max_suppression, scale_coords
    im, ratio, (dw, dh) = _letterbox(bgr, imgsz, stride=32, auto=True)
    im_in = np.ascontiguousarray(im[:, :, ::-1].transpose(2, 0, 1))
    im_t = torch.from_numpy(im_in).float().unsqueeze(0) / 255.0
    with torch.no_grad():
        pred = model(im_t)
        if isinstance(pred, (list, tuple)):
            pred = pred[0]
        dets = non_max_suppression(pred, conf_thres, iou_thres, classes=None, agnostic=False)[0]
    out = []
    if dets is not None and len(dets):
        dets[:, :4] = scale_coords(im.shape[:2], dets[:, :4], bgr.shape).round()
        for row in dets.tolist():
            x1, y1, x2, y2, conf, cid = row
            cid_i = int(cid)
            cname = names[cid_i] if isinstance(names, (list, tuple)) else names[int(cid)]
            cx = max(0.0, min(bgr.shape[1], 0.5 * (x1 + x2)))
            cy = max(0.0, min(bgr.shape[0], 0.5 * (y1 + y2)))
            out.append({
                "cls_id": cid_i,
                "name": str(cname),
                "conf": round(float(conf), 3),
                "x1": round(max(0.0, x1), 1), "y1": round(max(0.0, y1), 1),
                "x2": round(min(bgr.shape[1], x2), 1), "y2": round(min(bgr.shape[0], y2), 1),
                "cx": round(cx, 1), "cy": round(cy, 1),
            })
    return out
