"""Leaflet detection (best.pt, YOLO26-L pose) and lifting of the leaflet-base keypoints to 3-D. No ROS imports.

best.pt: classes {0 Early Blight, 1 Healthy, 2 Late Blight, 3 Powdery Mildew, 4 Septoria Leaf Spot}, one keypoint per detection =
the BASE of the leaflet (where the blade meets its stalk on the rachis), not the petiole at the main stem.
"""
from dataclasses import dataclass, field

import numpy as np

HEALTHY = "Healthy"


@dataclass
class Detection:
    cls_id: int
    cls_name: str
    score: float
    box: tuple                    # x1, y1, x2, y2 [px]
    kpt: tuple                    # keypoint (u, v) [px]
    kpt_conf: float = 1.0
    base_cam: np.ndarray = None   # 3-D leaflet base in the optical frame [m] (None: no depth)
    depth_source: str = ""        # 'keypoint' | 'nearest_leaf' | ''
    extra: dict = field(default_factory=dict)


class LeafletDetector:
    """Ultralytics wrapper: CPU, torch threads, conf threshold. rgb: HxWx3 uint8 RGB image."""

    def __init__(self, model_path, conf=0.25, imgsz=640, threads=2, device=0):
        """device: CUDA index (default 0, amendment A2) or "cpu"; falls back to the CPU when CUDA is not available."""
        import torch
        from ultralytics import YOLO
        torch.set_num_threads(int(threads))
        if device != "cpu" and not torch.cuda.is_available(): device = "cpu"
        self.model = YOLO(model_path); self.conf, self.imgsz, self.device = float(conf), int(imgsz), device
        self.names = dict(self.model.names)

    def detect(self, rgb):
        r = self.model.predict(np.ascontiguousarray(rgb[..., ::-1]), conf=self.conf, imgsz=self.imgsz, device=self.device, verbose=False)[0]
        out = []
        if r.boxes is None or len(r.boxes) == 0: return out
        b = r.boxes.xyxy.cpu().numpy(); c = r.boxes.conf.cpu().numpy(); k = r.boxes.cls.cpu().numpy().astype(int)
        kp = r.keypoints.xy.cpu().numpy() if r.keypoints is not None else np.full((len(b), 1, 2), np.nan)
        kc = r.keypoints.conf.cpu().numpy() if (r.keypoints is not None and r.keypoints.conf is not None) else np.ones((len(b), 1))
        for i in range(len(b)):
            out.append(Detection(int(k[i]), self.names[int(k[i])], float(c[i]), tuple(float(v) for v in b[i]),
                                 (float(kp[i, 0, 0]), float(kp[i, 0, 1])), float(kc[i, 0])))
        return out


def keypoint_depth(depth, kpt, box, window=5, behind_m=0.08, leaf_band_m=0.04):
    """Depth [m] for a leaflet-base keypoint. depth: HxW float, nan = invalid. Median over a window x window patch at the keypoint;
    if the patch has no valid depth, or it lies more than behind_m behind the median depth of the box (the keypoint is off the leaf,
    on the background), fall back to the valid pixel nearest to the keypoint inside the box whose depth is within leaf_band_m of
    the box median. Returns (u, v, z, source) or None."""
    h, w = depth.shape; u, v = kpt
    x1, y1, x2, y2 = (int(np.clip(round(c), 0, lim - 1)) for c, lim in zip(box, (w, h, w, h)))
    bd = depth[y1:y2 + 1, x1:x2 + 1]; bvals = bd[np.isfinite(bd)]; med_box = float(np.median(bvals)) if bvals.size else None
    if np.isfinite(u) and np.isfinite(v):
        iu, iv = int(round(u)), int(round(v)); r = window // 2
        patch = depth[max(iv - r, 0):iv + r + 1, max(iu - r, 0):iu + r + 1] if (0 <= iu < w and 0 <= iv < h) else np.empty((0, 0))
        vals = patch[np.isfinite(patch)]
        if vals.size and (med_box is None or float(np.median(vals)) <= med_box + behind_m):
            return float(u), float(v), float(np.median(vals)), "keypoint"
    if med_box is None: return None
    ok = np.isfinite(bd) & (np.abs(bd - med_box) <= leaf_band_m)
    if not ok.any(): return None
    yy, xx = np.nonzero(ok); xx = xx + x1; yy = yy + y1
    ku, kv = (u, v) if (np.isfinite(u) and np.isfinite(v)) else ((x1 + x2) / 2.0, (y1 + y2) / 2.0)
    j = int(np.argmin((xx - ku) ** 2 + (yy - kv) ** 2))
    return float(xx[j]), float(yy[j]), float(depth[yy[j], xx[j]]), "nearest_leaf"


def lift_detections(dets, depth, intr, T_base_cam=None):
    """Fills base_cam (optical frame) for every detection; returns the list of detections that got a 3-D point. If T_base_cam (4x4,
    optical -> target frame) is given, d.extra['base'] holds the point in the target frame."""
    out = []
    for d in dets:
        r = keypoint_depth(depth, d.kpt, d.box)
        if r is None: continue
        u, v, z, src = r
        d.base_cam = intr.unproject(u, v, z); d.depth_source = src
        if T_base_cam is not None: d.extra["base"] = T_base_cam[:3, :3] @ d.base_cam + T_base_cam[:3, 3]
        out.append(d)
    return out
