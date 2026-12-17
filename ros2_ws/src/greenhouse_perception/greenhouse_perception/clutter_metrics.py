"""How cluttered a wrist-camera depth picture is: numbers that can be computed the same way on real D405 frames and on simulated ones (pure numpy/cv2).
near_cover: share of the picture with plant closer than `near` metres; jumps: share of the measured picture at a depth step > `step` (leaf edges, layers);
layers: number of separate smooth depth regions larger than `min_px` pixels (how many leaves / stalks lie over each other); holes: share without depth;
edge_holes: share without depth within 2 pixels of a depth step (same definition as F4 of real_results/d405_field_2026-12-17)."""
import cv2
import numpy as np


def metrics(z, near=0.25, step=0.01, min_px=300):
    z = np.asarray(z, np.float32); ok = z > 0; k = np.ones((3, 3), np.uint8)
    hi = cv2.dilate(np.where(ok, z, 0), k); lo = cv2.erode(np.where(ok, z, 99.0), k); jump = ok & (hi - lo > step)
    smooth = (ok & ~jump).astype(np.uint8); n, lab, st, _ = cv2.connectedComponentsWithStats(smooth, 4)
    J = cv2.dilate((cv2.dilate(z, k) - cv2.erode(np.where(ok, z, 9.0), k) > step).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    return dict(edge_holes=float((~ok[J]).mean()) if J.any() else 0.0, near_cover=float((ok & (z < near)).mean()), jumps=float(jump.sum() / max(ok.sum(), 1)), layers=int((st[1:, cv2.CC_STAT_AREA] >= min_px).sum()), holes=float(1 - ok.mean()))
