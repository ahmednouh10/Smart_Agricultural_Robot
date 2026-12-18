#!/usr/bin/env python3
"""Rules T5 and T6 (sim_results/stalk_model/RULES.md amendment 2): the 5-point stalk model on the student's marked real frames.
T5: a marked stalk is found when a detection's JP is within 10 % of the box diagonal of the marked joint. Box as drawn for training: the three marks plus 2 cm of main stem above and below
the joint (amendment 3; the first version used the three marks + 40 px, a much smaller box than the rule says).
T6: for found stalks, 3D distance between the predicted and the marked first branch (FB), both lifted with the frame's depth (median of 7 x 7 valid pixels).
usage: ~/venvs/yolo/bin/python exam_student_marks.py <weights> <recording.db3> <marks.json> <out.json> [conf=0.25] [iou=0.7: overlap above which the weaker detection is dropped]"""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "real_d405")); from rs_db3 import caminfo, image, open_db, rows
from ultralytics import YOLO

w, rec, mk, out = sys.argv[1:5]; conf = float(sys.argv[5]) if len(sys.argv) > 5 else 0.25; iou = float(sys.argv[6]) if len(sys.argv) > 6 else 0.7; M = YOLO(w); c = open_db(rec); P = "/device_0/sensor_0/"
C = rows(c, P + "Color_0/image/data"); D = rows(c, P + "Depth_0/image/data"); Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]


def p3(z, uv, r=3):
    a, b = Kd[0] * (uv[0] - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (uv[1] - Kc[5]) / Kc[4] + Kd[5]
    if not (r <= a < z.shape[1] - r and r <= b < z.shape[0] - r): return None
    ww = z[int(b) - r:int(b) + r + 1, int(a) - r:int(a) + r + 1]; ww = ww[ww > 0]
    if not ww.size: return None
    zz = float(np.median(ww)); return np.array([(a - Kd[2]) * zz / Kd[0], (b - Kd[5]) * zz / Kd[4], zz])


rowsout, n = [], 0
for k, stalks in json.load(open(mk)).items():
    if not stalks: continue
    rgb = image(C[int(k)][1])["img"]; z = image(D[int(k)][1])["img"].astype(float) * 1e-4; r = M.predict(np.ascontiguousarray(rgb[..., ::-1]), imgsz=960, conf=conf, iou=iou, verbose=False)[0]
    kp = r.keypoints.xy.cpu().numpy() if r.keypoints is not None and len(r.boxes) else np.zeros((0, 5, 2)); used = set()
    for s in stalks:
        n += 1; J, E, B = (np.array(s[x]) for x in ("joint", "edge", "branch")); Jz = p3(z, J); stem_px = 0.02 * Kc[4] / (Jz[2] if Jz is not None else 0.10)
        Q = np.array([J, E, B, J + [0, stem_px], J - [0, stem_px]]); size = float(np.linalg.norm(np.ptp(Q, 0)))   # box as in training: marks + 2 cm of stem above and below the joint
        d = [(np.linalg.norm(q[1] - J) / size, i) for i, q in enumerate(kp) if i not in used]; best = min(d) if d else (9, -1)
        row = dict(frame=int(k), found=bool(best[0] <= 0.10))
        if row["found"]:
            used.add(best[1]); q = kp[best[1]]; Bt, Bp, Et, Ep = p3(z, B), p3(z, q[4]), p3(z, E), p3(z, q[3])
            row.update(fb_px=round(float(np.linalg.norm(q[4] - B)), 1), fb_mm=round(1e3 * float(np.linalg.norm(Bp - Bt)), 1) if Bt is not None and Bp is not None else None,
                       edge_mm=round(1e3 * float(np.linalg.norm(Ep - Et)), 1) if Et is not None and Ep is not None else None)
        rowsout.append(row)
f = [r for r in rowsout if r["found"]]; e = [r["fb_mm"] for r in f if r.get("fb_mm") is not None]
res = dict(iou=iou, generator="tools/stalk_model/exam_student_marks.py", weights=os.path.abspath(w), confidence=conf, marked=n,
           T5=dict(found=len(f), share=round(len(f) / max(n, 1), 3), verdict="PASS" if len(f) / max(n, 1) >= 0.60 else "FAIL"),
           T6=dict(with_depth=len(e), median_fb_mm=round(float(np.median(e)), 1) if e else None, within_6mm=round(float(np.mean(np.array(e) <= 6)), 3) if e else None,
                   verdict="PASS" if e and np.median(e) <= 4 and np.mean(np.array(e) <= 6) >= 0.8 else "FAIL"), stalks=rowsout)
json.dump(res, open(out, "w"), indent=1); print(json.dumps({k: v for k, v in res.items() if k != "stalks"}))
