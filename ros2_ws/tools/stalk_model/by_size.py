#!/usr/bin/env python3
"""Exam result split by how large the stalk is in the picture (near or far). Only a description: no setting is chosen with it.
usage: ~/venvs/yolo/bin/python by_size.py <weights.pt> <dataset folder> <split> <out.json>"""
import glob, json, os, sys
import numpy as np, cv2
from ultralytics import YOLO
from evaluate import CLOSE, CONF, JP, labels, match

w, root, split, out = sys.argv[1:5]; M = YOLO(w); rows = []
for p in sorted(glob.glob(os.path.join(root, "images", split, "*"))):
    im = cv2.imread(p); h, wd = im.shape[:2]; r = M.predict(im, imgsz=960, conf=0.05, verbose=False)[0]; n = 0 if r.keypoints is None else len(r.boxes)
    K = r.keypoints.xy.cpu().numpy().astype(float) if n else np.zeros((0, 5, 2)); C = r.boxes.conf.cpu().numpy() if n else np.zeros(0)
    gt = labels(os.path.join(root, "labels", split, os.path.splitext(os.path.basename(p))[0] + ".txt"), wd, h); hi = {i: e for i, _, e in match(gt, list(K[C >= CONF]))}; lo = {i for i, _, _ in match(gt, list(K))}
    rows += [(d / wd, i in hi, i in lo, hi.get(i, np.nan), hi.get(i, np.nan) * d * 960 / wd) for i, (d, g) in enumerate(gt) if g[JP, 2] > 0]
R = np.array(rows, float); q = np.quantile(R[:, 0], [0, 1 / 3, 2 / 3, 1]); res = dict(generator="tools/stalk_model/by_size.py", split=split, note="size = label diagonal / picture width; px at 960 px picture width")
for k, name in enumerate(("far third", "middle third", "near third")):
    m = (R[:, 0] >= q[k]) & ((R[:, 0] < q[k + 1]) | (k == 2)); f = m & (R[:, 1] > 0)
    res[name] = dict(labelled=int(m.sum()), found=int(f.sum()), share=round(float(R[m, 1].mean()), 3), share_at_conf_005=round(float(R[m, 2].mean()), 3), joint_median_px=round(float(np.median(R[f, 4])), 1), joint_p90_px=round(float(np.percentile(R[f, 4], 90)), 1), within_5_percent=round(float((R[f, 3] <= CLOSE).mean()), 3))
print(json.dumps(res, indent=1)); json.dump(res, open(out, "w"), indent=1)
