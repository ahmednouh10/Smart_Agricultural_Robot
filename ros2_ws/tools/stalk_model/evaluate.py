#!/usr/bin/env python3
"""Exam of the stalk finder (rules T1-T4 in sim_results/stalk_model/RULES.md).
usage: ~/venvs/yolo/bin/python evaluate.py <weights.pt> <dataset folder> <split> <out.json> [picture.jpg]"""
import glob, json, math, os, sys
import numpy as np

CONF, FOUND, CLOSE = 0.25, 0.10, 0.05
JP, EDGE, PD = 1, 3, 4


def match(gt, det):
    """gt: list of (diagonal px, keypoints 5x3), det: list of keypoints 5x2, best confidence first. One detection per label, nearest joints first."""
    pairs = sorted((float(np.linalg.norm(d[JP] - g[JP, :2])) / diag, i, j) for i, (diag, g) in enumerate(gt) if g[JP, 2] > 0 for j, d in enumerate(det)); ui, uj, out = set(), set(), []
    for e, i, j in pairs:
        if e <= FOUND and i not in ui and j not in uj: ui.add(i); uj.add(j); out.append((i, j, e))
    return out


def angle(a, b):
    c = float(a @ b) / max(float(np.linalg.norm(a) * np.linalg.norm(b)), 1e-9); return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def grade(images):
    """images: list of (gt, det) as in match()."""
    n = found = extra = 0; err, ang = [], []
    for gt, det in images:
        m = match(gt, det); n += sum(g[JP, 2] > 0 for _, g in gt); found += len(m); extra += len(det) - len(m)
        for i, j, e in m:
            g, d = gt[i][1], det[j]; err.append(e)
            if g[EDGE, 2] > 0 and g[PD, 2] > 0: ang.append(angle(g[PD, :2] - g[EDGE, :2], d[PD] - d[EDGE]))
    t1 = found / n if n else 0.0; t2 = float(np.mean(np.array(err) <= CLOSE)) if err else 0.0; t3 = float(np.median(ang)) if ang else None; v = lambda ok: "PASS" if ok else "FAIL"
    return dict(images=len(images), labelled=int(n), found=found, T1=dict(share_found=round(t1, 3), verdict=v(t1 >= 0.70)),
                T2=dict(share_within_5_percent=round(t2, 3), median_error_percent=round(100 * float(np.median(err)), 2) if err else None, verdict=v(t2 >= 0.80)),
                T3=dict(median_deg=None if t3 is None else round(t3, 1), p90_deg=round(float(np.percentile(ang, 90)), 1) if ang else None, n=len(ang), verdict=v(t3 is not None and t3 <= 10)), T4=dict(found_without_label=extra))


def labels(path, w, h):
    out = []
    for l in open(path):
        r = np.array(l.split(), float); k = r[5:].reshape(5, 3) * [w, h, 1]; out.append((math.hypot(r[3] * w, r[4] * h), k))
    return out


def main():
    import cv2
    from ultralytics import YOLO
    w, root, split, out = sys.argv[1:5]; M = YOLO(w); images, show = [], []
    for p in sorted(glob.glob(os.path.join(root, "images", split, "*"))):
        im = cv2.imread(p); h, wd = im.shape[:2]; r = M.predict(im, imgsz=960, conf=CONF, verbose=False)[0]; det = [] if r.keypoints is None or len(r.boxes) == 0 else list(r.keypoints.xy.cpu().numpy().astype(float))
        gt = labels(os.path.join(root, "labels", split, os.path.splitext(os.path.basename(p))[0] + ".txt"), wd, h); images.append((gt, det)); show.append(p)
    res = dict(generator="tools/stalk_model/evaluate.py", weights=os.path.abspath(w), split=split, confidence=CONF, **grade(images)); print(json.dumps(res, indent=1)); json.dump(res, open(out, "w"), indent=1)
    if len(sys.argv) > 5:
        T = []
        for k in np.linspace(0, len(show) - 1, 6).astype(int):
            im = cv2.imread(show[k]); s = im.shape[1] / 960
            for _, g in images[k][0]:
                for q in (JP, EDGE, PD):
                    if g[q, 2] > 0: cv2.circle(im, tuple(int(v) for v in g[q, :2]), int(9 * s), (255, 255, 255), int(2 * s) or 1)
            for d in images[k][1]:
                a, b, c = (tuple(int(v) for v in d[q]) for q in (JP, EDGE, PD)); cv2.line(im, a, b, (0, 0, 255), int(3 * s)); cv2.line(im, b, c, (0, 0, 255), int(3 * s)); cv2.circle(im, a, int(5 * s), (0, 255, 255), -1)
            T.append(cv2.resize(im, (800, 450)))
        cv2.imwrite(sys.argv[5], np.vstack([np.hstack(T[i:i + 2]) for i in (0, 2, 4)]))


if __name__ == "__main__": main()
