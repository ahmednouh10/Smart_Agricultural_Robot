#!/usr/bin/env python3
"""Trial T5 (sim_results/a5_camera_real/RULES.md): the walk from the leaf to the stem on the student's marked real frames. The scan's piece does not exist for a hand-held
recording: it is the straight line from the marked stem centre through the marked first branch, 15 to 45 mm out, moved by up to 6 mm in a random direction.
usage: eval_leaf_to_stem.py <recording.db3> <marks.json> <out.json> [--fuse 2] [--seed 1] [--pictures out.jpg]"""
import argparse, json, math, os, sys
import cv2, numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.leaf_to_stem import trace_to_stem                  # noqa: E402
from greenhouse_perception.stalk_tracer import lift                           # noqa: E402
from marks import stalk_points                                               # noqa: E402
from rs_db3 import caminfo, image, open_db, rows, rows_at                     # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("rec"); ap.add_argument("marks"); ap.add_argument("out"); ap.add_argument("--fuse", type=int, default=2); ap.add_argument("--seed", type=int, default=1); ap.add_argument("--pictures")
a = ap.parse_args(); c = open_db(a.rec); P = "/device_0/sensor_0/"; marks = json.load(open(a.marks)); want = [int(k) for k, v in marks.items() if v]
D = rows_at(c, P + "Depth_0/image/data", [k + i for k in want for i in range(-a.fuse, a.fuse + 1)]); C = rows_at(c, P + "Color_0/image/data", want) if a.pictures else {}
Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]; K = (Kd[0], Kd[4], Kd[2], Kd[5])
to_d = lambda uv: np.array([Kd[0] * (uv[0] - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (uv[1] - Kc[5]) / Kc[4] + Kd[5]]); rng = np.random.default_rng(a.seed); res, tiles = [], []
for k, stalks in sorted(marks.items(), key=lambda x: int(x[0])):
    if not stalks: continue
    Z = np.stack([image(D[f][1])["img"].astype(float) * 1e-4 for f in range(int(k) - a.fuse, int(k) + a.fuse + 1) if f in D]); z = np.nan_to_num(np.nanmedian(np.where(Z > 0, Z, np.nan), axis=0), nan=0.0)
    for s in stalks:
        E, B = (to_d(np.array(x, float)) for x in stalk_points(s)[1:]); Et, Bt = lift(z, K, E), lift(z, K, B); row = dict(frame=int(k), truth_depth=Et is not None and Bt is not None, ok=False, reason="no depth at the marks"); r = None
        if row["truth_depth"]:
            gap = float(np.linalg.norm(Bt - Et)); u = (Bt - Et) / gap; e = rng.normal(size=3); e *= rng.uniform(0, 0.006) / np.linalg.norm(e)
            piece = Et + np.arange(0.012, 0.0425, 0.0015)[:, None] * u + e; r = trace_to_stem(z, K, piece, None); row.update(ok=r.ok, reason=r.reason, gap_mm=round(1e3 * gap, 1))
            if r.ok:
                v = r.cut_3d - 0.5 * (Et + Bt); along = float((r.cut_3d - Et) @ u) / gap; row.update(cut_mm=round(1e3 * float(np.linalg.norm(v)), 2), along=round(along, 2), stem_r_mm=round(1e3 * r.stem_r, 1), branch_seen=r.branch_seen)
        res.append(row)
        if a.pictures:
            q = np.ascontiguousarray(image(C[int(k)][1])["img"][..., ::-1]).copy(); back = lambda p: (int(Kc[0] * (p[0] - Kd[2]) / Kd[0] + Kc[2]), int(Kc[4] * (p[1] - Kd[5]) / Kd[4] + Kc[5]))
            for p_, col in ((E, (255, 120, 0)), (B, (0, 0, 255))): cv2.circle(q, back(p_), 9, col, 2)
            if row["truth_depth"]:
                for p in piece[::4]: cv2.circle(q, back((K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3])), 2, (0, 255, 255), -1)
                for p in r.path: cv2.circle(q, back(p[:2]), 1, (255, 255, 0), -1)
                if r.ok: p = r.cut_3d; cv2.circle(q, back((K[0] * p[0] / p[2] + K[2], K[1] * p[1] / p[2] + K[3])), 6, (255, 0, 255), -1)
            cv2.putText(q, f"frame {k} " + (f"cut {row['cut_mm']} mm" if row["ok"] else row["reason"]), (8, 26), 0, 0.7, (255, 255, 255), 2); tiles.append(cv2.resize(q, (424, 240)))
A = [r for r in res if r["ok"]]; cm = np.array([r["cut_mm"] for r in A]); why = [r["reason"] for r in res if not r["ok"]]
summ = dict(generator="tools/real_d405/eval_leaf_to_stem.py", recording=os.path.basename(a.rec), seed=a.seed, marked=len(res), answers=len(A), median_mm=round(float(np.median(cm)), 2) if len(cm) else None, within_6mm=int((cm <= 6).sum()), over_10mm=int((cm > 10).sum()),
            T5="PASS" if len(A) >= 0.75 * len(res) and len(cm) and np.median(cm) <= 4 else "FAIL", reasons={k: why.count(k) for k in set(why)}, stalks=res)
json.dump(summ, open(a.out, "w"), indent=1); print(json.dumps({k: v for k, v in summ.items() if k != "stalks"}))
if a.pictures:
    while len(tiles) % 4: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(a.pictures, np.vstack([np.hstack(tiles[i:i + 4]) for i in range(0, len(tiles), 4)]))
