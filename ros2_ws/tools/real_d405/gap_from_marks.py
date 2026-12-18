#!/usr/bin/env python3
"""3D sizes of the student's marks (mark_stalks.py output): stem centre -> stem surface, surface -> first branch (the gap the cut must hit), with the frame's depth.
The order of the two stem points comes from marks.py (corrected 2026-12-18).
usage: python3 gap_from_marks.py <recording.db3> <marks.json> <out.json> [picture.jpg]"""
import json, sys
import numpy as np, cv2
from marks import stalk_points
from rs_db3 import caminfo, image, open_db, rows, rows_at

rec, mk, out = sys.argv[1:4]; c = open_db(rec); P = "/device_0/sensor_0/"; 
Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]; M = json.load(open(mk)); want = [int(k) for k, v in M.items() if v]; C, D = (rows_at(c, P + t, want) for t in ("Color_0/image/data", "Depth_0/image/data")); res, tiles = [], []


def p3(z, uv, r=3):
    a, b = Kd[0] * (uv[0] - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (uv[1] - Kc[5]) / Kc[4] + Kd[5]; w = z[int(b) - r:int(b) + r + 1, int(a) - r:int(a) + r + 1]; w = w[w > 0]
    if not w.size: return None
    zz = float(np.median(w)); return np.array([(a - Kd[2]) * zz / Kd[0], (b - Kd[5]) * zz / Kd[4], zz])


for k, stalks in sorted(M.items(), key=lambda x: int(x[0])):
    if not stalks: continue
    z = image(D[int(k)][1])["img"].astype(float) * 1e-4; im = np.ascontiguousarray(image(C[int(k)][1])["img"][..., ::-1])
    for s in stalks:
        q = stalk_points(s); J, E, B = (p3(z, x) for x in q); d = lambda a, b: round(1e3 * float(np.linalg.norm(a - b)), 1) if a is not None and b is not None else None
        res.append(dict(frame=int(k), joint_edge_mm=d(J, E), gap_edge_branch_mm=d(E, B), depth_m=round(float(E[2]), 3) if E is not None else None))
        for pt, col in zip(q, ((0, 255, 255), (255, 120, 0), (0, 0, 255))): cv2.circle(im, tuple(int(v) for v in pt), 6, col, 2)
        cv2.line(im, tuple(int(v) for v in q[1]), tuple(int(v) for v in q[2]), (255, 255, 255), 1)
    cv2.putText(im, f"frame {k}", (10, 30), 0, 0.9, (255, 255, 255), 2); tiles.append(cv2.resize(im, (424, 240)))
g = [r["gap_edge_branch_mm"] for r in res if r["gap_edge_branch_mm"] is not None]
summ = dict(generator="tools/real_d405/gap_from_marks.py", stalks=len(res), with_depth=len(g), gap_mm_median=round(float(np.median(g)), 1) if g else None, gap_mm_min_max=[min(g), max(g)] if g else None, stalks_list=res)
json.dump(summ, open(out, "w"), indent=1); print(json.dumps({k: v for k, v in summ.items() if k != "stalks_list"})); [print(r) for r in res]
if len(sys.argv) > 4:
    while len(tiles) % 3: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(sys.argv[4], np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
