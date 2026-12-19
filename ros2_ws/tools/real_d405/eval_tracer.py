#!/usr/bin/env python3
"""Rules G1-G5 of real_results/stalk_tracer/RULES.md: the training-free stalk tracer on the student's marked real frames.
usage: python3 eval_tracer.py <recording.db3> <marks.json> <out.json> [--pictures out.jpg] [--seed 1]"""
import argparse, json, math, os, sys, time
import numpy as np, cv2
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.stalk_tracer import TracerConfig, lift, trace_vote   # noqa: E402
from marks import stalk_points                                               # noqa: E402
from rs_db3 import caminfo, image, open_db, rows, rows_at                             # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("rec"); ap.add_argument("marks"); ap.add_argument("out"); ap.add_argument("--pictures"); ap.add_argument("--seed", type=int, default=1); ap.add_argument("--max-out", type=float, default=0.0, help="mm: the cut is never farther than this from the traced stem edge (option D, trial limit D5)"); ap.add_argument("--fuse", type=int, default=0, help="median of the valid depths of frames k-n..k+n (the robot holds the camera still)")
a = ap.parse_args(); c = open_db(a.rec); P = "/device_0/sensor_0/"; marks = json.load(open(a.marks)); want = [int(k) for k, v in marks.items() if v]
C = rows_at(c, P + "Color_0/image/data", want) if a.pictures else {}; D = rows_at(c, P + "Depth_0/image/data", [k + i for k in want for i in range(-a.fuse, a.fuse + 1)])
Kd = caminfo(rows(c, P + "Depth_0/image/camera_info", 1)[0][1])["K"]; Kc = caminfo(rows(c, P + "Color_0/image/camera_info", 1)[0][1])["K"]; K = (Kd[0], Kd[4], Kd[2], Kd[5])
to_d = lambda uv: np.array([Kd[0] * (uv[0] - Kc[2]) / Kc[0] + Kd[2], Kd[4] * (uv[1] - Kc[5]) / Kc[4] + Kd[5]])
rng = np.random.default_rng(a.seed); cfg = TracerConfig(); res, tiles = [], []
for k, stalks in sorted(marks.items(), key=lambda x: int(x[0])):
    if not stalks: continue
    Z = np.stack([image(D[f][1])["img"].astype(float) * 1e-4 for f in range(int(k) - a.fuse, int(k) + a.fuse + 1) if f in D]); Zm = np.where(Z > 0, Z, np.nan)
    z = np.nan_to_num(np.nanmedian(Zm, axis=0), nan=0.0) if a.fuse else Z[0]; img = np.ascontiguousarray(image(C[int(k)][1])["img"][..., ::-1]) if a.pictures else None
    for s in stalks:
        J, E, B = (to_d(np.array(x, float)) for x in stalk_points(s)); Jz = lift(z, K, J, 4)
        zj = Jz[2] if Jz is not None else 0.10; off = rng.uniform(0, 0.005) * Kd[0] / zj; ang = rng.uniform(0, 2 * math.pi)
        seed = J + off * np.array([math.cos(ang), math.sin(ang)])
        h = (B - J) / max(np.linalg.norm(B - J), 1e-9); t = math.radians(rng.uniform(-25, 25)); hint = np.array([h[0] * math.cos(t) - h[1] * math.sin(t), h[0] * math.sin(t) + h[1] * math.cos(t)])
        t0 = time.perf_counter(); r = trace_vote(z, K, seed, hint, cfg); dt = time.perf_counter() - t0
        if r.ok and a.max_out > 0 and np.linalg.norm(r.cut_3d - r.edge_3d) > 1e-3 * a.max_out:      # the point of the traced centre line at that distance
            Q = np.array([((q[0] - K[2]) * q[3] / K[0], (q[1] - K[3]) * q[3] / K[1], q[3]) for q in r.path]); r.cut_3d = Q[int(np.argmin(np.abs(np.linalg.norm(Q - r.edge_3d, axis=1) - 1e-3 * a.max_out)))]
        Et, Bt = lift(z, K, E), lift(z, K, B); row = dict(frame=int(k), ok=r.ok, reason=r.reason, ms=round(1e3 * dt, 1), truth_depth=Et is not None and Bt is not None)
        if r.ok and row["truth_depth"]:
            Ct = 0.5 * (Et + Bt); gap = float(np.linalg.norm(Bt - Et)); u = (Bt - Et) / gap; v = r.cut_3d - Et
            along = float(v @ u) / gap; side = float(np.linalg.norm(v - (v @ u) * u))
            row.update(cut_mm=round(1e3 * float(np.linalg.norm(r.cut_3d - Ct)), 2), along=round(along, 3), side_mm=round(1e3 * side, 2), gap_mm=round(1e3 * gap, 1),
                       branch_seen=r.branch_seen, edge_mm=round(1e3 * float(np.linalg.norm(r.edge_3d - Et)), 1), dir_deg=round(math.degrees(math.acos(min(1.0, abs(float(r.direction @ u))))), 1),
                       inside=bool(0.15 <= along <= 0.85 and side <= 0.004))
        res.append(row)
        if img is not None and len(tiles) < 24:
            q = img.copy()
            for pt in r.path: cv2.circle(q, (int(pt[0]), int(pt[1])), 1, (255, 255, 0), -1)
            for p_, col in ((E, (255, 120, 0)), (B, (0, 0, 255)), (J, (0, 255, 255))): cv2.circle(q, tuple(int(x) for x in p_), 8, col, 2)
            if r.ok: cv2.circle(q, tuple(int(x) for x in r.edge_px), 5, (255, 120, 0), -1)
            if r.ok and r.branch_px is not None: cv2.circle(q, tuple(int(x) for x in r.branch_px), 5, (0, 0, 255), -1)
            cv2.putText(q, f"frame {k} {'cut ' + str(row.get('cut_mm')) + ' mm' if r.ok else r.reason}", (8, 26), 0, 0.7, (255, 255, 255), 2); tiles.append(cv2.resize(q, (424, 240)))
n = len(res); A = [r for r in res if r["ok"] and r["truth_depth"]]; cm = np.array([r["cut_mm"] for r in A]) if A else np.array([])
summ = dict(generator="tools/real_d405/eval_tracer.py", recording=os.path.basename(a.rec), seed=a.seed, fuse=a.fuse, marked=n, answers=sum(r["ok"] for r in res),
            G1=dict(share=round(sum(r["ok"] for r in res) / max(n, 1), 3), verdict="PASS" if sum(r["ok"] for r in res) / max(n, 1) >= 0.6 else "FAIL"),
            G2=dict(median_mm=round(float(np.median(cm)), 2) if len(cm) else None, within_6mm=round(float(np.mean(cm <= 6)), 3) if len(cm) else None,
                    verdict="PASS" if len(cm) and np.median(cm) <= 4 and np.mean(cm <= 6) >= 0.8 else "FAIL"),
            G3=dict(inside=round(float(np.mean([r["inside"] for r in A])), 3) if A else None, verdict="PASS" if A and np.mean([r["inside"] for r in A]) >= 0.8 else "FAIL"),
            G4=dict(median_deg=round(float(np.median([r["dir_deg"] for r in A])), 1) if A else None, verdict="PASS" if A and np.median([r["dir_deg"] for r in A]) <= 15 else "FAIL"),
            G5=dict(share_over_10mm=round(float(np.mean(cm > 10)), 3) if len(cm) else None, verdict="PASS" if len(cm) and np.mean(cm > 10) <= 0.10 else "FAIL"),
            reasons={k_: sum(r["reason"] == k_ for r in res) for k_ in {r["reason"] for r in res if not r["ok"]}}, ms_median=float(np.median([r["ms"] for r in res])), stalks=res)
json.dump(summ, open(a.out, "w"), indent=1); print(json.dumps({k_: v for k_, v in summ.items() if k_ != "stalks"}))
if a.pictures and tiles:
    while len(tiles) % 3: tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(a.pictures, np.vstack([np.hstack(tiles[i:i + 3]) for i in range(0, len(tiles), 3)]), [cv2.IMWRITE_JPEG_QUALITY, 85])
