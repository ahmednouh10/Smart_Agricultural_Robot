#!/usr/bin/env python3
"""Trial T1-T4 of sim_results/a5_camera_real/RULES.md: cut points on saved close-ups, present method against the walk from the leaf. No mission.
usage: leaf_trace_bench.py <run dir> <detections.pkl> <out.json> [--draws 3] [--part 0/1] [--methods new,present]   (yolo venv, workspace sourced, NVIDIA EGL)
detections.pkl: (intrinsics, [dict(file, dets)]) of the saved scan pictures."""
import argparse, glob, json, os, pickle, re, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from close_up_bench import C, Replay, np                                                       # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("run"); ap.add_argument("dets"); ap.add_argument("out"); ap.add_argument("--draws", type=int, default=3); ap.add_argument("--part", default="0/1"); ap.add_argument("--methods", default="new,present")
a = ap.parse_args(); part, n = (int(x) for x in a.part.split("/")); s = Replay(a.run); num = lambda f: int(re.search(r"_(\d+)\.npz", f)[1])
intr, D = pickle.load(open(a.dets, "rb")); D = {os.path.basename(x["file"]): x["dets"] for x in D}; cfg = C.CamConfig(stem_line_y=0.46); stops = [q["stop_pose"]["x"] for q in s.man["areas"]]
station = lambda cam: int(np.argmin([abs(float(cam[0, 3]) - x) for x in stops]))

# the stalk pieces: the scan pictures again, in the order of the mission
files = sorted([f for f in glob.glob(s.R + "scan_*.npz") if os.path.basename(f) in D] + glob.glob(s.R + "refine_*.npz"), key=num); mem, trk, known, jobs = {}, {}, {}, []
CACHE = a.dets.replace(".pkl", ".pieces.pkl")                     # rebuilt once per mission; delete it after a change of the scan step
if os.path.exists(CACHE): jobs, files = pickle.load(open(CACHE, "rb")), []
for f in files:
    z = np.load(f); b = os.path.basename(f)
    if b.startswith("scan_"):
        side = b.split("_")[1]; key = (side, station(z["cam"])); mem.setdefault(key, C.ScanMemory()); trk.setdefault(key, C.LeafTracker(cfg, key[1])); d = z["depth_mm"] / 1000.0
        c, _ = C.analyse_scan_follow(D[b], np.where(d > 0, d, np.nan), intr, z["cam"], cfg, z["stems"].reshape(-1, 2), mem[key]); trk[key].add(side, c); continue
    lid = re.match(r"refine_(.+)_\d+_\d+\.npz", b)[1]; side = lid.split("_")[1]; tk = trk.get((side, station(z["cam"])))
    if tk is not None and tk.tracks:
        t = min(tk.tracks.values(), key=lambda t: float(np.linalg.norm(t.junction - z["junction"])))
        if t.piece is not None and np.linalg.norm(t.junction - z["junction"]) < 0.012: known[lid] = t.piece.copy()
    jobs.append((f, lid, known.get(lid)))
if files: pickle.dump(jobs, open(CACHE, "wb"))

T = {t["id"]: t for q in s.man["areas"] for k in q["sides"].values() for t in k}; stems = {}
for x in s.man["perception"]["healthy_leaves"]: stems.setdefault(x["plant"], []).append((x["node_z_world"], *x["stem_xy_world"]))
for t in T.values(): stems.setdefault(t["plant"], []).append((t["petiole_base_world"][2], *t["stem_xy_world"]))
stems = {k: np.array(sorted(v)) for k, v in stems.items()}
room = lambda c: min(1e3 * float(np.hypot(np.interp(c[2], v[:, 0], v[:, 1]) - c[0], np.interp(c[2], v[:, 0], v[:, 2]) - c[1])) for v in stems.values())


def place(t, c):
    """(distance to the ideal cut point mm, position on the stalk: 0 = stem surface, 1 = first side branch)."""
    cv = np.array(t["petiole_curve_world"]); cv = np.vstack([np.linspace(t["petiole_base_world"], cv[0], 8)[:-1], cv]) if np.linalg.norm(cv[0] - t["petiole_base_world"]) > 1e-3 else cv
    q = np.array([np.linspace(u, v, 20, endpoint=False) for u, v in zip(cv[:-1], cv[1:])]).reshape(-1, 3); ar = np.r_[0, np.cumsum(np.linalg.norm(np.diff(q, axis=0), axis=1))]; at = lambda p: ar[np.argmin(np.linalg.norm(q - p, axis=1))]
    e, b = at(np.array(t["stem_surface_world"])), at(np.array(t["first_branch_world"])); return 1e3 * float(np.linalg.norm(c - np.array(t["cut_point_world"]))), float((at(c) - e) / max(b - e, 1e-6))


out = []
for f, lid, piece in jobs[part::n]:
    z = np.load(f); t0 = num(f) / 1e3; W = s.state(t0) @ np.linalg.inv(z["cam"]); w = lambda p: (W @ np.r_[p, 1])[:3]; J = w(z["junction"]); e, leaf = min((float(np.linalg.norm(J - np.array(t["petiole_base_world"]))), k) for k, t in T.items()); leaf = leaf if e < 0.05 else "healthy"
    for k in range(a.draws):
        _, depth = s.picture(5)
        for m in a.methods.split(","):
            tr = C.Track(lid, lid.split("_")[1], z["cut"], z["junction"], z["dir"], z["stem_xy"], piece=piece); h = time.perf_counter(); c = C.CamConfig(stem_line_y=0.46, from_leaf=m == "new")
            if m == "leaf_only": r, why, note = C._cut_from_leaf(depth, s.intr, z["cam"], tr, cfg) if piece is not None else (None, "", "no piece")
            else: r, why, note = C.refine_cut_trace(depth, s.intr, z["cam"], tr, c)
            row = dict(run=os.path.basename(s.R[:-1]), t=round(t0), id=lid, leaf=leaf, draw=k, method=m, piece=piece is not None, ok=r is not None, why=why, note=note, s=round(time.perf_counter() - h, 2))
            if r is not None:
                cw = w(r["cut"]); row.update(by=r["method"], acted=bool(r["stem_seen"]), room_said=round(1e3 * r["clearance"], 1), room_true=round(room(cw), 1), branch_seen=r["branch_seen"])
                if leaf != "healthy": err, pos = place(T[leaf], cw); row.update(err=round(err, 1), pos=round(pos, 2), good=bool(err <= 8.0 and 0.0 <= pos <= 1.0))
            out.append(row)
    json.dump(out, open(a.out, "w"), indent=0)
print(a.run, "pictures", len(jobs[part::n]), "with a piece", sum(p is not None for _, _, p in jobs[part::n]))
