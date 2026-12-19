#!/usr/bin/env python3
"""Pictures of greenhouses the cut-point method has never seen, without a mission (simulation): the model of scene seed N, the robot parked at one stop, wide and aimed scan
views, the sick leaves' visible leaflets marked from the truth (default: this is a test of the cut point, best.pt misses
many sick leaves of other seeds) or by best.pt (--marks model), the fused leaves, then up to --angles close-ups per leaf in the robot's own order. The plants stand still and no leaf is cut away, the arm is placed without
MoveIt's collision check and without control error: fewer effects than a mission. Truth (the manifest) goes into the file for the judge only. Depth is kept in 0.1 mm steps, as the real D405 gives it.
usage: new_plants_pictures.py <model dir> <stop 1-3> <out.pkl> [--angles 12]   (yolo venv, workspace sourced, NVIDIA EGL)
The model: generate_mjcf.py --track A --arm effort --shear effort --steering linkage --world tomato_aisle --scene real --scene-seed N --visual --tyre-grip --out <dir>/robot_mission.xml"""
import argparse, json, os, pickle, sys, time, zlib
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from close_up_bench import ARM, C, D405Noise, FIELD_2026_12_17, Intrinsics, MirrorModel, Replay, np      # noqa: E402
from greenhouse_a5_bringup.gateway_core import GatewayConfig, Planner                                     # noqa: E402
from greenhouse_perception.detector_core import Detection, LeafletDetector                                           # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("model"); ap.add_argument("stop", type=int); ap.add_argument("out"); ap.add_argument("--angles", type=int, default=12); ap.add_argument("--marks", choices=("truth", "model"), default="truth")
a = ap.parse_args(); M = os.path.join(os.path.expanduser(a.model), ""); cfg = C.CamConfig(stem_line_y=0.46); man = json.load(open(M + "robot_mission.aisle.json")); area = man["areas"][a.stop - 1]; t0 = time.time()


class Parked(Replay):
    def __init__(self):
        self.m = MirrorModel(M + "robot_mission.xml", size=(848, 480), zfar_m=12.0); self.intr = Intrinsics.from_fovy(848, 480); self.noise = D405Noise(man.get("scene_seed", 1) + a.stop, self.intr.fx, **FIELD_2026_12_17)
        self.kin, self.fk = C.make_camera_fk(open(M + "robot_mission.urdf").read()); self.ct = C.camera_in_tool(self.kin, self.fk); p = area["stop_pose"]; self.m.set_base_pose(p["x"], p["y"], p["yaw"])
        self.m.data.qpos[self.m._free["base_link"] + 2] = self.kin.bf_bl[2]

    def look(self, q, frames):
        self.m.set_joints(ARM, q); self.m.update(); R, p = self.m.camera_pose(); T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p; return (T, *self.picture(frames))


s = Parked(); s.m.update(); bp = s.m.body_world("base_link", [0, 0, 0]); bR = np.stack([s.m.body_world("base_link", e) for e in np.eye(3)], 1) - bp[:, None]; yaw = float(np.arctan2(bR[1, 0], bR[0, 0]))
base = dict(p=bp, quat=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)])); det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt"), threads=1, device=0) if a.marks == "model" else None; gc = GatewayConfig(); planner = Planner(s.kin, gc)
rng = np.random.default_rng(a.stop)


def marks(cam, d):
    """One mark per leaflet base of a sick leaf that this picture really shows (depth within 1 cm), 4 px beside it as a keypoint of best.pt would be."""
    out = []
    for t in (t for k in area["sides"].values() for t in k):
        for l in t["leaflets"]:
            q = (np.array(l["base_design_world"]) - cam[:3, 3]) @ cam[:3, :3]
            if l["kind"] != "main" or q[2] < 0.07: continue
            u, v = np.array([s.intr.fx * q[0] / q[2] + s.intr.cx, s.intr.fy * q[1] / q[2] + s.intr.cy]) + rng.normal(0, 3, 2); r = 0.012 * s.intr.fx / q[2]
            if r < u < 847 - r and r < v < 479 - r and abs(d[int(v), int(u)] - q[2]) < 0.01: out.append(Detection(0, "Early Blight", 0.9, (u - r, v - r, u + r, v + r), (u, v)))
    return out


tk = C.LeafTracker(cfg, a.stop); seen = C.Seen(); n_scan = 0; dy = 0.0
for side in ("left", "right"):
    clouds, mem = [], C.ScanMemory()
    for v in C.wide_views(s.kin, s.fk, side, cfg):
        T, _, d = s.look(v["q"], 1); clouds.append(C.cloud_from_depth(d, s.intr, T, 2, 0.6)); seen.add(C.cloud_from_depth(d, s.intr, T, 2, 0.5))
    stems, shift = C.find_row_stems(np.vstack(clouds), side, cfg, dy=dy, with_line=True); dy = dy if shift is None else shift; c2 = C.CamConfig(**{**cfg.__dict__, "scan_lifts": tuple(gc.levels()[::-1])})
    guess = C.expected_stems(stems, float(bp[0]), side, cfg, dy=dy); views = C.stem_views(s.kin, s.fk, stems, base, side, c2); guess = C.missing_plants(guess, stems, float(bp[0]), cfg) if views else guess
    views = C.drop_repeated(views + (C.stem_views(s.kin, s.fk, guess, base, side, c2) if guess else []))

    def scan(q):
        T, rgb, d = s.look(q, 1); seen.add(C.cloud_from_depth(d, s.intr, T, 2, 0.5)); c, _ = C.analyse_scan_follow(det.detect(rgb) if det else marks(T, d), d, s.intr, T, cfg, np.array(stems).reshape(-1, 2), mem); tk.add(side, c)
    for v in views: scan(v["q"]); n_scan += 1
    for tr in [t for t in tk.tracks.values() if t.side == side and t.centre is not None and len(t.views) == cfg.confirm_views - 1]:
        for v in C.leaf_views(s.fk, tr, base, cfg): scan(v["q"]); n_scan += 1
T = {t["id"]: dict(t, side=k) for k, q in area["sides"].items() for t in q}; stems_true = {}
for x in man["perception"]["healthy_leaves"]: stems_true.setdefault(x["plant"], []).append((x["node_z_world"], *x["stem_xy_world"]))
for t in (t for q in man["areas"] for k in q["sides"].values() for t in k): stems_true.setdefault(t["plant"], []).append((t["petiole_base_world"][2], *t["stem_xy_world"]))
stems_true = {k: np.array(sorted(v)) for k, v in stems_true.items()}; out = []
print(f"stop {a.stop}: {n_scan} scan views, {len(tk.tracks)} leaves, {time.time() - t0:.0f} s", flush=True)


def true_visible(t, cam):
    """Share of the true stalk between the stem surface and the first side branch that this picture shows (noise-free depth, 5 mm)."""
    c, e, b = np.array(t["petiole_curve_world"]), np.array(t["stem_surface_world"]), np.array(t["first_branch_world"]); P = np.linspace(e, b, 9)[1:-1]; P = np.array([c[np.argmin(np.linalg.norm(c - p, axis=1))] if np.min(np.linalg.norm(c - p, axis=1)) < 0.004 else p for p in P])
    d, q = s.m.render_depth(), (P - cam[:3, 3]) @ cam[:3, :3]; u, v = s.intr.fx * q[:, 0] / q[:, 2] + s.intr.cx, s.intr.fy * q[:, 1] / q[:, 2] + s.intr.cy; ok = (q[:, 2] > 0.05) & (u >= 0) & (u < 847) & (v >= 0) & (v < 479)
    return float(np.mean([o and abs(d[int(round(y)), int(round(x))] - z) < 0.005 for o, x, y, z in zip(ok, u, v, q[:, 2])]))


for lf in tk.leaves(cfg):
    tr = tk.tracks[lf.id]; pl, why = planner.plan(lf, base); e, leaf = min((float(np.linalg.norm(tr.junction - np.array(t["petiole_base_world"]))), k) for k, t in T.items()); leaf = leaf if e < 0.05 else "healthy"
    L = dict(id=lf.id, leaf=leaf, planned=pl is not None, why=why, track=tr, pictures=[]); used = []; Sn = C.Seen(); Sn.__dict__.update({k: (v.copy() if hasattr(v, "copy") else v) for k, v in seen.__dict__.items()})
    while pl is not None and len(L["pictures"]) < a.angles:
        V = C.close_up_views(s.kin, s.fk, tr, base["p"], bR, Sn, cfg, used=used, q_near=pl.q_pre); V = [v for lo, hi in ((cfg.look_min_free, 1.01), (0.15, cfg.look_min_free), (0.0, 0.15)) for v in V if lo <= v["visible"] < hi]
        if not V: break
        v = V[0]; used.append(v["q"]); cam, _, d = s.look(v["q"], 5); Sn.add(C.cloud_from_depth(d, s.intr, cam, 2, 0.5))
        L["pictures"].append(dict(q=v["q"], cam=cam, depth=zlib.compress(np.round(1e4 * np.nan_to_num(d)).astype(np.uint16).tobytes(), 3), shown=true_visible(T[leaf], cam) if leaf != "healthy" else None, forecast=v["visible"]))
    out.append(L); print(f"  {lf.id} = {leaf}, {len(L['pictures'])} angles" + (f", {sum(p['shown'] >= 0.8 for p in L['pictures'])} show the cut place" if leaf != "healthy" else "") + (f", no plan: {why}" if pl is None else ""), f"{time.time() - t0:.0f} s", flush=True)
pickle.dump(dict(model=a.model, stop=a.stop, base=base, intr=s.intr, T=T, stems=stems_true, leaves=out, seed=man.get("scene_seed")), open(a.out, "wb"))
