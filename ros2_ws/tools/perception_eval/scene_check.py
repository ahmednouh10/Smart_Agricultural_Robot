#!/usr/bin/env python3
"""RULES a5_camera_real S5 and S6: how bent and how hidden the target stalks of a generated scene are, and a picture of what the wrist camera sees.

usage: ~/venvs/yolo/bin/python tools/perception_eval/scene_check.py <robot_mission.xml> [--noise-seed N] [--json out.json] [--figure out.png --target a1_L2]
S6: 45 camera positions 24 cm in front of the cut point (aisle side, -10..50 degrees from above, +-40 degrees sideways). Share of the stalk between 2 and 6 cm
from the joint whose surface is the first thing the camera sees. Best position counts. Not checked: whether the arm can bring the camera there."""
import argparse, json, math, os, sys
import numpy as np

WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."); sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception"))
from greenhouse_perception.mirror import MirrorModel, mujoco                 # noqa: E402
from greenhouse_perception.camera_model import Intrinsics                    # noqa: E402


class View:
    def __init__(self, xml, size=None):
        self.M = MirrorModel(xml, zfar_m=12.0, **({'size': size} if size else {})); self.m, self.d = self.M.model, self.M.data; self.M.set_base_pose(-3.0, 0, 0); self.M.update()      # robot out of the way
        self.intr = Intrinsics.from_fovy(*self.M.size, fovy_deg=float(self.m.cam_fovy[self.M.cam_id])); self.r = self.M.renderer

    def look(self, at, dist, el, az):
        """Camera at `dist` from `at`, el degrees above, az = direction from the point to the camera (world, degrees). Returns colour, depth, T."""
        e, a = math.radians(el), math.radians(az); f = -np.array([math.cos(e) * math.cos(a), math.cos(e) * math.sin(a), math.sin(e)]); x = np.cross(f, [0, 0, 1.0]); x /= np.linalg.norm(x); y = np.cross(f, x)
        R, t = np.stack([x, y, f], 1), at - dist * f; c = self.M.cam_id; self.d.cam_xpos[c] = t; self.d.cam_xmat[c] = (R @ np.diag([1.0, -1, -1])).ravel()
        return self.M.render_color(), self.M.render_depth(), R, t


def visible_share(depth, R, t, intr, curve, radius):
    u, v, z = intr.project((curve - t) @ R); ui, vi = np.rint(u).astype(int), np.rint(v).astype(int); ok = (z > 0) & intr.fills_image(u, v, 1); s = np.zeros(len(z), bool)
    s[ok] = depth[vi[ok], ui[ok]] > z[ok] - 2.2 * radius - 0.003; return float(s.mean())


def curve_of(t):
    if "petiole_curve_world" in t: return np.array(t["petiole_curve_world"])
    return np.array(t["petiole_base_world"]) + np.arange(0, 0.1201, 0.005)[:, None] * np.array(t["petiole_dir_world"])


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("xml"); ap.add_argument("--noise-seed", type=int, default=1); ap.add_argument("--json"); ap.add_argument("--figure"); ap.add_argument("--target", default="a1_L2"); ap.add_argument("--clean")
    a = ap.parse_args(); V = View(a.xml); man = json.load(open(os.path.splitext(a.xml)[0] + ".aisle.json")); T = {t["id"]: t for ar in man["areas"] for s in ("left", "right") for t in ar["sides"][s]}
    res, best = {}, {}
    for k, t in T.items():
        C = curve_of(t); part = np.array([[np.interp(s, np.arange(len(C)) * 0.005, C[:, i]) for i in range(3)] for s in np.arange(0.02, 0.0601, 0.002)]); sg = -90 if t["side"] == "left" else 90; B = (-1, None)
        for el in (-10, 5, 20, 35, 50):
            for az in np.arange(-40, 41, 10):
                _, D, R, p = V.look(C[9], 0.24, el, sg + az); v = visible_share(D, R, p, V.intr, part, t["petiole_radius"])
                if v > B[0]: B = (v, (el, float(sg + az)))
        best[k] = B[1]; d = np.diff(C, axis=0); u = lambda w: w / np.linalg.norm(w)
        res[k] = dict(bend_deg=round(math.degrees(math.acos(float(np.clip(u(C[3] - C[0]) @ u(C[20] - C[17]), -1, 1)))), 1), visible_best_view=round(B[0], 2), leaves_in_front=t.get("leaves_in_front"), radius_mm=round(1e3 * t["petiole_radius"], 2))
    bend = float(np.median([r["bend_deg"] for r in res.values()])); vis = [r["visible_best_view"] for r in res.values()]
    out = dict(scene=man.get("scene", "clean"), seed=man.get("scene_seed"), generator="tools/perception_eval/scene_check.py", targets=res,
               S5=dict(median_bend_deg=round(bend, 1), verdict="PASS" if bend >= 13.7 else "FAIL"), S6=dict(median_visible=round(float(np.median(vis)), 2), lowest_visible=min(vis), fully_visible=sum(v >= 0.95 for v in vis), below_half=sum(v < 0.5 for v in vis)))
    print(json.dumps(out, indent=1))
    if a.json: json.dump(out, open(a.json, "w"), indent=1)
    if a.figure:
        import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
        from greenhouse_perception.d405_noise import D405Noise
        rows = [(V, T, "Realistic scene", D405Noise(a.noise_seed, V.intr.fx), best)]
        if a.clean:
            Vc = View(a.clean); mc = json.load(open(os.path.splitext(a.clean)[0] + ".aisle.json")); rows.insert(0, (Vc, {t["id"]: t for ar in mc["areas"] for s in ("left", "right") for t in ar["sides"][s]}, "Old clean scene", None, best))
        fig, ax = plt.subplots(len(rows), 2, figsize=(12.8, 3.85 * len(rows)), squeeze=False)
        for i, (W, TT, name, N, b) in enumerate(rows):
            el, az = b[a.target]; rgb, D, _, _ = W.look(curve_of(TT[a.target])[9], 0.27, el, az)
            if N is not None: D, rgb = N.depth(D, rgb), N.colour(rgb)
            D = np.where((D < 0.07) | (D > 0.5), np.nan, D); ax[i, 0].imshow(rgb); ax[i, 0].set_title(f"{name}: colour", loc="left", fontsize=13, weight="bold"); cm = plt.cm.viridis_r.copy(); cm.set_bad("black")
            h = ax[i, 1].imshow(100 * D, cmap=cm, vmin=12, vmax=50); ax[i, 1].set_title(f"{name}: distance (black = no measurement)", loc="left", fontsize=13, weight="bold"); plt.colorbar(h, ax=ax[i, 1], label="cm", fraction=0.026, pad=0.01)
            for q in ax[i]: q.axis("off")
        plt.tight_layout(); plt.savefig(a.figure, dpi=110)


if __name__ == "__main__":
    main()
