#!/usr/bin/env python3
"""Automatically labelled pictures of the realistic scene for the stalk model, cut rule of 2026-12-17.
Keypoints per leaf stalk (YOLO pose, 5 points): Mtop, JP, Mdown (main stem 2 cm above / at / below the joint), edge (stalk at the stem surface), FB (first side branch).
The first four match the Tomato Greenhouse Dataset (their 'Pd' is not used); FB is new. Visibility: 2 = the camera sees the point (depth test, 6 mm), 1 = hidden, 0 = outside.
Views: 0.10-0.30 m from a leaf joint, aisle side, random angles; colour with the fitted D405 colour model, 848 x 480 like the real recordings.
usage: ~/venvs/yolo/bin/python sim_labels.py <robot_mission.xml> <out dir> <split> <n views> <seed> [dmin dmax]"""
import json, math, os, sys
import numpy as np, cv2
WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."); sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception")); sys.path.insert(0, os.path.join(WS, "tools", "perception_eval"))
from scene_check import View                                              # noqa: E402
from greenhouse_perception.d405_noise import D405Noise, FIELD_2026_12_17  # noqa: E402


def stem_points(stems, joint):
    """Main-stem points 2 cm above and below the joint along the nearest stem centre line."""
    best = min(stems, key=lambda s: np.min(np.linalg.norm(np.array(s["curve_world"]) - joint, axis=1))); C = np.array(best["curve_world"]); i = int(np.argmin(np.linalg.norm(C - joint, axis=1)))
    t = C[min(i + 1, len(C) - 1)] - C[max(i - 1, 0)]; t /= max(np.linalg.norm(t), 1e-9); t = t if t[2] > 0 else -t; return joint + 0.02 * t, joint - 0.02 * t


def main():
    xml, out, split, n, seed = sys.argv[1], sys.argv[2], sys.argv[3], int(sys.argv[4]), int(sys.argv[5])
    dmin, dmax = (float(sys.argv[6]), float(sys.argv[7])) if len(sys.argv) > 7 else (0.10, 0.30)          # camera distance from the joint, m
    V = View(xml, (848, 480)); man = json.load(open(os.path.splitext(xml)[0] + ".aisle.json")); P = man["plants"]; rng = np.random.default_rng(seed); N = D405Noise(seed, V.intr.fx, **FIELD_2026_12_17)
    S = [s for s in P["stalks"] if "first_branch_world" in s]
    for ar in man["areas"]:
        for sd in ("left", "right"):
            for t in ar["sides"][sd]:
                S.append(dict(role="target", joint_world=t["petiole_curve_world"][0], edge_world=t["stem_surface_world"], first_branch_world=t["first_branch_world"]))
    for d in ("images", "labels"): os.makedirs(os.path.join(out, d, split), exist_ok=True)
    stats = dict(views=0, stalks=0, fb_visible=0)
    for i in range(n):
        s0 = S[int(rng.integers(len(S)))]; j0 = np.array(s0["joint_world"]); sg = -1 if j0[1] > 0 else 1                 # look from the aisle side
        at = j0 + rng.normal(0, 0.015, 3); rgb, D, R, tc = V.look(at, rng.uniform(dmin, dmax), rng.uniform(-35, 45), math.degrees(math.atan2(sg, 0)) + rng.uniform(-50, 50))
        rgb = N.colour(rgb); lines = []
        for s in S:
            pts = [*stem_points(P["stems"], np.array(s["joint_world"])), np.array(s["joint_world"]), np.array(s["edge_world"]), np.array(s["first_branch_world"])]
            pts = [pts[0], pts[2], pts[1], pts[3], pts[4]]; kp = []
            for p in pts:
                u, v, z = V.intr.project((p - tc) @ R)
                if not (z > 0.05 and 0 <= u < 848 and 0 <= v < 480): kp.append((0.0, 0.0, 0)); continue
                vis = 2 if D[int(v), int(u)] > z - 0.006 else 1; kp.append((u / 848, v / 480, vis))
            if kp[3][2] == 0 or kp[4][2] == 0 or (kp[3][2] != 2 and kp[4][2] != 2): continue              # the stalk part we cut must be in view and partly seen
            xy = np.array([(a * 848, b * 480) for a, b, c in kp if c > 0]); x0, y0 = np.maximum(xy.min(0) - 12, 0); x1, y1 = np.minimum(xy.max(0) + 12, [847, 479])
            if (x1 - x0) * (y1 - y0) < 300: continue
            lines.append(" ".join(["0", f"{(x0 + x1) / 1696:.5f}", f"{(y0 + y1) / 960:.5f}", f"{(x1 - x0) / 848:.5f}", f"{(y1 - y0) / 480:.5f}"] + [f"{a:.5f} {b:.5f} {c}" for a, b, c in kp]))
            stats["stalks"] += 1; stats["fb_visible"] += kp[4][2] == 2
        name = f"sim_s{man.get('scene_seed')}_{seed}_{i:05d}"; cv2.imwrite(os.path.join(out, "images", split, name + ".jpg"), rgb[..., ::-1], [cv2.IMWRITE_JPEG_QUALITY, 92])
        open(os.path.join(out, "labels", split, name + ".txt"), "w").write("\n".join(lines)); stats["views"] += 1
    print(json.dumps(stats))


if __name__ == "__main__": main()
