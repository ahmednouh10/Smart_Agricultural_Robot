#!/usr/bin/env python3
"""Clutter numbers of a generated scene as the wrist camera would see it close up, comparable with tools/real_d405/clutter_real.py.
Views: camera 0.10-0.20 m from a target leaf's joint area, from the aisle side, random angles (seeded). Depth with the D405 imperfections (d405_noise).
usage: ~/venvs/yolo/bin/python clutter_sim.py <robot_mission.xml> <out.json> [--views 40] [--picture out.jpg]"""
import argparse, json, math, os, sys
import numpy as np
WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."); sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene_check import View, curve_of                                     # noqa: E402
from greenhouse_perception.clutter_metrics import metrics                 # noqa: E402
from greenhouse_perception.d405_noise import D405Noise                    # noqa: E402

ap = argparse.ArgumentParser(); ap.add_argument("xml"); ap.add_argument("out"); ap.add_argument("--views", type=int, default=40); ap.add_argument("--picture"); ap.add_argument("--far", type=float, nargs=3, default=None, help="far-depth fade: start m, end m, share kept"); ap.add_argument("--old-noise", action="store_true"); ap.add_argument("--patch", type=float, default=0.02); ap.add_argument("--edge-hole", type=float, default=0.0); ap.add_argument("--real-size", action="store_true", help="render at the real D405 size 848 x 480"); ap.add_argument("--no-noise", action="store_true"); a = ap.parse_args()
V = View(a.xml, (848, 480) if a.real_size else None); man = json.load(open(os.path.splitext(a.xml)[0] + ".aisle.json")); T = [t for ar in man["areas"] for s in ("left", "right") for t in ar["sides"][s]]
rng = np.random.default_rng(7); N = D405Noise(7, V.intr.fx) if a.old_noise else D405Noise(7, V.intr.fx, disp_px=0.045, disp_exp=-0.6, patch_share=a.patch, edge_hole=a.edge_hole, far=tuple(a.far) if a.far else None); scale = V.intr.width * V.intr.height / (848 * 480); M, shots = [], []
for i in range(a.views):
    t = T[i % len(T)]; C = curve_of(t); at = C[int(rng.integers(0, 8))] + rng.normal(0, 0.03, 3); sg = -90 if t["side"] == "left" else 90
    rgb, D, _, _ = V.look(at, rng.uniform(0.10, 0.20), rng.uniform(-30, 40), sg + rng.uniform(-45, 45)); D = D if a.no_noise else N.depth(D, rgb); rgb = rgb if a.no_noise else N.colour(rgb)
    M.append(metrics(D, min_px=int(300 * scale)))
    if a.picture and len(shots) < 6: shots.append((rgb, D))
res = {k: [round(float(v), 3) for v in np.percentile([m[k] for m in M], [25, 50, 75])] for k in M[0]}; res.update(noise="old (0.08 px)" if a.old_noise else f"real-fitted (0.045 px, exponent -0.6), far fade {a.far}, random holes {a.patch}, edge holes {a.edge_hole}", note="25th, 50th, 75th percentile per view", views=a.views, scene=man.get("scene"), seed=man.get("scene_seed"))
json.dump(res, open(a.out, "w"), indent=1); print(json.dumps(res))
if a.picture:
    import cv2
    rows = []
    for rgb, D in shots:
        zc = np.clip((D - 0.06) / 0.24, 0, 1); dv = cv2.applyColorMap((255 * (1 - zc)).astype(np.uint8), cv2.COLORMAP_TURBO); dv[D == 0] = 0; rows.append(np.hstack([rgb[..., ::-1], dv]))
    cv2.imwrite(a.picture, np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 82])
