#!/usr/bin/env python3
"""How often best.pt finds each sick leaf of a generated scene, by camera distance (simulation only).
A sick leaf counts as found when a box of a disease class (confidence >= conf) contains at least one of its leaflet bases, projected.
Views: aimed at the middle of the leaf's leaflets from the aisle side, 3 angles per distance; colour with the fitted D405 colour model.
usage: ~/venvs/yolo/bin/python detect_vs_distance.py <robot_mission.xml> <out.json> [conf=0.25]"""
import json, os, sys
import numpy as np
WS = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."); sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception")); sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from scene_check import View                                              # noqa: E402
from greenhouse_perception.d405_noise import D405Noise, FIELD_2026_12_17  # noqa: E402
from ultralytics import YOLO                                              # noqa: E402

xml, out = sys.argv[1:3]; conf = float(sys.argv[3]) if len(sys.argv) > 3 else 0.25
V = View(xml); man = json.load(open(os.path.splitext(xml)[0] + ".aisle.json")); M = YOLO(os.path.expanduser("~/Assem6_urdf/models/best.pt")); N = D405Noise(5, V.intr.fx, **FIELD_2026_12_17)
T = [t for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]]; res = {}
for dist in (0.20, 0.28, 0.36, 0.45):
    found = []
    for t in T:
        B = np.array([l["base_design_world"] for l in t["leaflets"]]); c = B.mean(0); sg = -90 if t["side"] == "left" else 90; hit = False
        for el, az in ((15, 0), (30, -25), (30, 25)):
            rgb, D, R, p = V.look(c, dist, el, sg + az); r = M.predict(N.colour(rgb)[..., ::-1].copy(), conf=conf, verbose=False)[0]; u, v, z = V.intr.project((B - p) @ R)
            for (x0, y0, x1, y1), k in zip(r.boxes.xyxy.cpu().numpy(), r.boxes.cls.cpu().numpy()):
                if M.names[int(k)] != "Healthy" and np.any((u >= x0) & (u <= x1) & (v >= y0) & (v <= y1) & (z > 0)): hit = True
        found.append(hit)
    res[f"{dist:.2f} m"] = dict(found=int(sum(found)), of=len(found), leaves=[t["id"] for t, f in zip(T, found) if f])
res.update(generator="tools/perception_eval/detect_vs_distance.py", confidence=conf, scene=man.get("scene"), seed=man.get("scene_seed")); json.dump(res, open(out, "w"), indent=1); print(json.dumps({k: (v["found"], v["of"]) for k, v in res.items() if k.endswith("m")}))
