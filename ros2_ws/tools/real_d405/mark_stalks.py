#!/usr/bin/env python3
"""Mark stalks on frames of a real D405 recording (exam of the stalk model, rules T5/T6 in sim_results/stalk_model/RULES.md).
For every stalk you can see well, click 3 points in this order:
  1  JOINT:  middle of the main stem where the stalk starts
  2  EDGE:   where the stalk leaves the surface of the main stem
  3  BRANCH: where the FIRST side branch leaves the stalk
Keys:  n = next frame (saves)   u = undo last click   s = skip this frame   q = save and quit
usage: python3 mark_stalks.py <recording.db3> <out.json> [every_n_frames=60]"""
import json, os, sys
import numpy as np, cv2
from rs_db3 import image, open_db, rows

NAMES, COL = ("JOINT", "EDGE", "BRANCH"), ((0, 255, 255), (255, 0, 0), (0, 0, 255))
rec, out = sys.argv[1], sys.argv[2]; step = int(sys.argv[3]) if len(sys.argv) > 3 else 60
C = rows(open_db(rec), "/device_0/sensor_0/Color_0/image/data"); done = json.load(open(out)) if os.path.exists(out) else {}
frames = [k for k in range(30, len(C), step) if str(k) not in done]; S = 1.6
for k in frames:
    base = np.ascontiguousarray(image(C[k][1])["img"][..., ::-1]); pts = []
    def draw():
        im = cv2.resize(base, None, fx=S, fy=S)
        for i, p in enumerate(pts):
            c = (int(p[0] * S), int(p[1] * S)); cv2.circle(im, c, 6, COL[i % 3], -1); cv2.putText(im, f"{i // 3 + 1}{NAMES[i % 3][0]}", (c[0] + 8, c[1] - 6), 0, 0.6, COL[i % 3], 2)
            if i % 3: q = pts[i - 1]; cv2.line(im, (int(q[0] * S), int(q[1] * S)), c, (255, 255, 255), 1)
        cv2.rectangle(im, (0, 0), (im.shape[1], 30), (0, 0, 0), -1)
        cv2.putText(im, f"frame {k}   stalk {len(pts) // 3 + 1}: click {NAMES[len(pts) % 3]}    n=next  u=undo  s=skip  q=quit", (8, 21), 0, 0.6, (255, 255, 255), 1); cv2.imshow("mark stalks", im)
    cv2.namedWindow("mark stalks"); cv2.setMouseCallback("mark stalks", lambda e, x, y, *_: (pts.append((x / S, y / S)), draw()) if e == cv2.EVENT_LBUTTONDOWN else None); draw()
    while True:
        key = cv2.waitKey(50) & 0xFF
        if key == ord("u") and pts: pts.pop(); draw()
        elif key in (ord("n"), ord("s"), ord("q")): break
    if key != ord("s"): done[str(k)] = [dict(joint=pts[i], edge=pts[i + 1], branch=pts[i + 2]) for i in range(0, len(pts) - 2, 3)]
    json.dump(done, open(out, "w"), indent=1)
    if key == ord("q"): break
cv2.destroyAllWindows(); print(out, sum(len(v) for v in done.values()), "stalks on", len(done), "frames")
