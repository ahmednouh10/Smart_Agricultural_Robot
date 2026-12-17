#!/usr/bin/env python3
"""Clutter numbers (greenhouse_perception.clutter_metrics) of the real recordings, every 10th frame, at 848 x 480. usage: python3 clutter_real.py <out.json> <rec.db3>..."""
import json, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception")); from greenhouse_perception.clutter_metrics import metrics
from rs_db3 import image, open_db, rows
out = {}; allm = []
for p in sys.argv[2:]:
    D = rows(open_db(p), "/device_0/sensor_0/Depth_0/image/data"); M = [metrics(image(D[k][1])["img"].astype(np.float32) * 1e-4) for k in range(0, len(D), 10)]; allm += M
    out[os.path.basename(p)] = {k: [round(float(v), 3) for v in np.percentile([m[k] for m in M], [25, 50, 75])] for k in M[0]}
out["all"] = {k: [round(float(v), 3) for v in np.percentile([m[k] for m in allm], [25, 50, 75])] for k in allm[0]}; out["note"] = "25th, 50th, 75th percentile per frame"
json.dump(out, open(sys.argv[1], "w"), indent=1); print(json.dumps(out))
