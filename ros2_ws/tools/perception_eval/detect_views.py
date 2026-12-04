#!/usr/bin/env python3
"""Phase 3, step 2 (YOLO only, never together with rendering): best.pt (CPU, 2 torch threads, conf 0.25) on every frame of render_views.py.

  nice -n 19 ~/venvs/yolo/bin/python tools/perception_eval/detect_views.py FRAMES_DIR
Writes <frame>.det.json (class, score, box, keypoint, seconds). Waits for the CPU to be <= 65 C before every frame; skips frames done."""
import glob, json, os, sys, time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src", "greenhouse_perception"))
from greenhouse_perception.detector_core import LeafletDetector
from greenhouse_perception.thermal import cpu_temp_c


def cool(limit=65.0):
    while True:
        t = cpu_temp_c()
        if t is not None and t <= limit: return t
        time.sleep(3)


def main(d):
    det = LeafletDetector(os.path.expanduser("~/Assem6_urdf/models/best.pt"), conf=0.25, imgsz=640, threads=2)
    for f in sorted(glob.glob(f"{d}/*.npz")):
        o = f[:-4] + ".det.json"
        if os.path.exists(o): continue
        cool(); rgb = np.load(f)["rgb"]; t0 = time.perf_counter(); ds = det.detect(rgb); dt = time.perf_counter() - t0
        json.dump(dict(frame=os.path.basename(f), infer_s=dt, cpu_temp_c=cpu_temp_c(), detections=[dict(cls=x.cls_name, score=x.score, box=list(x.box), kpt=list(x.kpt)) for x in ds]), open(o, "w"))
        print(os.path.basename(f), len(ds), "dets", f"{dt:.2f}s")


if __name__ == "__main__":
    main(sys.argv[1])
