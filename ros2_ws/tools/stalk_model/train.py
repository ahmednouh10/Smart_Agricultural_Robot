#!/usr/bin/env python3
"""Train the stalk finder. usage (GPU): ~/venvs/yolo/bin/python train.py <data.yaml> <run name> [epochs] [start weights]. Output: ~/datasets/stalk_pose/runs/<run name>"""
import os, sys
from ultralytics import YOLO

if __name__ == "__main__":
    data, name = sys.argv[1:3]; epochs = int(sys.argv[3]) if len(sys.argv) > 3 else 150; w = sys.argv[4] if len(sys.argv) > 4 else "yolo26s-pose.pt"; rot = float(sys.argv[5]) if len(sys.argv) > 5 else 10.0; root = os.path.expanduser("~/datasets/stalk_pose")
    os.chdir(root)
    YOLO(w).train(data=data, epochs=epochs, patience=40, imgsz=960, batch=4, workers=4, device=0, degrees=rot, flipud=0.5 if rot > 90 else 0.0, seed=0, project=os.path.join(root, "runs"), name=name, exist_ok=False)
    open(os.path.join(root, "runs", name, "DONE"), "w").write("ok\n")
