#!/usr/bin/env python3
"""Side-by-side video of one A5 run: left = the robot (render_run.py, fixed camera), right = the BT monitor (render_bt.py), both on the
simulation clock of the same run. Start = the BT's first event, end = "row complete" + 4 s (or the last event). Plain hstack, no effects.

  ~/venvs/mujoco4/bin/python tools/a5_sim/make_run_video.py <run_dir> --out run.mp4"""
import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


def window(run_dir):
    evs = [json.loads(l) for l in open(os.path.join(run_dir, "bt_events.jsonl")) if l.strip()]
    t0 = evs[0]["t_ros"]
    t1 = evs[-1]["t_ros"]
    for e in evs:                                    # HandBackToOperator(summary="row complete") SUCCESS
        if e.get("id") == "HandBackToOperator" and e.get("status") == "SUCCESS":
            t1 = e["t_ros"] + 4.0
    return t0, t1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default="run.mp4")
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--t0", type=float, default=None, help="override the start (sim time)")
    ap.add_argument("--t1", type=float, default=None, help="override the end (sim time)")
    a = ap.parse_args()
    t0, t1 = window(a.run_dir)
    t0 = a.t0 if a.t0 is not None else t0
    t1 = a.t1 if a.t1 is not None else t1
    work = os.path.splitext(a.out)[0]
    left, right = work + "_robot.mp4", work + "_bt.mp4"
    py = sys.executable
    print(f"window t {t0:.2f}..{t1:.2f} s ({t1 - t0:.1f} s)", flush=True)
    subprocess.run(["nice", "-n", "10", py, os.path.join(HERE, "render_run.py"), a.run_dir, "--t0", str(t0), "--t1", str(t1),
                    "--fps", str(a.fps), "--out", left], check=True)
    subprocess.run(["nice", "-n", "10", py, os.path.join(HERE, "render_bt.py"), a.run_dir, "--t0", str(t0), "--t1", str(t1),
                    "--fps", str(a.fps), "--out", right], check=True)
    subprocess.run(["ffmpeg", "-loglevel", "error", "-y", "-i", left, "-i", right, "-filter_complex", "[0:v][1:v]hstack=inputs=2[v]",
                    "-map", "[v]", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p", "-movflags", "+faststart",
                    a.out], check=True)
    print("wrote", a.out)


if __name__ == "__main__":
    main()
