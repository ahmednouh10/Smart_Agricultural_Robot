#!/usr/bin/env python3
"""Render the robot half of a run video from the run's own MuJoCo state record (no screen capture, no re-simulation).

The leaf_cut recorder writes [time, qpos(nq), eq_active(neq)] at 100 Hz (leaf_cut.header.json). Each video frame takes the latest record row
at or before its time, sets qpos and eq_active, runs mj_kinematics and renders through ONE fixed camera that tracks the robot base
(mjCAMERA_TRACKING: constant azimuth / elevation / distance relative to the base, so the viewing angle never changes).

  ~/venvs/mujoco4/bin/python tools/a5_sim/render_run.py <run_dir> --t0 70 --t1 600 --out frames_dir [--still t]
Rendering: NVIDIA EGL only (laptop rule). Output: PNG frames frame_%06d.png at --fps."""
import argparse
import json
import os
import re

os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
import mujoco  # noqa: E402
import numpy as np  # noqa: E402

# the one camera of the video (chosen from candidate stills; see --candidates)
CANDS = [(0, -35, 1.8), (180, -35, 1.8), (0, -40, 1.8), (180, -40, 1.8)]
CAM = dict(azimuth=180.0, elevation=-35.0, distance=1.8, lookat_offset=(0.0, 0.0, 0.45))   # front of the robot, above the aisle


def load_model(run_dir):
    h = json.load(open(os.path.join(run_dir, "leaf_cut.header.json")))
    xml = open(h["mjcf_source"]).read()
    # the cut-detection engine plugin is not needed to draw recorded states (leaves are placed by their recorded free-joint qpos)
    xml = re.sub(r"<extension>.*?</extension>", "", xml, flags=re.S)
    xml = re.sub(r"<plugin [^>]*?/>", "", xml)
    xml = re.sub(r"<plugin [^>]*?>.*?</plugin>", "", xml, flags=re.S)
    cwd = os.getcwd()
    os.chdir(os.path.dirname(h["mjcf_source"]))          # relative mesh / texture paths
    try:
        m = mujoco.MjModel.from_xml_string(xml)
    finally:
        os.chdir(cwd)
    rows = np.fromfile(os.path.join(run_dir, "leaf_cut.bin"), dtype="<f8")
    rows = rows[: len(rows) // h["row_len"] * h["row_len"]].reshape(-1, h["row_len"])
    assert m.nq == h["nq"] and m.neq == h["neq"], "model and record do not match"
    return m, h, rows


def base_body(m):
    for name in ("base_footprint", "base_link", "chassis"):
        i = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, name)
        if i >= 0:
            return i
    return 1


def set_state(m, d, h, row):
    d.qpos[:] = row[1:1 + h["nq"]]
    d.eq_active[:] = row[1 + h["nq"]:1 + h["nq"] + h["neq"]] > 0.5
    mujoco.mj_kinematics(m, d)


def camera(cam):
    """FREE camera with a fixed azimuth / elevation / distance; its look-at point is moved with the robot base every frame
    (same as a tracking camera, but explicit: mjCAMERA_TRACKING needs subtree_com, which mj_kinematics does not compute)."""
    c = mujoco.MjvCamera()
    c.type = mujoco.mjtCamera.mjCAMERA_FREE
    c.azimuth, c.elevation, c.distance = cam["azimuth"], cam["elevation"], cam["distance"]
    return c


def render_frames(m, h, rows, t0, t1, fps, out, w, hgt, cam):
    d = mujoco.MjData(m)
    m.vis.global_.offwidth, m.vis.global_.offheight = max(m.vis.global_.offwidth, w), max(m.vis.global_.offheight, hgt)
    # brighter headlight for video (render-only: no effect on the recorded motion)
    m.vis.headlight.ambient[:] = [0.45, 0.45, 0.45]
    m.vis.headlight.diffuse[:] = [0.75, 0.75, 0.75]
    r = mujoco.Renderer(m, height=hgt, width=w)
    c = camera(cam)
    b = base_body(m)
    off = np.array(cam.get("lookat_offset", (0.0, 0.0, 0.45)))
    mp4 = out.endswith(".mp4")
    if mp4:
        from video_io import Mp4Writer
        wr = Mp4Writer(out, w, hgt, fps)
    else:
        os.makedirs(out, exist_ok=True)
        from PIL import Image
    ts = rows[:, 0]
    n = int(round((t1 - t0) * fps))
    for k in range(n + 1):
        t = t0 + k / fps
        i = max(0, int(np.searchsorted(ts, t, side="right")) - 1)
        set_state(m, d, h, rows[i])
        c.lookat[:] = d.xpos[b] + off          # follows the base; the viewing angle itself never changes
        r.update_scene(d, camera=c)
        if mp4:
            wr.write(r.render())
        else:
            Image.fromarray(r.render()).save(os.path.join(out, "frame_%06d.png" % k))
    if mp4:
        wr.close()
    return n + 1


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--out", default="frames_robot")
    ap.add_argument("--candidates", default="", help="t: write candidate stills (several angles) at sim time t")
    a = ap.parse_args()
    m, h, rows = load_model(a.run_dir)
    if a.candidates:
        t = float(a.candidates)
        os.makedirs(a.out, exist_ok=True)
        for az, el, dist in CANDS:
            n = render_frames(m, h, rows, t, t, 1.0, os.path.join(a.out, f"cand_az{az}_el{el}_d{dist}"), a.width, a.height,
                              dict(azimuth=az, elevation=el, distance=dist, lookat_offset=(0.0, 0.0, 0.45)))
        print("candidates written to", a.out)
        return
    t0 = a.t0 if a.t0 is not None else float(rows[0, 0])
    t1 = a.t1 if a.t1 is not None else float(rows[-1, 0])
    n = render_frames(m, h, rows, t0, t1, a.fps, a.out, a.width, a.height, CAM)
    print(f"rendered {n} frames, t {t0:.2f}..{t1:.2f} s at {a.fps} fps -> {a.out}")


if __name__ == "__main__":
    main()
