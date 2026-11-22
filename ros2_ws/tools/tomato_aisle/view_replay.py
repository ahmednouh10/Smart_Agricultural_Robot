#!/usr/bin/env python3
"""Play a recorded tomato-aisle run in the interactive MuJoCo viewer (no physics, no ROS; the recording is only read).

    ~/venvs/mujoco4/bin/python tools/tomato_aisle/view_replay.py [--record <prefix>] [--speed 1.0] [--t0 7.35] [--loop]

Default record: sim_results/mujoco_integrated/raw/aisle3 (the integrated mission run).
Viewer: mouse to orbit/pan/zoom; double-click a body to select it and Ctrl+right-drag to track it; Tab and
Shift+Tab toggle the side panels; the Camera menu has the world's fixed cameras (aisle_overview, area*_three_quarter,
area*_left_close, follow_robot, ...). Space pauses or resumes playback.
The window renders through Mesa (AMD iGPU), not NVIDIA, so it also works while the NVIDIA driver is unusable."""
import argparse, os, sys, time

# Force the Mesa GLX/EGL vendor (AMD iGPU on this laptop) so the window never touches the NVIDIA driver.
os.environ.setdefault("__GLX_VENDOR_LIBRARY_NAME", "mesa")
os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/50_mesa.json")
import mujoco, mujoco.viewer                                          # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, HERE)
from replay import load, read_record                                  # noqa: E402  (same loader as the video renderer)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", default=os.path.join(WS, "sim_results", "mujoco_integrated", "raw", "aisle3"))
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed (1 = real time)")
    ap.add_argument("--t0", type=float, default=7.35, help="start time [s] (7.35 = after the controller start-up)")
    ap.add_argument("--loop", action="store_true")
    a = ap.parse_args()
    h, rows = read_record(a.record); nq, neq = h["nq"], h["neq"]
    m = load(a.record + ".mjcf.xml"); d = mujoco.MjData(m)
    m.light_castshadow[:] = 0                                         # as the video: the sun's shadow map is blocky
    t = rows[:, 0]; paused = [False]

    def key(k):
        if k == 32: paused[0] = not paused[0]                         # space

    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "aisle_overview")
        if cam >= 0: v.cam.type, v.cam.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, cam
        while v.is_running():
            sim_t, wall0 = a.t0, time.time()
            while v.is_running() and sim_t <= t[-1]:
                if paused[0]:
                    wall0 = time.time() - (sim_t - a.t0) / a.speed; time.sleep(0.02); continue
                sim_t = a.t0 + (time.time() - wall0) * a.speed
                i = max(0, int(t.searchsorted(sim_t, side="right")) - 1)
                d.qpos[:] = rows[i, 1:1 + nq]; d.eq_active[:] = rows[i, 1 + nq:1 + nq + neq] > 0.5; d.time = t[i]
                mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
                v.sync(); time.sleep(1 / 60)
            if not a.loop:
                while v.is_running(): time.sleep(0.05)               # hold the last frame until the window is closed
                break


if __name__ == "__main__":
    main()
