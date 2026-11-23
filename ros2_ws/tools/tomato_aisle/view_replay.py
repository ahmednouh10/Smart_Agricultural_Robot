#!/usr/bin/env python3
"""Play a recorded tomato-aisle run in the interactive MuJoCo viewer, and optionally record what you direct as an mp4.

    ~/venvs/mujoco4/bin/python tools/tomato_aisle/view_replay.py                 # just watch
    ~/venvs/mujoco4/bin/python tools/tomato_aisle/view_replay.py --direct        # watch + record your camera work -> mp4
        [--record <prefix>] [--speed 1.0] [--t0 7.35] [--loop] [--out file.mp4] [--height 1080] [--fps 30]

Default record: sim_results/mujoco_integrated/raw/aisle3 (the integrated mission run). No physics, no ROS; the recording
is only read.

Viewer: mouse to orbit/pan/zoom; double-click a body + Ctrl+right-drag to track it; the Camera menu (left panel, Tab)
has the world's fixed cameras (aisle_overview, area*_three_quarter, area*_left_close, follow_robot, ...).
Keys: Space = pause/resume playback, R = recording on/off (director mode; starts ON), B = restart from --t0 (Backspace is the viewer's own reset).

Director mode (--direct): every displayed frame logs the wall clock, the shown sim time and the viewer camera (fixed
camera id, or the free camera's lookat/distance/azimuth/elevation; tracking is logged as the free camera it produces).
When the window is closed, the log is rendered offscreen at --height (width from the window's aspect) and --fps of WALL
time, so pauses, speed changes and camera moves appear exactly as you made them. Output: --out, default
sim_results/mujoco_integrated/video/director_<date_time>.mp4 (+ .camlog.npz next to it; re-render with --render-log).
Only the 3D view is recorded (no menus, no text), 16:9 by default (--aspect). Visual toggles made in the viewer's panels are not reproduced.
GPU: the window and the offscreen render use Mesa (AMD iGPU on this laptop), never the NVIDIA driver."""
import argparse, os, subprocess, sys, threading, time
import numpy as np

# Mesa GLX/EGL vendor (AMD iGPU) for the window and the offscreen render; never the NVIDIA driver.
os.environ.setdefault("__GLX_VENDOR_LIBRARY_NAME", "mesa")
os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/50_mesa.json")
if "--render-log" in sys.argv: os.environ["MUJOCO_GL"] = "egl"   # offscreen render pass (separate process)
import mujoco                                                         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, HERE)
from replay import load, read_record                                  # noqa: E402  (same loader as the video renderer)
REC = os.path.join(WS, "sim_results", "mujoco_integrated", "raw", "aisle3")
VID = os.path.join(WS, "sim_results", "mujoco_integrated", "video")
# camlog columns: wall, sim_row, recording(0/1), cam_type(0 free,2 fixed), fixedcamid, lookat xyz, distance, azimuth, elevation
COLS = 11


def apply_row(m, d, rows, i, nq, neq):
    d.qpos[:] = rows[i, 1:1 + nq]; d.eq_active[:] = rows[i, 1 + nq:1 + nq + neq] > 0.5; d.time = rows[i, 0]
    mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)


def watch(a):
    import mujoco.viewer
    t_load = time.time(); print("loading the aisle model (about 10-20 s) ...", flush=True)
    h, rows = read_record(a.record); nq, neq = h["nq"], h["neq"]; t = rows[:, 0]
    m = load(a.record + ".mjcf.xml"); d = mujoco.MjData(m); m.light_castshadow[:] = 0   # as the video (blocky shadows)
    print(f"model loaded in {time.time() - t_load:.1f} s; opening the viewer ...", flush=True)
    st = dict(paused=False, rec=True, restart=False); log = []; aspect = [16 / 9]

    def key(k):
        if k == 32: st["paused"] = not st["paused"]                                # space
        elif k == ord("R"): st["rec"] = not st["rec"]; print("recording", "ON" if st["rec"] else "OFF", flush=True)
        elif k == ord("B"): st["restart"] = True                                   # B = back to --t0

    with mujoco.viewer.launch_passive(m, d, key_callback=key) as v:
        cam = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "aisle_overview")
        if cam >= 0: v.cam.type, v.cam.fixedcamid = mujoco.mjtCamera.mjCAMERA_FIXED, cam
        sim_t, last = a.t0, time.time(); i = 0
        print("viewer up" + (": director mode, recording ON (R toggles); close the window to render the mp4" if a.direct else ""), flush=True)
        auto_close = float(os.environ.get("VIEW_REPLAY_AUTOCLOSE", "0"))          # test hook: close after N s
        w_start = time.time()
        while v.is_running():
            if auto_close and time.time() - w_start > auto_close: v.close(); break
            now = time.time(); dt = now - last; last = now
            if st["restart"]: sim_t, st["restart"] = a.t0, False
            elif not st["paused"]: sim_t += dt * a.speed
            if sim_t > t[-1]:
                if a.loop: sim_t = a.t0
                else: sim_t = t[-1]                                                # hold the last frame
            i = max(0, int(t.searchsorted(sim_t, side="right")) - 1)
            with v.lock():
                apply_row(m, d, rows, i, nq, neq)
                c = v.cam
                if a.direct and st["rec"]:
                    fixed = c.type == mujoco.mjtCamera.mjCAMERA_FIXED
                    log.append([now, i, 1, 2 if fixed else 0, c.fixedcamid, *c.lookat, c.distance, c.azimuth, c.elevation])
                try:
                    vp = v.viewport
                    if vp is not None and vp.height > 0: aspect[0] = vp.width / vp.height
                except Exception: pass
            v.sync(); time.sleep(1 / 120)
    # mujoco 4.0.1: the viewer thread is still tearing down GLFW after the window closes; exiting now races its
    # atexit glfw.terminate and segfaults. Wait for it, then leave with os._exit (skips that atexit handler).
    for th in threading.enumerate():
        if th is not threading.current_thread() and not th.daemon: th.join(timeout=10)
    if not a.direct: os._exit(0)
    if not log: print("nothing recorded", flush=True); os._exit(0)
    out = a.out or os.path.join(VID, time.strftime("director_%Y%m%d_%H%M%S.mp4")); os.makedirs(os.path.dirname(out), exist_ok=True)
    camlog = os.path.splitext(out)[0] + ".camlog.npz"
    asp = aspect[0] if a.aspect == "window" else (lambda w, h: float(w) / float(h))(*a.aspect.split(":"))
    np.savez_compressed(camlog, log=np.array(log), aspect=asp, record=a.record)
    print(f"camera log: {camlog} ({len(log)} samples, {log[-1][0] - log[0][0]:.1f} s); rendering {out} ...", flush=True)
    # render in a separate process: offscreen EGL must not share the process with the GLFW window
    rc = subprocess.call([sys.executable, os.path.abspath(__file__), "--render-log", camlog, "--out", out,
                          "--height", str(a.height), "--fps", str(a.fps)])
    sys.stdout.flush(); os._exit(rc)


def render_log(a):
    z = np.load(a.render_log, allow_pickle=True); L = z["log"]; record = str(z["record"]); aspect = float(z["aspect"])
    h, rows = read_record(record); nq, neq = h["nq"], h["neq"]
    m = load(record + ".mjcf.xml"); d = mujoco.MjData(m); m.light_castshadow[:] = 0
    H = int(a.height) // 2 * 2; W = int(round(H * aspect / 2)) * 2
    m.vis.global_.offwidth, m.vis.global_.offheight = max(W, m.vis.global_.offwidth), max(H, m.vis.global_.offheight)
    r = mujoco.Renderer(m, height=H, width=W)
    print("GL renderer:", _gl_name(), flush=True)
    # recorded-only samples on one continuous clock: gaps where recording was OFF are cut out (hard cut)
    wall = L[:, 0].copy(); gap = np.diff(wall, prepend=wall[0]); gap[gap > 0.5] = 0.0      # R toggled off -> cut
    clock = np.cumsum(gap); n = int(clock[-1] * a.fps) + 1
    out = a.out or os.path.splitext(a.render_log)[0].replace(".camlog", "") + ".mp4"
    ff = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}",
                           "-r", str(a.fps), "-i", "-", "-c:v", "libx264", "-preset", "medium", "-crf", "18", "-pix_fmt", "yuv420p",
                           "-movflags", "+faststart", out], stdin=subprocess.PIPE)
    cam = mujoco.MjvCamera(); t0 = time.time()
    for k in range(n):
        j = min(int(np.searchsorted(clock, k / a.fps, side="right")) - 1, len(L) - 1); s = L[max(j, 0)]
        apply_row(m, d, rows, int(s[1]), nq, neq)
        if int(s[3]) == 2:
            cam.type = mujoco.mjtCamera.mjCAMERA_FIXED; cam.fixedcamid = int(s[4])
        else:
            cam.type = mujoco.mjtCamera.mjCAMERA_FREE; cam.lookat[:] = s[5:8]; cam.distance, cam.azimuth, cam.elevation = s[8], s[9], s[10]
        r.update_scene(d, camera=cam); ff.stdin.write(r.render().tobytes())
        if k % 300 == 0: print(f"  frame {k}/{n} ({time.time() - t0:.0f} s)", flush=True)
    ff.stdin.close(); ff.wait()
    print(f"done: {out} ({n / a.fps:.1f} s, {W}x{H}, {a.fps} fps; render {time.time() - t0:.0f} s)", flush=True)


def _gl_name():
    try:
        from OpenGL import GL
        return GL.glGetString(GL.GL_RENDERER).decode()
    except Exception:
        return "unknown"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--record", default=REC); ap.add_argument("--speed", type=float, default=1.0)
    ap.add_argument("--t0", type=float, default=7.35, help="start [s] (7.35 = after the controller start-up)")
    ap.add_argument("--loop", action="store_true"); ap.add_argument("--direct", action="store_true", help="record your camera work -> mp4")
    ap.add_argument("--out"); ap.add_argument("--height", type=int, default=1080)
    ap.add_argument("--aspect", default="16:9", help="video aspect, e.g. 16:9, 4:3, or 'window' (the viewer's 3D view)"); ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--render-log", help="render a saved .camlog.npz (no window)")
    a = ap.parse_args()
    render_log(a) if a.render_log else watch(a)


if __name__ == "__main__":
    main()
