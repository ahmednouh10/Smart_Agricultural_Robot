#!/usr/bin/env python3
"""Replay / render a tomato-aisle run recorded by the greenhouse.leaf_cut plugin (Track B venv, offscreen EGL).

    ~/venvs/mujoco4/bin/python tools/tomato_aisle/replay.py --record <prefix> --camera area1_three_quarter \
        [--t0 0 --t1 60 --fps 30 --size 1280x720] [--mp4 out.mp4 | --frames out_dir]
    ~/venvs/mujoco4/bin/python tools/tomato_aisle/replay.py --model <mjcf.xml> --stop 1 --camera all --frames out_dir
        # stills of the model at its 'home' keyframe (optionally with the base at area N's stop pose)
    add --software to render on the CPU (Mesa llvmpipe) when the GPU/NVIDIA EGL is not usable

Recording (written by the plugin when LEAF_CUT_RECORD=<prefix> or config `record` is set):
  <prefix>.bin          little-endian float64 rows [time, qpos(nq), eq_active(neq)] at rate_hz of SIMULATION time
  <prefix>.header.json  nq, neq, row_len, rate_hz, joint names + qpos addresses, equality names, leaves, MJCF copy path
  <prefix>.mjcf.xml     exact copy of the MJCF that was loaded (robot CAD meshes and leaf textures by absolute path)
  <prefix>.events.jsonl one line per cut: {"t", "leaf", "F_left", "F_right"}
Replay sets qpos and eq_active per frame and runs only mj_kinematics + mj_camlight (no physics, no plugin call), so the
recording is never modified. Camera names: see the manifest (<model>.aisle.json "cameras") or --list."""
import argparse, json, os, shutil, subprocess, sys
import numpy as np

os.environ.setdefault("MUJOCO_GL", "egl")
if "--software" in sys.argv:            # Mesa llvmpipe through EGL (no GPU): use when the NVIDIA driver is unavailable
    os.environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = "/usr/share/glvnd/egl_vendor.d/50_mesa.json"
    os.environ["EGL_PLATFORM"] = "surfaceless"
import mujoco                                                         # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE))
PLUGIN = os.path.join(WS, "install", "greenhouse_mujoco_plugins", "lib", "greenhouse_mujoco_plugins", "mujoco_plugin", "libgreenhouse_leaf_cut.so")


def load(xml):
    mujoco.mj_loadPluginLibrary(PLUGIN)
    return mujoco.MjModel.from_xml_path(xml)


def read_record(prefix):
    h = json.load(open(prefix + ".header.json"))
    raw = np.fromfile(prefix + ".bin", dtype="<f8"); n = len(raw) // h["row_len"]
    rows = raw[: n * h["row_len"]].reshape(n, h["row_len"])
    return h, rows


def frames(m, d, rows, h, t0, t1, fps):
    """Rows resampled at fps (nearest earlier row), as (time, qpos, eq_active)."""
    t = rows[:, 0]; nq, neq = h["nq"], h["neq"]
    t1 = t[-1] if t1 is None else min(t1, t[-1])
    for tt in np.arange(max(t0, t[0]), t1 + 1e-9, 1.0 / fps):
        i = max(0, int(np.searchsorted(t, tt, side="right")) - 1)
        yield tt, rows[i, 1:1 + nq], rows[i, 1 + nq:1 + nq + neq]


def render_to(m, d, cams, size, out_frames=None, mp4=None, seq=None, fps=30):
    w, hgt = size
    r = mujoco.Renderer(m, height=hgt, width=w)
    opt = mujoco.MjvOption()
    writer = None
    if mp4:
        if not shutil.which("ffmpeg"): sys.exit("ffmpeg not found: use --frames")
        writer = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{hgt}",
                                   "-r", str(fps), "-i", "-", "-c:v", "libx264", "-pix_fmt", "yuv420p", "-crf", "18", mp4], stdin=subprocess.PIPE)
    k = 0
    for item in seq:
        t, q, eq = item
        d.qpos[:] = q
        if eq is not None: d.eq_active[:] = eq.astype(np.uint8)
        mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d)
        for cam in cams:
            r.update_scene(d, camera=cam, scene_option=opt); img = r.render()
            if writer: writer.stdin.write(img.tobytes())
            if out_frames:
                from PIL import Image
                os.makedirs(out_frames, exist_ok=True)
                Image.fromarray(img).save(os.path.join(out_frames, f"{cam}_{k:05d}.png" if len(cams) > 1 or seq_len(seq) > 1 else f"{cam}.png"))
        k += 1
    if writer: writer.stdin.close(); writer.wait()
    return k


def seq_len(seq):
    return getattr(seq, "__len__", lambda: 2)()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--record"); ap.add_argument("--model"); ap.add_argument("--stop", type=int, default=0)
    ap.add_argument("--camera", default="aisle_overview", help="camera name, comma list, or 'all'")
    ap.add_argument("--t0", type=float, default=0.0); ap.add_argument("--t1", type=float)
    ap.add_argument("--fps", type=float, default=30.0); ap.add_argument("--size", default="1280x720")
    ap.add_argument("--mp4"); ap.add_argument("--frames"); ap.add_argument("--list", action="store_true")
    ap.add_argument("--software", action="store_true", help="render with Mesa (CPU) instead of the GPU")
    a = ap.parse_args(); size = tuple(int(v) for v in a.size.split("x"))
    if a.record:
        h, rows = read_record(a.record)
        xml = h["mjcf"] or h["mjcf_source"]; m = load(xml)
        assert m.nq == h["nq"] and m.neq == h["neq"], "recording does not match the model"
    else:
        xml = a.model; m = load(xml)
    d = mujoco.MjData(m)
    cams = [m.camera(i).name for i in range(m.ncam)]
    if a.list: print("\n".join(cams)); return
    sel = cams if a.camera == "all" else a.camera.split(",")
    if a.record:
        seq = list(frames(m, d, rows, h, a.t0, a.t1, a.fps))
        print(f"{len(seq)} frames x {len(sel)} camera(s) from {a.record} ({rows[0, 0]:.2f}..{rows[-1, 0]:.2f} s)")
    else:
        mujoco.mj_resetDataKeyframe(m, d, m.key("home").id)
        if a.stop:
            man = json.load(open(os.path.splitext(xml)[0] + ".aisle.json"))
            d.qpos[0] = man["areas"][a.stop - 1]["stop_pose"]["x"]
        seq = [(0.0, d.qpos.copy(), d.eq_active.copy())]
    n = render_to(m, d, sel, size, a.frames, a.mp4, seq, a.fps)
    print("rendered", n, "frame(s) ->", a.mp4 or a.frames)


if __name__ == "__main__":
    main()
