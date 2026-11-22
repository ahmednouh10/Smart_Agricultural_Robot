#!/usr/bin/env python3
"""Edit and render the integrated-operation video of a recorded tomato-aisle mission (pure footage: no text or overlays).

    ~/venvs/mujoco4/bin/python tools/tomato_aisle/make_video.py \
        [--record sim_results/mujoco_integrated/raw/aisle3] [--out sim_results/mujoco_integrated/video/aisle_operation.mp4] \
        [--size 1920x1080 --fps 30 --jobs 4 --work /tmp/aisle_video]
    ... --stills DIR [--shots 3,4]   # only the first / middle / last frame of each shot as PNG (framing check)
    ... --shots 3,4                  # render only these shot segments (into --work), no final assembly

Pipeline: every shot of SHOTS is rendered from the recording at 1x (sim time = footage time; frames are the nearest
earlier recorded row, as in replay.py) to its own intermediate mp4 by a separate process (--jobs in parallel), then
ffmpeg joins them: hard cuts (concat) or short cross-fades (xfade, the incoming shot starts `fade` s earlier so the
blend shows the same sim time in both shots), a fade in from black at the start and out to black at the end.
Only pure waits are skipped (base settling after each stop, the empty upper-window inspections); nothing is sped up.

The recording and the model are never modified. Visual-only changes at render time: the sun's shadow map is switched off
(it gave blocky artefacts on the mulch; the regenerated world has castshadow="false" too), and some shots use a free
MuJoCo camera (fixed position looking at a point, or a dolly that moves with base_link) instead of a world camera.
Rendering is on the CPU by default (Mesa llvmpipe through EGL: Mesa vendor library + LIBGL_ALWAYS_SOFTWARE=1; replay.py's
--software alone lets Mesa pick a hardware driver such as the AMD iGPU). About 0.4 s per 1920x1080 frame per process
(~1.4 GB RAM each); --jobs processes share the cores through LP_NUM_THREADS."""
import argparse, json, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE))

# ------------------------------------------------------------------------------------------------------------- edit
# Area stops x = 1.360, 3.160, 4.965 (robot drives +x along y = 0, LEFT = +y). Left cut points ~ (stop+0.256, +0.443),
# right cut points ~ (stop+0.143, -0.441), heights 0.42-0.44 (lower leaf, L1/R1) and 0.57-0.59 (upper leaf, L2/R2).
S1, S2, S3 = 1.360, 3.160, 4.965


def look(pos, target, fovy=45.0):
    """Free camera at pos looking at target (world points)."""
    return dict(kind="look", pos=pos, target=target, fovy=fovy)


def dolly(offset, target_offset, fovy=45.0):
    """Free camera moving with base_link: pos = base + offset, looking at base + target_offset (world-frame offsets)."""
    return dict(kind="dolly", offset=offset, target_offset=target_offset, fovy=fovy)


def side_left_wide(s):   # from the right-hand aisle edge, low, looking across the robot at the left plant
    return look([s + 0.95, -0.30, 0.95], [s + 0.20, 0.25, 0.45], 50)


def side_right_wide(s):  # from the left-hand aisle edge, ahead, looking back across the robot at the right plant
    return look([s + 0.95, 0.30, 0.95], [s + 0.15, -0.25, 0.45], 50)


def high_rear(s):        # high, behind the robot, over its shoulder
    return look([s - 1.05, -0.55, 1.55], [s + 0.25, 0.0, 0.40], 50)


def close_right_upper(s):  # close on the upper right leaf (cut ~ (s+0.143, -0.441, 0.58)), from the aisle ahead
    return look([s + 0.65, -0.12, 0.80], [s + 0.14, -0.42, 0.55], 45)


# (camera, t0, t1, transition into this shot: "cut" or seconds of cross-fade)
SHOTS = [
    # --- drive to area 1
    ("aisle_overview",                                 7.35,  11.80, "cut"),
    (dolly([1.60, -0.20, 1.30], [0.0, 0.0, 0.45]),    11.80,  16.60, 0.5),
    # [16.60-17.73] base settling: skipped
    # --- area 1: left side
    ("area1_three_quarter",                           17.73,  27.67, "cut"),       # arm orients to the left row
    ("area1_left_close",                              27.67,  36.51, "cut"),       # a1_L2 close-up, detach 33.46
    (side_left_wide(S1),                              36.51,  46.05, "cut"),       # a1_L1 wide, detach 42.81
    # [46.05-52.47] upper-window inspection (empty): skipped
    # --- area 1: right side
    (high_rear(S1),                                   52.47,  61.04, "cut"),       # arm orients to the right row
    (close_right_upper(S1),                           61.04,  69.93, "cut"),       # a1_R2 close-up, detach 66.84
    (side_right_wide(S1),                             69.93,  79.67, "cut"),       # a1_R1 wide, detach 76.35
    # [79.67-86.09] upper-window inspection (empty): skipped
    ("area1_side",                                    86.09,  95.31, "cut"),       # stow
    # --- drive to area 2
    ("follow_robot",                                  95.31, 100.80, "cut"),
    (dolly([1.10, 0.25, 0.65], [-0.10, 0.0, 0.40]),  100.80, 106.73, 0.5),
    # [106.73-107.86] base settling: skipped
    # --- area 2: left side
    ("area2_side",                                   107.86, 117.78, "cut"),       # arm orients to the left row
    ("area2_three_quarter",                          117.78, 126.47, "cut"),       # a2_L2 wide, detach 123.43
    ("area2_left_close",                             126.47, 136.31, "cut"),       # a2_L1 close-up, detach 133.05
    # [136.31-143.07] upper-window inspection (empty): skipped
    # --- area 2: right side
    (high_rear(S2),                                  143.07, 151.65, "cut"),       # arm orients to the right row
    ("area2_right_close",                            151.65, 160.84, "cut"),       # a2_R2 close-up, detach 157.75
    (look([S2 + 1.05, 0.28, 1.25], [S2 + 0.15, -0.30, 0.42], 50), 160.84, 170.89, "cut"),  # a2_R1 wide, detach 167.58
    # [170.89-177.31] upper-window inspection (empty): skipped
    (look([S2 - 2.0, -1.5, 2.1], [S2 + 0.4, 0.0, 0.40], 50), 177.31, 186.53, "cut"),  # stow, wide
    # --- drive to area 3
    (dolly([-1.20, -0.20, 1.35], [0.60, 0.0, 0.35]), 186.53, 192.50, "cut"),
    ("aisle_end",                                    192.50, 197.98, 0.5),
    # [197.98-199.11] base settling: skipped
    # --- area 3: left side
    ("area3_three_quarter",                          199.11, 209.03, "cut"),       # arm orients to the left row
    ("area3_left_close",                             209.03, 218.32, "cut"),       # a3_L2 close-up, detach 215.09
    (side_left_wide(S3),                             218.32, 228.52, "cut"),       # a3_L1 wide, detach 225.25
    # [228.52-235.43] upper-window inspection (empty): skipped
    # --- area 3: right side
    ("area3_side",                                   235.43, 244.00, "cut"),       # arm orients to the right row
    (side_right_wide(S3),                            244.00, 253.15, "cut"),       # a3_R2 wide, detach 249.85
    ("area3_right_close",                            253.15, 263.39, "cut"),       # a3_R1 close-up, detach 260.08
    # [263.39-270.51] upper-window inspection (empty): skipped
    ("aisle_end",                                    270.51, 281.20, "cut"),       # stow, mission end (Idle 279.73)
]
FADE_IN, FADE_OUT = 1.0, 1.5        # from / to black at the start and end of the video


# ------------------------------------------------------------------------------------------------------- rendering
def setup_env(software):
    os.environ.setdefault("MUJOCO_GL", "egl")
    if software:
        os.environ["__EGL_VENDOR_LIBRARY_FILENAMES"] = "/usr/share/glvnd/egl_vendor.d/50_mesa.json"
        os.environ["EGL_PLATFORM"] = "surfaceless"
        os.environ["LIBGL_ALWAYS_SOFTWARE"] = "1"      # without it Mesa picks a hardware driver (e.g. the AMD iGPU)


_SCENE = {}


def open_scene(record, size):
    if (record, size) in _SCENE: return _SCENE[(record, size)]
    import numpy as np, mujoco
    sys.path.insert(0, HERE)
    import replay
    h, rows = replay.read_record(record)
    m = replay.load(h["mjcf"] or h["mjcf_source"])
    assert m.nq == h["nq"] and m.neq == h["neq"], "recording does not match the model"
    m.light_castshadow[:] = 0                            # visual only: no blocky shadow-map artefacts
    d = mujoco.MjData(m)
    r = mujoco.Renderer(m, height=size[1], width=size[0])
    if os.environ.get("LIBGL_ALWAYS_SOFTWARE"):
        from OpenGL import GL
        gl = GL.glGetString(GL.GL_RENDERER).decode()
        if "llvmpipe" not in gl: sys.exit(f"expected Mesa llvmpipe, got GL renderer {gl!r}")
    _SCENE[(record, size)] = np, mujoco, h, rows, m, d, r
    return _SCENE[(record, size)]


def make_camera(mujoco, np, m, d, spec):
    """Returns (camera argument for update_scene, per-frame updater)."""
    if isinstance(spec, str):
        return spec, lambda: None
    cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    base = m.body("base_link").id

    def aim(pos, target):
        pos, target = np.asarray(pos, float), np.asarray(target, float)
        f = target - pos; dist = np.linalg.norm(f); f = f / dist
        cam.lookat[:] = target; cam.distance = dist
        cam.azimuth = math.degrees(math.atan2(f[1], f[0])); cam.elevation = math.degrees(math.asin(f[2]))

    m.vis.global_.fovy = spec["fovy"]
    if spec["kind"] == "look":
        upd = lambda: aim(spec["pos"], spec["target"])
    else:
        upd = lambda: aim(d.xpos[base] + spec["offset"], d.xpos[base] + spec["target_offset"])
    return cam, upd


def frame_times(t0, t1, fps):
    n = int(round((t1 - t0) * fps))
    return [t0 + k / fps for k in range(n)]


def render_shot(args, i, out_mp4=None, stills_dir=None):
    np, mujoco, h, rows, m, d, r = open_scene(args.record, args.size)
    cam_spec, t0, t1, trans = SHOTS[i]
    if isinstance(trans, float): t0 -= trans               # cross-fade: incoming shot starts earlier (same sim time)
    cam, upd = make_camera(mujoco, np, m, d, cam_spec)
    ts = frame_times(t0, t1, args.fps)
    if stills_dir: ts = [ts[0], ts[len(ts) // 2], ts[-1]] + [t for t in args.still_t if t0 <= t < t1]
    tcol = rows[:, 0]; nq, neq = h["nq"], h["neq"]
    w, hgt = args.size
    writer = None
    if out_mp4:
        writer = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24",
                                   "-s", f"{w}x{hgt}", "-r", str(args.fps), "-i", "-", "-c:v", "libx264", "-preset", "fast",
                                   "-crf", "12", "-pix_fmt", "yuv420p", out_mp4], stdin=subprocess.PIPE)
    tic = time.time()
    for k, t in enumerate(ts):
        j = max(0, int(np.searchsorted(tcol, t + 1e-9, side="right")) - 1)
        d.qpos[:] = rows[j, 1:1 + nq]; d.eq_active[:] = rows[j, 1 + nq:1 + nq + neq].astype(np.uint8)
        mujoco.mj_kinematics(m, d); mujoco.mj_camlight(m, d); upd()
        r.update_scene(d, camera=cam); img = r.render()
        if writer: writer.stdin.write(img.tobytes())
        if stills_dir:
            from PIL import Image
            Image.fromarray(img).save(os.path.join(stills_dir, f"shot{i:02d}_t{t:07.2f}.png"))
    if writer: writer.stdin.close(); writer.wait()
    dt = time.time() - tic
    return len(ts), dt


def shot_len(i, fps):
    _, t0, t1, trans = SHOTS[i]
    if isinstance(trans, float): t0 -= trans
    return len(frame_times(t0, t1, fps)) / fps


# -------------------------------------------------------------------------------------------------------- assembly
def assemble(args, files):
    """xfade/concat chain over the shot files, fade in/out, final H.264 encode."""
    inputs, chain, cur, total = [], [], "[s0]", shot_len(0, args.fps)
    for i, f in enumerate(files):                          # one time base for all (xfade needs equal ones after concat)
        inputs += ["-i", f]; chain.append(f"[{i}:v]settb=AVTB,setpts=PTS-STARTPTS[s{i}]")
    for i in range(1, len(files)):
        trans, L, out = SHOTS[i][3], shot_len(i, args.fps), f"[v{i}]"
        if isinstance(trans, float):
            chain.append(f"{cur}[s{i}]xfade=transition=fade:duration={trans}:offset={total - trans:.4f}{out}")
            total += L - trans
        else:
            chain.append(f"{cur}[s{i}]concat=n=2:v=1:a=0{out}"); total += L
        cur = out
    chain.append(f"{cur}fade=t=in:st=0:d={FADE_IN},fade=t=out:st={total - FADE_OUT:.4f}:d={FADE_OUT},format=yuv420p[vout]")
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    script = os.path.join(args.work, "filter.txt"); open(script, "w").write(";\n".join(chain))
    cmd = ["ffmpeg", "-y", "-loglevel", "error"] + inputs + ["-filter_complex_script", script, "-map", "[vout]",
           "-c:v", "libx264", "-preset", "slow", "-crf", str(args.crf), "-pix_fmt", "yuv420p", "-r", str(args.fps),
           "-movflags", "+faststart", args.out]
    subprocess.run(cmd, check=True)
    return total


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--record", default=os.path.join(WS, "sim_results/mujoco_integrated/raw/aisle3"))
    ap.add_argument("--out", default=os.path.join(WS, "sim_results/mujoco_integrated/video/aisle_operation.mp4"))
    ap.add_argument("--size", default="1920x1080"); ap.add_argument("--fps", type=float, default=30.0)
    ap.add_argument("--crf", type=int, default=20); ap.add_argument("--jobs", type=int, default=4)
    ap.add_argument("--work", default="/tmp/aisle_video")
    ap.add_argument("--shots", help="comma list of shot indices (default all)")
    ap.add_argument("--stills", help="write first/middle/last frame PNGs of the shots here instead of rendering")
    ap.add_argument("--still-t", default="", help="extra still times (comma list, sim s) for --stills")
    ap.add_argument("--no-software", action="store_true", help="use the GPU (EGL) instead of Mesa llvmpipe")
    ap.add_argument("--worker", type=int, help=argparse.SUPPRESS)
    ap.add_argument("--reuse", action="store_true", help="keep already rendered shot files in --work")
    a = ap.parse_args()
    a.size = tuple(int(v) for v in a.size.split("x"))
    a.still_t = [float(v) for v in a.still_t.split(",") if v]
    setup_env(not a.no_software)
    sel = [int(v) for v in a.shots.split(",")] if a.shots else list(range(len(SHOTS)))
    os.makedirs(a.work, exist_ok=True)
    shot_file = lambda i: os.path.join(a.work, f"shot{i:02d}.mp4")

    if a.worker is not None:                                   # one shot, in its own process
        n, dt = render_shot(a, a.worker, out_mp4=shot_file(a.worker) + ".part.mp4")
        os.replace(shot_file(a.worker) + ".part.mp4", shot_file(a.worker))
        print(f"shot {a.worker:2d}: {n} frames in {dt:.1f} s ({dt / max(n, 1):.3f} s/frame)", flush=True)
        return
    if a.stills:
        os.makedirs(a.stills, exist_ok=True)
        for i in sel:
            n, dt = render_shot(a, i, stills_dir=a.stills)
            print(f"shot {i:2d} {SHOTS[i][0] if isinstance(SHOTS[i][0], str) else SHOTS[i][0]['kind']}: {n} stills, "
                  f"{dt / n:.2f} s/frame", flush=True)
        return

    # parallel render, longest shots first; LP_NUM_THREADS shares the cores between the llvmpipe processes
    todo = sorted((i for i in sel if not (a.reuse and os.path.exists(shot_file(i)))), key=lambda i: -shot_len(i, a.fps))
    env = dict(os.environ, LP_NUM_THREADS=str(max(1, (os.cpu_count() or 4) // a.jobs)))
    base = [sys.executable, os.path.abspath(__file__), "--record", a.record, "--size", f"{a.size[0]}x{a.size[1]}",
            "--fps", str(a.fps), "--work", a.work] + ([] if not a.no_software else ["--no-software"])
    running, tic = [], time.time()
    while todo or running:
        while todo and len(running) < a.jobs:
            i = todo.pop(0); running.append(subprocess.Popen(base + ["--worker", str(i)], env=env))
        time.sleep(1.0)
        for p in [p for p in running if p.poll() is not None]:
            running.remove(p)
            if p.returncode: sys.exit(f"worker failed ({p.args[-1]}): exit {p.returncode}")
    print(f"rendered {len(sel)} shot(s) in {time.time() - tic:.0f} s", flush=True)
    if a.shots: return
    total = assemble(a, [shot_file(i) for i in range(len(SHOTS))])
    print(f"video: {a.out} ({total:.1f} s, {os.path.getsize(a.out) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()
