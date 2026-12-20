#!/usr/bin/env python3
"""Short film of a whole camera mission from its own recording: the cuts slowly, everything else as a time lapse (speed shown in the picture).

Left: the robot. Right top: the blade from near. Right bottom: the robot's own camera, or the picture it saved of the leaf it works on (found / cut point).
Texts come from the event log; "cut" and "blade closed on nothing" from the simulation's own record of cut leaves (leaf_cut.events.jsonl), not from the robot's opinion.

  ~/venvs/mujoco4/bin/python tools/a5_sim/mission_video.py <run_dir> --out film.mp4 [--slow 3285:3319 ...] [--still <sim time>]"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import render_run as R  # noqa: E402
import mujoco  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image, ImageDraw, ImageFont  # noqa: E402
from video_io import Mp4Writer  # noqa: E402

W, H, LW, RW, TH = 1920, 1080, 1200, 712, 456
BAR = H - 2 * TH - 8
F = {k: ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSans%s.ttf" % b, s) for k, b, s in (("big", "-Bold", 40), ("mid", "", 28), ("small", "", 22), ("title", "-Bold", 60))}


def events(run):
    ev = []
    for l in open(os.path.join(run, "events.jsonl")):
        if '"src":"bt"' in l or '"src":"gateway"' in l:
            d = json.loads(l)
            ev.append((d["t_sim"], d.get("event") or d.get("kind"), d))
    cuts = [json.loads(l) for l in open(os.path.join(run, "leaf_cut.events.jsonl")) if l.strip()]
    return ev, cuts


def windows(ev, slow, t_end, fast):
    """[(t0, t1, speed)]: 2x around every closing of the blade and the asked windows, 8x for the drives, the rest fast."""
    w = [(t - 20, t + 9, 2.0) for t, k, _ in ev if k == "shear_close_cmd"] + [(a, b, 2.0) for a, b in slow] + [(t - 26, t + 2, 8.0) for t, k, _ in ev if k == "station"][1:]
    out, t = [], next(t for t, k, _ in ev if k == "station")
    for a, b, s in sorted(w):
        a = max(a, t)
        if a > t:
            out.append((t, a, fast))
        if b > a:
            out.append((a, b, s))
            t = b
    return out + [(t, t_end, fast)]


def story(ev, cuts):
    """[(t, caption, picture, number cut, number of wrong closings)] in time order."""
    s, n, bad = [(0.0, "The robot drives into the aisle", None, 0, 0)], 0, 0
    last = {d["leaf"]: t for t, k, d in ev if k == "refine" and d.get("ok")}          # the saved cut-point picture is the one of the last good angle
    for t, k, d in ev:
        lid = d.get("leaf") or ""
        if k == "station":
            s.append((t, f"Stop {d.get('station')}: scanning the plants with best.pt", None, n, bad))
        elif k == "locked":
            s.append((t, f"Infected leaf found, locked and saved: {d['disease']} (confidence {d['confidence']:.2f})", f"{lid}_1_found.jpg", n, bad))
        elif k == "refine":
            s.append((t, "Stalk and main stem traced: cut point chosen" if d.get("ok") else "Stalk not clear from here: trying the next angle", f"{lid}_2_cut_point.jpg" if last.get(lid) == t else None, n, bad))
        elif k == "node_failure" and "CartesianApproach" in str(d.get("detail", "")):
            s.append((t, "The arm left its line during the last move: stopped safely, no cut", None, n, bad))
        elif k == "shear_close_cmd":
            c = [x for x in cuts if 0 <= x["t"] - t <= 4]
            n, bad = n + len(c), bad + (not c)
            s.append((t, "The blade closes", None, n - len(c), bad - (not c)))
            s.append((c[0]["t"] + .1 if c else t + 1.5, "CUT: the sick leaf falls" if c else "Blade closed beside the stalk: nothing was cut", None, n, bad))
        elif k == "blacklist" and "retry" in str(d.get("detail", "")):
            s.append((t, "No reliable cut on this leaf: the robot leaves it and goes on", None, n, bad))
        elif k == "scan_captured" and s[-1][0] < t - 25:
            s.append((t, "Scanning the plants with best.pt", None, n, bad))
    return sorted(s, key=lambda x: x[0])


def card(lines):
    im = Image.new("RGB", (W, H), (16, 24, 32))
    dr = ImageDraw.Draw(im)
    y = 540 - 45 * len(lines)
    for f, txt, col in lines:
        dr.text((W // 2, y), txt, font=F[f], fill=col, anchor="ma")
        y += 100 if f == "title" else 62
    return np.asarray(im)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir")
    ap.add_argument("--out", default="mission.mp4")
    ap.add_argument("--slow", nargs="*", default=[])
    ap.add_argument("--fast", type=float, default=40.0)
    ap.add_argument("--fps", type=int, default=24)
    ap.add_argument("--end", nargs="*", default=[], help="lines of the last card")
    ap.add_argument("--still", type=float, nargs="*", default=None)
    a = ap.parse_args()
    run = os.path.expanduser(a.run_dir)
    ev, cuts = events(run)
    m, h, rows = R.load_model(run)
    st = story(ev, cuts)
    seg = windows(ev, [tuple(map(float, x.split(":"))) for x in a.slow], float(rows[-1, 0]), a.fast)
    plan = [(t, s) for t0, t1, s in seg for t in np.arange(t0, t1, s / a.fps)] if a.still is None else [(t, 2.0) for t in a.still]
    print(f"{len(plan)} frames, {len(plan) / a.fps:.0f} s of film", flush=True)
    m.vis.global_.offwidth, m.vis.global_.offheight = 1920, 1080
    m.vis.headlight.ambient[:], m.vis.headlight.diffuse[:] = .45, .75
    d = mujoco.MjData(m)
    big, small = mujoco.Renderer(m, height=H - BAR, width=LW), mujoco.Renderer(m, height=TH, width=RW)
    base, wrist, eye = R.base_body(m), mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "wrist_link"), mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_CAMERA, "d405_color")
    cam, pics, side, last = mujoco.MjvCamera(), {}, 0.0, None
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    wr = Mp4Writer(a.out, W, H, a.fps, crf=23) if a.still is None else None
    if wr:
        first = card([("title", "Greenhouse robot: one full mission", (255, 255, 255)), ("mid", "best.pt finds the infected leaf, the robot traces the stalk, chooses the cut point and cuts", (200, 215, 225)), ("mid", "Simulation in MuJoCo with physics and collision check; nothing here is the real robot", (200, 215, 225))])
        for _ in range(5 * a.fps):
            wr.write(first)
    for i, (t, speed) in enumerate(plan):
        R.set_state(m, d, h, rows[max(0, int(np.searchsorted(rows[:, 0], t, side="right")) - 1)])
        mujoco.mj_comPos(m, d)
        mujoco.mj_camlight(m, d)                        # mj_kinematics alone leaves the robot's own camera where it was at the start
        want = float(np.clip(d.xpos[wrist][1] / .15, -1, 1))
        side = want if last is None or a.still is not None else side + (want - side) * min(1.0, 1.2 / a.fps)
        last = t
        c = st[max(k for k, x in enumerate(st) if x[0] <= t)]
        cam.azimuth, cam.elevation, cam.distance = 180 - 35 * side, -20, 1.5
        cam.lookat[:] = d.xpos[base] + [.1, .2 * side, .45]
        big.update_scene(d, camera=cam)
        im = Image.new("RGB", (W, H), (16, 24, 32))
        im.paste(Image.fromarray(big.render()), (0, 0))
        cam.azimuth, cam.elevation, cam.distance = 180 - 40 * side, -15, .45
        cam.lookat[:] = d.xpos[wrist]
        small.update_scene(d, camera=cam)
        im.paste(Image.fromarray(small.render()), (LW + 8, 0))
        p = os.path.join(run, c[2]) if c[2] else None
        if p and os.path.exists(p) and (speed > 10 or t - c[0] < 14):
            if p not in pics:
                q = Image.open(p).convert("RGB")
                pics[p] = q.resize((RW, round(q.height * RW / q.width))).crop((0, 0, RW, TH))
            im.paste(pics[p], (LW + 8, TH + 8))
            tag = "Picture the robot saved"
        else:
            small.update_scene(d, camera=eye)
            im.paste(Image.fromarray(small.render()), (LW + 8, TH + 8))
            tag = "What the robot's camera sees"
        dr = ImageDraw.Draw(im)
        for x, y, txt in ((12, 10, "The robot"), (LW + 20, 10, "The blade from near"), (LW + 20, H - BAR - 40, tag)):
            dr.rectangle((x - 6, y - 4, x + dr.textlength(txt, font=F["small"]) + 6, y + 28), fill=(16, 24, 32))
            dr.text((x, y), txt, font=F["small"], fill=(255, 255, 255))
        dr.text((24, H - BAR + 22), c[1], font=F["big"], fill=(120, 230, 140) if c[1].startswith("CUT") else (255, 170, 90) if c[1].startswith(("Blade", "No rel", "The arm")) else (255, 255, 255))
        dr.text((24, H - BAR + 92), f"Mission time {int(t // 60):02d}:{int(t % 60):02d}     film speed {speed:g}x     sick leaves cut: {c[3]}     blade closed on nothing: {c[4]}", font=F["mid"], fill=(200, 215, 225))
        if wr:
            wr.write(np.asarray(im))
        else:
            im.save(a.out.replace(".mp4", f"_{t:.0f}.png"))
        if i % 500 == 0:
            print(i, flush=True)
    if wr:
        last = card([("title", "Result", (255, 255, 255))] + [("mid", x, (200, 215, 225)) for x in a.end])
        for _ in range(8 * a.fps):
            wr.write(last)
        wr.close()


if __name__ == "__main__":
    main()
