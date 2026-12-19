#!/usr/bin/env python3
"""Video of the cut-point search of new_plants_judge.py (simulation): left the robot, right its wrist camera, angle after angle until a cut point is accepted, for every sick leaf of the
pictures files, misses included. The arm is drawn at the robot's own calculated poses; the movement between them is drawn, not simulated (no physics, no collision check), and nothing is cut.
usage: new_plants_video.py cuts <pictures.pkl> <judged.json> <cuts.json> [method]        the accepted cut points again (workspace sourced)
       new_plants_video.py draw <out.mp4> <pictures.pkl>,<judged.json>,<cuts.json> ...  [--still N]   (yolo venv, NVIDIA EGL; --still: one picture of leaf N for a look)"""
import json, os, pickle, sys, zlib
from dataclasses import replace
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
W, H, FPS, RW = 1280, 720, 25, 640
BG, FG, DIM, GOOD, BAD, WARN = (18, 22, 28), (240, 243, 246), (150, 160, 172), (70, 200, 120), (235, 90, 80), (240, 180, 70)


def cuts(src, judged, dst, method="D6"):
    from greenhouse_a5_bringup import cam_gateway_core as C
    from greenhouse_a5_bringup.gateway_core import GatewayConfig, Planner
    from new_plants_judge import METHODS
    B = pickle.load(open(src, "rb")); kin, _ = C.make_camera_fk(open(B["model"] + "/robot_mission.urdf").read()); pl = Planner(kin, GatewayConfig()); cfg = C.CamConfig(stem_line_y=0.46, **METHODS[method]); out = {}
    J = {r["id"]: r for r in json.load(open(judged)) if r["method"] == method}
    for L in B["leaves"]:
        j = J[L["id"]]
        if L["leaf"] == "healthy" or j["outcome"] not in ("right", "wrong"): continue
        p = L["pictures"][j["angle"] - 1]; d = np.frombuffer(zlib.decompress(p["depth"]), np.uint16).reshape(480, 848) * 1e-4; r, why, note = C.refine_cut_trace(np.where(d > 0, d, np.nan), B["intr"], p["cam"], L["track"], cfg); assert r is not None, note
        tr = replace(L["track"], cut=r["cut"], dir=r["dir"], junction=r["junction"], stem_xy=r["stem_xy"], refined=True); tk = C.LeafTracker(cfg); tk.tracks = {tr.id: tr}; plan = pl.plan(tk.leaves(cfg)[0], B["base"])[0]
        out[L["id"]] = dict(cut=r["cut"].tolist(), dir=r["dir"].tolist(), q_pre=np.asarray(plan.q_pre).tolist(), q_cut=np.asarray(plan.q_cut).tolist())
    json.dump(out, open(dst, "w"), indent=0); print(len(out), "cut points")


def why(note):
    for k, v in (("hidden", "stalk hidden next to the stem"), ("no depth", "no clear view of the stalk"), ("lost the stalk", "stalk covered part way"), ("starts lead", "not sure enough"), ("disagree", "not sure enough"), ("stem not seen", "main stem not seen: check from a 2nd angle"),
                 ("no branch", "end of the stalk not clear"), ("too close", "too close for the camera"), ("too far", "found something else"), ("from the joint", "found something else"), ("points away", "found something else"), ("along the stalk", "bad viewing direction")):
        if k in note: return v
    return "not found here"


def draw(dst, sets, still=None):
    import cv2, mujoco
    from PIL import Image, ImageDraw, ImageFont
    from close_up_bench import ARM, C, MirrorModel
    from video_io import Mp4Writer
    font = {(s, b): ImageFont.truetype(f"/usr/share/fonts/truetype/dejavu/DejaVuSans{'-Bold' if b else ''}.ttf", s) for s in (17, 20, 24, 30, 44) for b in (0, 1)}; vid = None if still is not None else Mp4Writer(dst, W, H, FPS, crf=21)
    data = [(pickle.load(open(a, "rb")), {r["id"]: r for r in json.load(open(b)) if r["method"] == "D6"}, json.load(open(c))) for a, b, c in (s.split(",") for s in sets)]
    total = sum(L["leaf"] != "healthy" for B, _, _ in data for L in B["leaves"]); all_sick = sum(len(B["T"]) for B, _, _ in data); score = dict(right=0, wrong=0, miss=0); n = 0; model = None; rough = []

    def card(lines, secs):
        im = Image.new("RGB", (W, H), BG); g = ImageDraw.Draw(im); y = H // 2 - 26 * len(lines)
        for t, s, b, c in lines: g.text((90, y), t, font=font[s, b], fill=c); y += int(s * 1.9)
        for _ in range(int(secs * FPS)): vid.write(np.asarray(im))

    if vid: card([("Finding where to cut", 44, 1, FG), ("The robot looks at each sick leaf with its wrist camera. If the stalk is hidden, it tries the next angle.", 20, 0, FG), ("Simulation. The arm is drawn at its calculated positions: no physics, no collision check, nothing is cut.", 20, 0, WARN),
                  ("Sick leaves are marked for the robot here, so this shows the cut point only, not the AI leaf detector.", 20, 0, DIM)], 7)
    for B, J, K in data:
        if B["model"] != model:
            if model: ext.close(); m.close(); del ext, m                  # two greenhouses open at once scramble each other's pictures
            model = B["model"]; m = MirrorModel(model + "/robot_mission.xml", size=(848, 480), zfar_m=12.0); m.model.vis.global_.offheight = H; ext = mujoco.Renderer(m.model, H, RW); man = json.load(open(model + "/robot_mission.aisle.json")); kin, _ = C.make_camera_fk(open(model + "/robot_mission.urdf").read())
        p = man["areas"][B["stop"] - 1]["stop_pose"]; m.set_base_pose(p["x"], p["y"], p["yaw"]); m.data.qpos[m._free["base_link"] + 2] = kin.bf_bl[2]; intr = B["intr"]; q_now = None
        for L in [x for x in B["leaves"] if x["leaf"] != "healthy"]:
            n += 1; t, j, k = B["T"][L["leaf"]], J[L["id"]], K.get(L["id"]); found = j["outcome"] in ("right", "wrong"); P = L["pictures"][:j["angle"]]; notes = iter(j["notes"]); c0 = np.array(t["cut_point_world"]); sy = 1 if t["side"] == "left" else -1
            if still is not None and n != still: continue
            cam = mujoco.MjvCamera(); cam.type = mujoco.mjtCamera.mjCAMERA_FREE; cam.lookat[:] = c0 + [-0.05, -0.10 * sy, -0.02]; cam.distance = 1.15; cam.azimuth = 155 * sy; cam.elevation = -24

            def frame(q, head, text, col, marks):
                m.set_joints(ARM, q); m.update(); ext.update_scene(m.data, camera=cam); left = ext.render().copy(); rgb = m.render_color().copy(); R, o = m.camera_pose()
                def px(x): v = (np.asarray(x, float) - o) @ R; return (int(intr.fx * v[0] / v[2] + intr.cx), int(intr.fy * v[1] / v[2] + intr.cy)) if v[2] > 0.03 else None
                if marks:
                    a, b, c = px(t["stem_surface_world"]), px(t["first_branch_world"]), px(k["cut"]); d = np.array(k["dir"]); s = np.cross(d, (np.array(k["cut"]) - o)); s /= max(np.linalg.norm(s), 1e-9); e1, e2 = px(k["cut"] + 0.012 * s), px(k["cut"] - 0.012 * s)
                    if a and b: [cv2.circle(rgb, x, 7, (70, 230, 120), 2, cv2.LINE_AA) for x in (a, b)]
                    if e1 and e2: cv2.line(rgb, e1, e2, (255, 255, 255), 7, cv2.LINE_AA); cv2.line(rgb, e1, e2, (235, 40, 40), 4, cv2.LINE_AA)
                rough.append(float(np.abs(np.diff(left[::8].astype(int), axis=1)).mean())); im = Image.new("RGB", (W, H), BG); im.paste(Image.fromarray(left), (0, 0)); im.paste(Image.fromarray(cv2.resize(rgb, (RW, 362), interpolation=cv2.INTER_AREA)), (RW, 0)); g = ImageDraw.Draw(im)
                g.rectangle((0, 0, 92, 30), fill=BG); g.text((10, 5), "Robot", font=font[17, 1], fill=FG); g.rectangle((RW, 0, RW + 150, 30), fill=BG); g.text((RW + 10, 5), "Wrist camera", font=font[17, 1], fill=FG)
                x, y = RW + 28, 384; g.text((x, y), f"Leaf {n} of {total}", font=font[30, 1], fill=FG); g.text((x, y + 42), f"greenhouse {B['seed']}, stop {B['stop']}, {t['side']} side", font=font[17, 0], fill=DIM); g.text((x, y + 80), head, font=font[24, 1], fill=FG); g.text((x, y + 116), text, font=font[20, 1], fill=col)
                if marks: g.line((x, y + 165, x + 34, y + 165), fill=(235, 40, 40), width=5); g.text((x + 46, y + 154), "the robot's cut", font=font[17, 0], fill=FG); g.ellipse((x + 236, y + 158, x + 250, y + 172), outline=(70, 230, 120), width=2); g.text((x + 262, y + 154), "true main stem and 1st branch", font=font[17, 0], fill=FG)
                for i, (a, b, c) in enumerate((("right", score["right"], GOOD), ("wrong", score["wrong"], BAD), ("not found", score["miss"], WARN))): g.text((x + 190 * i, y + 212), str(b), font=font[44, 1], fill=c); g.text((x + 190 * i, y + 268), a, font=font[17, 0], fill=DIM)
                g.text((x, y + 304), "Simulation. Drawn arm positions, nothing is cut.", font=font[17, 0], fill=DIM); return np.asarray(im)

            def go(q, secs, *a):
                nonlocal q_now
                q = np.asarray(q, float); q0 = q if q_now is None else q_now; N = max(1, int(secs * FPS))
                for i in range(1, N + 1): s = i / N; s = s * s * (3 - 2 * s); vid.write(frame(q0 + s * (q - q0), *a))
                q_now = q

            def hold(secs, *a):
                f = frame(q_now, *a); [vid.write(f) for _ in range(int(secs * FPS))]
            if still is not None:
                q = P[-1]["q"]; Image.fromarray(frame(q, f"Angle {len(P)}", "Cut point found", GOOD, bool(k))).save(dst); return
            if k and j["outcome"] != "right" and not found: raise SystemExit("judged file and cuts file do not match")
            quick = 0.55 if len(P) > 4 else 1.0
            for i, pic in enumerate(P):
                last = found and i == len(P) - 1; head = f"Viewing angle {i + 1}"; go(pic["q"], 0.9 * quick, head, "moving the camera", DIM, False); hold(0.35 * quick, head, "looking for the stalk", DIM, False)
                if not last: hold(0.9 * quick, head, why(next(notes, "")) , WARN, False)
            if found:
                ok = j["outcome"] == "right"; score["right" if ok else "wrong"] += 1; txt, col = ("Right: between main stem and 1st branch", GOOD) if ok else ("Wrong place", BAD); hold(2.4, head, txt, col, True)
                go(k["q_pre"], 1.0, "Arm goes to the cut position", txt, col, True); go(k["q_cut"], 0.8, "Arm goes to the cut position", txt, col, True); hold(0.9, "Arm goes to the cut position", txt, col, True); go(k["q_pre"], 0.5, "Back off", txt, col, False)
            else: score["miss"] += 1; hold(1.8, f"All {len(P)} angles tried", "No cut point: leaf skipped", WARN, False)
            print(n, B["seed"], L["leaf"], j["outcome"], f"{vid.n / FPS:.0f} s", flush=True)
    if vid:
        card([(f"{score['right']} of {total} right, {score['wrong']} wrong, {score['miss']} not found", 44, 1, FG), (f"These {total} are the sick leaves whose stalk the first scan could follow to the main stem.", 20, 0, FG), (f"The two greenhouses have {all_sick} sick leaves: the other {all_sick - total} were not followed in the scan.", 20, 0, FG),
              ("Both greenhouses were also used to adjust the method. The test on unseen greenhouses is still to come.", 20, 0, WARN)], 8); print("frames", vid.close(), f"| roughest picture {max(rough):.0f}, median {np.median(rough):.0f} (a scrambled picture is several times the median)")


if __name__ == "__main__":
    a = sys.argv[1:]
    if a[0] == "cuts": cuts(*a[1:])
    else:
        st = int(a[a.index("--still") + 1]) if "--still" in a else None; draw(a[1], [x for x in a[2:] if "," in x], st)
