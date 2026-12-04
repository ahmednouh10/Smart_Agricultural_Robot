#!/usr/bin/env python3
"""ONE-LEAF DEMO, video part: renders the recorded physics (leaf_cut plugin record = full qpos at 100 Hz) of the live run with the pipeline events of
demo_live.py. Left = overview camera (3-D overlays: fitted stem, petiole axis, chosen cut point), right = wrist D405 view (YOLO boxes, selected leaf, fitted
geometry), caption bar = current step. Computation pauses are shown compressed (caption), long drives are time-lapsed (badge). Frames are STREAMED to ffmpeg
(h264_nvenc, fallback libx264 veryfast 2 threads); nothing is written to disk but the mp4. Ground truth is used only for the final on-screen check and the camera look-at.
  python demo_video.py MIRROR_MJCF RUN_DIR OUT.mp4 [--leaf a2_L1] [--preview T1,T2,...]"""
import json, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception"))
import numpy as np
from PIL import Image, ImageDraw, ImageFont

from greenhouse_perception.mirror import MirrorModel                                                   # noqa: E402  (sets the NVIDIA EGL environment BEFORE mujoco is imported)
import mujoco                                                                                          # noqa: E402

W, H = 1280, 720; FPS = 30
GREEN, RED, AMBER, BLUE, TITLE = (46, 125, 79), (210, 69, 43), (233, 162, 59), (47, 102, 144), (22, 63, 44)
FD = "/usr/share/fonts/truetype/dejavu/"
def font(sz, bold=False): return ImageFont.truetype(FD + ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"), sz)
F = dict(t=font(26, True), c1=font(30, True), c2=font(28), s=font(20), sb=font(20, True), foot=font(20), clock=font(24, True), lab=font(20, True), badge=font(24, True))
STEPS = ["Drive to the stop", "Scan the row", "YOLO detection", "Select diseased leaf", "Fit stem + petiole", "Plan side view", "Next-best views", "Choose cut point", "Pre-cut re-look", "Approach", "Cut", "Result"]


# ------------------------------------------------------------------------------------------------ record
def load_record(prefix):
    h = json.load(open(prefix + ".header.json")); n = h["row_len"]; a = np.fromfile(prefix + ".bin", dtype="<f8"); a = a[: len(a) // n * n].reshape(-1, n)
    return h, a[:, 0], a[:, 1:1 + h["nq"]]


def project(Rcam, tcam, intr, P):
    """world points (n,3) -> pixel (n,2), depth; optical frame x right, y down, z forward."""
    pc = (np.asarray(P, float) - tcam) @ Rcam; z = pc[:, 2]; fx, fy, cx, cy = intr
    return np.c_[fx * pc[:, 0] / np.maximum(z, 1e-6) + cx, fy * pc[:, 1] / np.maximum(z, 1e-6) + cy], z


def add_capsule(scene, p0, p1, width, rgba):
    if scene.ngeom >= scene.maxgeom: return
    g = scene.geoms[scene.ngeom]; mujoco.mjv_initGeom(g, int(mujoco.mjtGeom.mjGEOM_CAPSULE), np.zeros(3), np.zeros(3), np.zeros(9), np.array(rgba, np.float32))
    mujoco.mjv_connector(g, int(mujoco.mjtGeom.mjGEOM_CAPSULE), width, np.asarray(p0, float), np.asarray(p1, float)); g.emission = 0.6; scene.ngeom += 1


def add_sphere(scene, p, rad, rgba):
    if scene.ngeom >= scene.maxgeom: return
    g = scene.geoms[scene.ngeom]; mujoco.mjv_initGeom(g, int(mujoco.mjtGeom.mjGEOM_SPHERE), np.array([rad, 0, 0]), np.asarray(p, float), np.eye(3).flatten(), np.array(rgba, np.float32)); g.emission = 0.8; scene.ngeom += 1


# ------------------------------------------------------------------------------------------------ timeline from the events
class Timeline:
    def __init__(self, run, speed_drive=6.0, speed_stow=3.0, hold_ratio=6.0, speed_scan=2.0):
        self.speed_scan = speed_scan
        d = json.load(open(os.path.join(run, "events.json"))); self.res = d["result"]; ev = list(d["events"])
        for s in d["mission_log"]: ev.append(dict(t=s["t"], kind="state", name=s["state"], **{k: v for k, v in s.items() if k in ("target",)}))
        self.ev = sorted(ev, key=lambda e: e["t"]); E = self.ev
        self.t0 = next(e["t"] for e in E if e["kind"] == "start"); res = [e for e in E if e["kind"] == "result"]; self.t_end = (res[-1]["t"] if res else E[-1]["t"]) + 4.5
        moves = [e for e in E if e["kind"] in ("move_start", "state")]; self.spans = []
        for c in [e for e in E if e["kind"] == "capture"]:
            nm = next((m["t"] for m in moves if m["t"] > c["t"] + 1e-6), self.t_end)
            if nm - c["t"] > 0.8: self.spans.append((c["t"], nm))
        sh = [e["t"] for e in E if e["kind"] == "state" and e.get("name") == "ActuateShear"]; self.slow = (sh[0] - 0.2, sh[0] + 2.2) if sh else None      # cut + leaf fall in slow motion
        self.speed = lambda t: (0.4 if self.slow and self.slow[0] <= t < self.slow[1] else self._speed(t, speed_drive, speed_stow)); self.hold_ratio = hold_ratio

    def _speed(self, t, sd, ss):
        last = [e for e in self.ev if e["kind"] == "move_start" and e["t"] <= t]
        if not last: return 1.0
        m = last[-1]
        if m.get("what") == "drive": return sd if not any(e["kind"] == "at_stop" and m["t"] < e["t"] <= t for e in self.ev) else 1.0
        if m.get("what") == "arm" and "stow before" in str(m.get("label")): return ss
        if m.get("what") in ("arm", "move") and not any(e["kind"] == "selected" and e["t"] <= t for e in self.ev): return self.speed_scan      # scan-phase arm moves
        return 1.0

    def frames(self):
        """yield (ts_state, ts_display, frozen, info) at FPS."""
        out = []; t = self.t0; sp = list(self.spans); i = 0
        while t < self.t_end:
            while i < len(sp) and sp[i][1] <= t: i += 1
            if i < len(sp) and sp[i][0] <= t < sp[i][1]:                                      # compressed computation pause
                a, b = sp[i]; shown = float(np.clip((b - a) / self.hold_ratio, 1.0, 2.5)); n = int(round(shown * FPS))
                for k in range(n): out.append((a, a + (b - a) * (k + 0.5) / n, True, dict(span=(a, b), shown=shown)))
                t = b; i += 1; continue
            s = self.speed(t); out.append((t, t, False, dict(speed=s))); t += s / FPS
        return out

    # ---- state at a display time
    def last(self, ts, kinds):
        r = None
        for e in self.ev:
            if e["t"] <= ts + 1e-9 and e["kind"] in kinds: r = e
        return r

    def phase(self, ts):
        """(step index, title, detail) for a display time."""
        E = [e for e in self.ev if e["t"] <= ts + 1e-9]; k = lambda kind: [e for e in E if e["kind"] == kind]
        sel = k("selected"); nb = k("nbv_view"); fits = k("nbv_fit"); st = [e["name"] for e in k("state")]; res = k("result"); cc = k("cut_choice"); rl = k("relook_view")
        if res: return 11, "Result", self.result_text()
        if "RetractToSafe" in st: return 10, "Cut done: the arm retracts", "The leaf is released and falls."
        if "ActuateShear" in st: return 10, "Cut: the shear closes through the petiole", "Physics: jaws close with the real shear force (20 N)."
        if "CartesianApproach" in st: return 9, "Approach: 30 mm straight line to the cut point", "No visual servoing yet (stage 2)."
        if "MoveToPreCut" in st or rl: return 8, "Pre-cut re-look, 30 mm before the cut", self.relook_text(k)
        if cc: return 7, "Choose the cut point on the petiole", self.cut_text(cc[-1])
        if nb:
            n = nb[-1]["it"] + 1; v = nb[-1]["view"]
            if fits and fits[-1]["it"] == nb[-1]["it"]: f = fits[-1]; return 6, f"Next-best view {n}: petiole fitted", f"{f['n']} petiole points, {100 * f['length']:.1f} cm of petiole visible"
            if k("capture") and k("capture")[-1]["t"] > nb[-1]["t"]: return 6, f"Next-best view {n}: image taken", "Fitting the stem and the petiole to the depth points."
            return 6, f"Next-best view {n}: moving the arm", f"Camera pitch {v['pitch_deg']:.0f} deg, {100 * v['standoff']:.0f} cm from the leaf."
        if sel: return 5, "Plan a side view: height + tilt of the camera", "Search over lift, tilt, distance, side; arm collision-checked."
        if k("scan_candidates"):
            c = self.chosen(k("scan_candidates")[-1]); return 4, "Fit the stem and the petiole from depth", ("Candidate: " + ", ".join(c["classes"]) if c else "Rule Q4 picks the diseased leaf.")
        if k("detect"): return 2, "YOLO finds the leaves and their disease class", f"{len(k('detect')[-1]['dets'])} detections in this view."
        if k("at_stop") or k("capture"): return 1, "Scan the row from this stop", "The camera looks at the plant row."
        return 0, "Drive along the aisle to the work stop", "Wheels and steering run under physics control."

    def chosen(self, e):
        nom = next((x for x in self.ev if x["kind"] == "fused"), None)
        if not nom: return None
        c = [c for c in e["cands"] if c.get("not_healthy") and c.get("coarse_cut") and np.linalg.norm(np.array(c["centre"]) - np.array(nom["nominal"])) < 0.15]
        return min(c, key=lambda c: np.linalg.norm(np.array(c["centre"]) - np.array(nom["nominal"]))) if c else None

    def cut_text(self, e):
        j = np.array(e["junction"]); c = np.array(e["C2"]); st = np.array(e["stem_xy"]); h = float(np.linalg.norm(c[:2] - st))
        return f"{100 * e['d']:.1f} cm along the petiole, {1000 * h:.0f} mm from the stem (limit 26), {e['inliers']} points"

    def relook_text(self, k):
        f = k("final_cut"); return "Local petiole fit near the cut point, kept if it agrees." if not f else "Final cut point fixed from the second look."

    def result_text(self):
        r = [e for e in self.ev if e["kind"] == "result"][-1]; return f"Physical result: {r.get('status')}"

    def done_steps(self, ts):
        E = [e for e in self.ev if e["t"] <= ts + 1e-9]; kinds = {e["kind"] for e in E}; st = {e.get("name") for e in E if e["kind"] == "state"}; d = set()
        if "move_start" in kinds: d.add(0)
        if "at_stop" in kinds: d.update({0, 1})
        if "detect" in kinds: d.add(2)
        if "scan_candidates" in kinds: d.update({3, 4})
        if "selected" in kinds: d.update({3, 4, 5})
        if "nbv_fit" in kinds: d.add(6)
        if "cut_choice" in kinds: d.update({6, 7})
        if "relook_view" in kinds: d.add(7)
        if "MoveToPreCut" in st: d.add(8)
        if "final_cut" in kinds: d.add(8)
        if "CartesianApproach" in st: d.add(9)
        if "ActuateShear" in st: d.add(10)
        if "result" in kinds: d.update({10, 11})
        return d


# ------------------------------------------------------------------------------------------------ renderer
class Demo:
    def __init__(self, mjcf, run, leaf, args):
        self.TL = Timeline(run, args["speed_drive"], args["speed_stow"], args["hold_ratio"], args["speed_scan"]); self.h, self.T, self.Q = load_record(os.path.join(run, "rec"))
        self.man = json.load(open(os.path.splitext(mjcf)[0] + ".aisle.json")); self.tg = [t for a in self.man["areas"] for s in ("left", "right") for t in a["sides"][s] if t["id"] == leaf][0]; self.leaf = leaf
        self.mir = MirrorModel(mjcf); m = self.mir.model
        names = [mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, i) or "" for i in range(m.njnt)]
        assert [j["name"] for j in self.h["joints"]] == names and m.nq == self.h["nq"], "mirror MJCF and physics model differ"
        m.vis.global_.offwidth = max(m.vis.global_.offwidth, 640); m.vis.global_.offheight = max(m.vis.global_.offheight, 540)
        self.ov = mujoco.Renderer(m, 540, 640); self.cam = mujoco.MjvCamera(); self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        fy = (self.mir.size[1] / 2) / math.tan(math.radians(float(m.cam_fovy[self.mir.cam_id])) / 2); self.intr = (fy, fy, self.mir.size[0] / 2, self.mir.size[1] / 2)
        self.az, self.el, self.dscale = args["azimuth"], args["elevation"], args["dist"]; self.look = None; self.dist = None; self.wrist_cache = {}; self.clock_pt = np.array(self.tg["petiole_base_world"], float)

    def state(self, ts):
        i = int(np.clip(np.searchsorted(self.T, ts), 0, len(self.T) - 1)); self.mir.data.qpos[:] = self.Q[i]; self.mir.update(); return i

    def overview(self, ts, geom, phase_step):
        R, tc = self.mir.camera_pose(); leaf = self.mir.body_world(self.tg["leaf_body"], [0, 0, 0])             # follows the leaf body (it falls after the cut)
        tgt = tc if phase_step <= 1 else 0.5 * (tc + leaf)                                                      # drive + scan: the robot; later: the arm and the leaf
        far = phase_step <= 1; dist = self.dscale * (1.0 if far else (0.45 if phase_step >= 8 else 0.7))
        if self.look is None: self.look, self.dist = tgt.copy(), dist
        self.look += 0.15 * (tgt - self.look); self.dist += 0.06 * (dist - self.dist)
        el = self.el if phase_step < 9 else -45.0; self.cur_el = el if getattr(self, "cur_el", None) is None else self.cur_el + 0.08 * (el - self.cur_el)          # steeper look-down for the cut
        self.cam.lookat[:] = self.look; self.cam.distance = self.dist; self.cam.azimuth = self.az; self.cam.elevation = self.cur_el
        self.ov.update_scene(self.mir.data, camera=self.cam); sc = self.ov.scene
        if phase_step >= 9: add_sphere(sc, leaf, 0.018, (*[c / 255 for c in RED], 1))                  # red marker on the diseased leaf: follow it while it falls
        if geom:
            sx, sy = geom["stem_xy"]; add_capsule(sc, [sx, sy, geom["J"][2] - 0.10], [sx, sy, geom["J"][2] + 0.10], 0.004, (*[c / 255 for c in BLUE], 1))
            if geom.get("J") is not None and geom.get("d") is not None:
                J = np.array(geom["J"]); d = np.array(geom["d"]); add_capsule(sc, J, J + 0.09 * d, 0.0025, (*[c / 255 for c in GREEN], 1))
            if geom.get("cut") is not None: add_sphere(sc, geom["cut"], 0.007, (*[c / 255 for c in AMBER], 1))
        return Image.fromarray(self.ov.render().copy())

    def wrist(self, key):
        if key not in self.wrist_cache:
            if len(self.wrist_cache) > 6: self.wrist_cache.clear()
            self.wrist_cache[key] = self.mir.render_color()
        return self.wrist_cache[key]

    def geom_at(self, ts):
        TL = self.TL; g = None
        for e in TL.ev:
            if e["t"] > ts + 1e-9: break
            if e["kind"] == "scan_candidates":
                c = TL.chosen(e)
                if c and c.get("junction"): g = dict(stem_xy=c["stem_xy"], J=c["junction"], d=c["petiole_dir"], cut=None)
            elif e["kind"] == "nbv_fit": g = dict(stem_xy=e["stem_xy"], J=e["J"], d=e["d"], cut=None)
            elif e["kind"] == "cut_choice": g = dict(stem_xy=e["stem_xy"], J=e["junction"], d=e["d_avg"], cut=e["cut"])
            elif e["kind"] == "final_cut" and g: g = dict(g, cut=e["cut"])
        return g

    def draw_wrist(self, img, ts, frozen_cap, geom):
        TL = self.TL; dr = ImageDraw.Draw(img); R, tc = self.mir.camera_pose()
        if frozen_cap is not None:                                                                     # YOLO boxes of the capture this hold belongs to
            det = [e for e in TL.ev if e["kind"] == "detect" and e["t"] >= frozen_cap - 1e-6 and e["t"] <= ts + 1e-9]
            if det:
                sc = [e for e in TL.ev if e["kind"] == "scan_candidates" and e["t"] >= det[0]["t"] and e["t"] <= ts + 1e-9]; sel = TL.chosen(sc[0]) if sc else None
                for dt in det[0]["dets"]:
                    x1, y1, x2, y2 = dt["box"]; col = GREEN if dt["cls"] == "Healthy" else RED
                    dr.rectangle([x1, y1, x2, y2], outline=col, width=3); label = f"{dt['cls'].replace('_', ' ')} {dt['score']:.2f}"; w = dr.textlength(label, font=F["lab"])
                    dr.rectangle([x1, max(y1 - 24, 0), x1 + w + 8, max(y1 - 24, 0) + 24], fill=col); dr.text((x1 + 4, max(y1 - 24, 0) + 1), label, font=F["lab"], fill=(255, 255, 255))
                if sel:
                    for b in sel["boxes"]: dr.rectangle([b[0] - 4, b[1] - 4, b[2] + 4, b[3] + 4], outline=AMBER, width=5)
                    b = sel["boxes"][0]; dr.text((b[0] + 4, min(b[3] + 6, 330)), "SELECTED", font=F["lab"], fill=AMBER)
        if geom:
            sx, sy = geom["stem_xy"]; z0 = geom["J"][2]; pts = np.array([[sx, sy, z0 - 0.10], [sx, sy, z0 + 0.10]]); uv, z = project(R, tc, self.intr, pts)
            if (z > 0.03).all(): dr.line([tuple(uv[0]), tuple(uv[1])], fill=BLUE, width=4)
            J = np.array(geom["J"]); d = np.array(geom["d"]); uv, z = project(R, tc, self.intr, np.array([J + t * d for t in np.linspace(0, 0.09, 8)]))
            if (z > 0.03).all(): dr.line([tuple(p) for p in uv], fill=GREEN, width=4)
            if geom.get("cut") is not None:
                uv, z = project(R, tc, self.intr, [geom["cut"]])
                if z[0] > 0.03: u, v = uv[0]; dr.ellipse([u - 10, v - 10, u + 10, v + 10], outline=AMBER, width=4); dr.line([(u - 16, v), (u + 16, v)], fill=AMBER, width=3); dr.line([(u, v - 16), (u, v + 16)], fill=AMBER, width=3)

    def compose(self, ts_state, ts_disp, frozen, info, k):
        TL = self.TL; self.state(ts_state); step, title, detail = TL.phase(ts_disp); geom = self.geom_at(ts_disp)
        ov = self.overview(ts_disp, geom, step); key = round(ts_state, 3); wr = Image.fromarray(self.wrist(key).copy()); cap_t = info["span"][0] if frozen else None
        self.draw_wrist(wr, ts_disp, cap_t, geom)
        im = Image.new("RGB", (W, H), (244, 241, 234)); dr = ImageDraw.Draw(im); im.paste(ov, (0, 52)); im.paste(wr, (640, 52))
        dr.rectangle([0, 0, W, 52], fill=(255, 255, 255)); dr.text((14, 10), f"Robot trims one diseased leaf: detection to cut ({self.leaf})", font=F["t"], fill=TITLE)
        sim = f"sim {ts_disp - TL.t0:6.1f} s"; dr.text((W - 14 - dr.textlength(sim, font=F["clock"]), 14), sim, font=F["clock"], fill=TITLE)
        for x0, txt in ((640, "Wrist camera D405"), (0, "Overview")): dr.rectangle([x0, 52, x0 + dr.textlength(txt, font=F["lab"]) + 24, 80], fill=TITLE); dr.text((x0 + 12, 55), txt, font=F["lab"], fill=(255, 255, 255))
        done = TL.done_steps(ts_disp)                                                                  # step checklist (two columns)
        dr.rectangle([640, 412, W, 592], fill=(255, 255, 255))
        for i, name in enumerate(STEPS):
            col, row = divmod(i, 6); x = 652 + col * 316; y = 416 + row * 29; cur = i == step; dn = i in done
            dr.ellipse([x, y + 5, x + 16, y + 21], fill=(AMBER if cur else (GREEN if dn else (200, 200, 200)))); dr.text((x + 26, y), f"{i + 1}. {name}", font=F["sb"] if cur else F["s"], fill=TITLE if (cur or dn) else (120, 120, 120))
        if step == 11 and self.final_check() and TL.last(ts_disp, ("result",)): title, detail = self.final_check()                                 # final check against the ground truth
        dr.rectangle([0, 592, W, 682], fill=TITLE); dr.text((16, 596), title, font=F["c1"], fill=(255, 255, 255)); dr.text((16, 634), detail[:80], font=F["c2"], fill=(220, 235, 225))
        badge = None
        if frozen: badge = f"computing {info['span'][1] - info['span'][0]:.0f} s -> shown {info['shown']:.1f} s"
        elif info.get("speed", 1) > 1.01: badge = f"time-lapse x{info['speed']:.0f}"
        elif info.get("speed", 1) < 0.99: badge = f"slow motion x{info['speed']:.1f}"
        if badge: w = dr.textlength(badge, font=F["badge"]); dr.rectangle([W - w - 30, 600, W - 10, 634], fill=AMBER); dr.text((W - w - 20, 603), badge, font=F["badge"], fill=TITLE)
        dr.rectangle([0, 682, W, H], fill=(230, 226, 216)); dr.text((14, 690), "Stage-1 pipeline  |  ideal depth (no sensor noise)  |  no visual servoing yet  |  physics: real controllers + shear plugin", font=F["foot"], fill=TITLE)
        return im

    def final_check(self):
        if hasattr(self, "_fc"): return self._fc
        fc = [e for e in self.TL.ev if e["kind"] == "final_cut"]; res = [e for e in self.TL.ev if e["kind"] == "result"]
        if not fc or not res: self._fc = None; return None
        cut = np.array(fc[-1]["cut"]); b = np.array(self.tg["petiole_base_world"]); d = np.array(self.tg["petiole_dir_world"]); ref = b + fc[-1]["d_chosen"] * d
        v = cut - b; perp = float(np.linalg.norm(v - (v @ d) * d)); fell = res[-1].get("z_before") is not None and res[-1].get("z_after") is not None and res[-1]["z_before"] - res[-1]["z_after"] >= 0.10
        hs = 1000 * float(np.linalg.norm(cut[:2] - np.array(self.tg["stem_xy_world"]))); drop = 100 * (res[-1]["z_before"] - res[-1]["z_after"]) if res[-1].get("z_before") is not None else 0
        self._fc = (f"Result: the shear cut the petiole, the leaf fell {drop:.0f} cm" if fell else "Result: leaf did not fall (cut not confirmed)",
                    f"Check: cut point {1000 * perp:.1f} mm from the petiole axis, {hs:.0f} mm from the stem (limit 26)")
        return self._fc


def encode(frames_iter, out, size=(W, H)):
    enc = ["-c:v", "h264_nvenc", "-preset", "p4", "-rc", "vbr", "-cq", "23", "-b:v", "0"]
    for codec in (enc, ["-c:v", "libx264", "-preset", "veryfast", "-threads", "2", "-crf", "23"]):
        cmd = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{size[0]}x{size[1]}", "-r", str(FPS), "-i", "-", *codec, "-pix_fmt", "yuv420p", "-movflags", "+faststart", out]
        p = subprocess.Popen(cmd, stdin=subprocess.PIPE, stderr=subprocess.PIPE)
        try:
            for im in frames_iter(): p.stdin.write(im.tobytes())
            p.stdin.close(); err = p.stderr.read().decode(); p.wait()
            if p.returncode == 0: return codec[1]
            print("encoder failed:", err[:300])
        except BrokenPipeError: print("encoder broke:", p.stderr.read().decode()[:300])
        if codec is not enc: break
    return None


def main():
    a = sys.argv[1:]; mjcf, run, out = a[0], a[1], a[2]; leaf = a[a.index("--leaf") + 1] if "--leaf" in a else "a2_L1"
    opt = dict(speed_drive=float(a[a.index("--speed-drive") + 1]) if "--speed-drive" in a else 6.0, speed_stow=float(a[a.index("--speed-stow") + 1]) if "--speed-stow" in a else 3.0,
               hold_ratio=6.0, speed_scan=float(a[a.index("--speed-scan") + 1]) if "--speed-scan" in a else 2.0, azimuth=float(a[a.index("--az") + 1]) if "--az" in a else -35.0, elevation=float(a[a.index("--el") + 1]) if "--el" in a else -25.0, dist=float(a[a.index("--dist") + 1]) if "--dist" in a else 1.6)
    D = Demo(mjcf, run, leaf, opt); fr = D.TL.frames(); print(f"{len(fr)} frames = {len(fr) / FPS:.1f} s of video, sim span {D.TL.t_end - D.TL.t0:.1f} s, {len(D.TL.spans)} compressed pauses", flush=True)
    if "--preview" in a:                                                                              # single frames at given display times (JPEG) for checking
        os.makedirs(out, exist_ok=True)
        for t in [float(x) for x in a[a.index("--preview") + 1].split(",")]:
            k = min(range(len(fr)), key=lambda i: abs(fr[i][1] - (D.TL.t0 + t))); D.look = None
            for kk in range(max(0, k - 20), k + 1): im = D.compose(*fr[kk], kk)
            im.save(os.path.join(out, f"frame_{t:06.1f}.jpg"), quality=88)
        return
    def gen():
        t0 = time.time()
        for k, f in enumerate(fr):
            yield D.compose(*f, k)
            if k % 300 == 0: print(f"frame {k}/{len(fr)} {time.time() - t0:.0f} s", flush=True)
    print("encoder:", encode(gen, out)); print("size MB", os.path.getsize(out) / 1e6)


if __name__ == "__main__":
    main()
