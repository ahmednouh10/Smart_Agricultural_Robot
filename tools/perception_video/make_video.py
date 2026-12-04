#!/usr/bin/env python3
"""Demonstration video: perception for the greenhouse leaf-cutting robot (problems, methods, what each solved and failed, and why).

1280x720, 30 fps, H.264, no audio. Frames are generated in Python and streamed into ffmpeg (h264_nvenc); NO frame image is ever written to disk.
Every number in the video is read from the result files / saved frames / the MuJoCo model (pv_data.py) - none is typed here.
Rendering on the NVIDIA GPU (MuJoCo EGL), YOLO on CUDA. Thermal rules: start at CPU <= 65 C, pause at >= 78 C, resume <= 65 C.

  nice -n 19 ~/venvs/yolo/bin/python tools/perception_video/make_video.py OUT.mp4
  ... --stills DIR  CH:T[,CH:T...]   save a few JPEG stills (chapter number : seconds inside the chapter) instead of the video (for layout checks)
"""
import json
import math
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.environ.setdefault("OMP_NUM_THREADS", "2")
os.environ.setdefault("MKL_NUM_THREADS", "2")
import vlib as V                                    # noqa: E402
from vlib import *                                  # noqa: E402,F401
import pv_data as D                                 # noqa: E402
import pv_world as PW                               # noqa: E402  (selects NVIDIA EGL before mujoco is imported)

import cv2                                          # noqa: E402
import numpy as np                                  # noqa: E402
from PIL import Image                               # noqa: E402

XFADE = 0.4
CARD = 1.4


# =============================================================================================================== chapter base
def cap_schedule(caps, avail):
    """Caption times: reading time 0.9 s + 0.22 s per word (about 3 s per line of 10 words), stretched to fill the chapter."""
    need = [0.9 + 0.22 * len(c.split()) for c in caps]; tot = sum(need); k = avail / tot
    if k < 0.9: print(f"  [warn] captions need {tot:.1f} s but only {avail:.1f} s are available (x{k:.2f})")
    t, out = 0.0, []
    for n in need: out.append((t, t + n * k)); t += n * k
    return out


class Chap:
    num = 0; title = ""; sub = ""; dur = 10.0; has_caption = True; card = True

    def __init__(self, ctx): self.c = ctx; self.caps = []; self.sched = []

    def setup(self): pass

    def set_caps(self, caps):
        self.caps = caps; self.sched = cap_schedule(caps, self.dur - (CARD if self.card else 0))
        for c in caps:
            n = len(wrap(c, 32, False, W - 100))
            if n > 2: print(f"  [warn] ch{self.num}: caption needs {n} lines: {c[:60]}...")

    def cap_t(self, i): return self.sched[i][0] if i < len(self.sched) else 1e9

    def draw(self, im, tc): pass

    # ----------------------------------------------------------------------------------------- composition
    def header(self, im):
        d = ImageDraw.Draw(im); d.rectangle([0, 0, W, HEADER_H], fill=GREEN_D)
        nw = text_w(f"{self.num}", 30, True); text(im, (24, 13), f"{self.num}", 30, WHITE, True); text(im, (24 + nw + 16, 15), self.title, 28, WHITE, True)
        n = 12; x0 = W - 24 - n * 22
        for i in range(n): d.ellipse([x0 + i * 22, 24, x0 + i * 22 + 11, 35], fill=WHITE if i + 1 == self.num else (80, 118, 98))

    def card_frame(self, t):
        im = Image.new("RGB", (W, H), GREEN_D); a = prog(t, 0.0, 0.5); lines = wrap(self.title, 60, True, 1060); y0 = 360 - (len(lines) * 76 + 120) // 2
        fade_text(im, (110, y0), f"Chapter {self.num} of 12", a, size=30, fill=(150, 200, 170), bold=True)
        for i, ln in enumerate(lines): fade_text(im, (110, y0 + 52 + 76 * i), ln, a, size=60, fill=WHITE, bold=True)
        y = y0 + 52 + 76 * len(lines)
        fade_text(im, (110, y + 12), self.sub, prog(t, 0.2, 0.5), size=32, fill=(205, 230, 214), maxw=1060)
        return im

    def caption(self, im, tc):
        d = ImageDraw.Draw(im); d.rectangle([0, H - CAP_H, W, H], fill=GREEN_D)
        for c, (a, b) in zip(self.caps, self.sched):
            if a <= tc < b + 0.02:
                alpha = max(0.0, min(1.0, (tc - a) / 0.25, (b - tc) / 0.25))
                lines = wrap(c, 32, False, W - 100); h = len(lines) * 40; y0 = (CAP_H - h) // 2 - 2
                band = Image.new("RGB", (W, CAP_H), GREEN_D); lay = band.copy()
                for j, ln in enumerate(lines): text(lay, (W // 2, y0 + j * 40), ln, 32, WHITE, False, anchor="ma")
                im.paste(Image.blend(band, lay, alpha), (0, H - CAP_H)); break

    def frame(self, t):
        if self.card and t < CARD: return self.card_frame(t)
        tc = t - (CARD if self.card else 0.0); im = Image.new("RGB", (W, H), WHITE)
        self.draw(im, tc)
        if self.has_caption: self.caption(im, tc)
        self.header(im) if self.has_caption else None
        return im


def stat_chip(im, xy, w, label, value, col, size=24):
    d = ImageDraw.Draw(im); x, y = xy
    d.rounded_rectangle([x, y, x + w, y + 44], radius=10, fill=LIGHT, outline=col, width=2)
    text(im, (x + 12, y + 8), label, size, INK); text(im, (x + w - 12, y + 8), value, size, col, True, anchor="ra")


def draw_dets(img, dets, size, box, boxes=True, kpts=True, label=True, kp_r=7, lw=3, ring=None):
    """Overlay detections (pixel coords of an image of `size`) on the panel `img` that shows it at `box` = (x, y, w, h) (letterboxed)."""
    iw, ih = size; bx, by, bw, bh = box; s = min(bw / iw, bh / ih); ox = bx + (bw - iw * s) / 2; oy = by + (bh - ih * s) / 2
    L = Layer(img.width, img.height)
    for d in dets:
        x1, y1, x2, y2 = d["box"]
        if boxes: L.rect((ox + x1 * s, oy + y1 * s, ox + x2 * s, oy + y2 * s), outline=BLUE, width=lw)
        if kpts:
            u, v = ox + d["kpt"][0] * s, oy + d["kpt"][1] * s
            if ring: L.circle((u, v), kp_r + 5 + ring * 6, outline=(255, 255, 255), width=2)
            L.circle((u, v), kp_r + 2, fill=WHITE); L.circle((u, v), kp_r, fill=RED)
    paste(img, L, (0, 0))
    if boxes and label:
        for d in dets:
            x1, y1, x2, y2 = d["box"]; t = f"{d['cls'].split()[0]} {d['score']:.2f}"; tw = text_w(t, 18, True)
            xx, yy = ox + x1 * s, oy + y1 * s - 22
            if yy < by: yy = oy + y1 * s + 2
            ImageDraw.Draw(img).rectangle([xx, yy, xx + tw + 8, yy + 21], fill=BLUE); text(img, (xx + 4, yy + 1), t, 18, WHITE, True)


def depth_colour(dep):
    d = np.clip((dep - 0.07) / (0.50 - 0.07), 0, 1); c = cv2.applyColorMap((255 - d * 255).astype(np.uint8), cv2.COLORMAP_TURBO)[..., ::-1]
    c[(dep <= 0.0) | (dep > 3.0)] = 0; return c


def bar_row(im, x, y, w, h, frac, col, label, value, lim=None, limtext=None, size=24):
    """Horizontal gauge: label left, bar with an optional limit tick, value right."""
    d = ImageDraw.Draw(im); d.rounded_rectangle([x, y, x + w, y + h], radius=h // 2, fill=LIGHT)
    fw = max(0, int(w * min(1.0, frac)))
    if fw > h // 2: d.rounded_rectangle([x, y, x + fw, y + h], radius=h // 2, fill=col)
    elif fw > 1: d.rectangle([x, y, x + fw, y + h], fill=col)
    if lim is not None:
        lx = x + int(w * lim); d.line([lx, y - 8, lx, y + h + 8], fill=INK, width=3)
        if limtext: text(im, (lx, y + h + 10), limtext, 20, INK, anchor="ma")
    text(im, (x, y - 34), label, size, INK, True); text(im, (x + w, y - 34), value, size, col, True, anchor="ra")


# =============================================================================================================== assets
class Ctx: pass


def build_ctx(guard):
    c = Ctx(); c.guard = guard; c.N = D.load_numbers(); N = c.N
    print("[setup] GPU world (MuJoCo EGL) ...", flush=True); c.w = w = PW.World()
    c.gaps, c.rings = D.model_findings(w.m, w.d, w.man)                       # at the home keyframe: leaves at their design pose
    c.fr_rows, c.fr_ex = D.frame_analysis(w.m, w.man, N, c.rings); c.fr = {r["target"]: r for r in c.fr_rows}
    print("[setup] YOLO (best.pt) on CUDA ...", flush=True); c.yolo = D.Yolo(); guard.check(True)
    # ---- real photos
    pv = D.photo_detections(c.yolo, N); c.pv = pv; guard.check(True)
    wm = {}
    for p in sorted(os.listdir(D.EVAL + "/real_photos/input/wikimedia")):
        f = D.EVAL + "/real_photos/input/wikimedia/" + p; im = np.asarray(Image.open(f).convert("RGB")); wm[p] = (im, c.yolo(im))
    top2 = sorted(wm, key=lambda k: -len(wm[k][1]))[:2]
    c.photos = []
    for name in ("Late_blight_1.jpg", "Septoria_leaf_spot_1.jpg"):
        im = np.asarray(Image.open(D.EVAL + "/real_photos/input/plantvillage/" + name).convert("RGB")); c.photos.append((name, im, c.yolo(im)))
    for k in top2: c.photos.append((k, wm[k][0], wm[k][1]))
    # ---- problem 1: old stills / spike / new GPU render
    c.old = {}
    for p in sorted(os.listdir(D.OLD_STILLS)):
        if p.endswith(".png"):
            im = np.asarray(Image.open(D.OLD_STILLS + "/" + p).convert("RGB")); c.old[p] = (im, c.yolo(im))
    c.old_total = sum(len(v[1]) for v in c.old.values()); c.old_n = len(c.old)
    st = w.man["areas"][0]["stop_pose"]; w.pose((st["x"], st["y"], st["yaw"]), w.q_home)
    c.new_img = w.free(960, 540, [st["x"] + 0.3, 0.4, 0.4], 1.0, -80, -20); c.new_dets = c.yolo(c.new_img)
    c.spike_img = np.asarray(Image.open(D.SPIKE).convert("RGB"))
    c.best_rows = N["r"]["best"]["rows"]; c.med_dets = float(np.median([r["n_detections"] for r in c.best_rows]))
    # ---- saved wrist frames through YOLO on CUDA (chapter 3 and 6)
    c.dets = {}
    for tid in ("a1_L2", "a2_R2", "a3_L1"):
        c.dets[tid] = c.yolo(c.fr_ex[tid]["rgb"])
    guard.check(True)
    # ---- multi-stop scan views for every target and the demo leaf of chapter 8
    dxs = list(N["ms_areas"][0]["dx"]) if N["ms_areas"] else [0.0, -0.2, 0.2]
    c.dxs = dxs; c.sv = {tid: w.scan_views(tid, dxs) for tid in w.targets}
    fail1 = [r["target"] for r in N["ob_rows"] if not r["coarse_found"]]
    gain = {t: max(s["angle_deg"] for s in c.sv[t] if s["ok"]) - c.sv[t][0]["angle_deg"] for t in fail1 if all(s["ok"] for s in c.sv[t])}
    c.demo = max(gain, key=gain.get); print(f"[setup] chapter 8 demo leaf: {c.demo} (angles {[round(s['angle_deg'], 1) for s in c.sv[c.demo]]})", flush=True)
    return c


# =============================================================================================================== chapters
class Ch01(Chap):
    num, title, dur, has_caption, card = 1, "", 6.0, False, False

    def frame(self, t):
        im = Image.new("RGB", (W, H), GREEN_D); a = prog(t, 0.2, 0.7)
        L = Layer(W, H); cx, cy = 1000, 360
        stem_x = cx - 170; L.line([(stem_x, 150), (stem_x, 560)], (120, 180, 140), 16)
        L.line([(stem_x, 330), (cx + 40, 300), (cx + 170, 340)], (170, 215, 120), 10)
        for (px, py, rx, ry, ang) in ((cx + 40, 250, 70, 34, -30), (cx + 150, 300, 80, 38, 10), (cx + 20, 380, 74, 34, 40), (cx + 190, 400, 66, 30, 55)):
            pts = [(px + rx * math.cos(u) * math.cos(math.radians(ang)) - ry * math.sin(u) * math.sin(math.radians(ang)),
                    py + rx * math.cos(u) * math.sin(math.radians(ang)) + ry * math.sin(u) * math.cos(math.radians(ang))) for u in np.linspace(0, 2 * math.pi, 40)]
            L.poly(pts, fill=(70, 150, 95, 255))
        pr = 0.5 + 0.5 * math.sin(t * 3.0); cxm, cym = cx - 70, 318
        L.circle((cxm, cym), 34 + 4 * pr, outline=(255, 120, 90, 255), width=4); L.line([(cxm - 50, cym), (cxm + 50, cym)], (255, 120, 90, 255), 3); L.line([(cxm, cym - 50), (cxm, cym + 50)], (255, 120, 90, 255), 3)
        paste(im, L, (0, 0))
        fade_text(im, (90, 190), "Finding the cut point", a, size=64, fill=WHITE, bold=True)
        fade_text(im, (90, 270), "with a camera", prog(t, 0.4, 0.7), size=64, fill=WHITE, bold=True)
        fade_text(im, (90, 380), "what we tried, what worked, what didn't", prog(t, 0.9, 0.7), size=36, fill=(205, 230, 214))
        fade_text(im, (90, 590), "Greenhouse tomato-leaf trimming robot  |  perception with the wrist camera (Intel RealSense D405)", prog(t, 1.4, 0.7), size=22, fill=(150, 200, 170))
        return im


class Ch02(Chap):
    num, title, sub, dur = 2, "The task", "Find a diseased leaf, then cut its stalk", 15.0

    def setup(self):
        c = self.c; j = c.N["jaw_mm"]; self.err = c.N["ms"]["B3"]["median_mm_found"]
        self.set_caps(["In the simulation the robot drives along the aisle, finds a diseased leaf and cuts its stalk (the petiole).",
                       f"The shear only catches the stalk if the cut point is within {j:.2f} mm of it, so the camera must be this precise."])
        self.r1 = V.ClipReader(D.FOOTAGE, 4.0, 6.0, 800, 450); self.r2 = V.ClipReader(D.FOOTAGE, 20.0, 7.6, 800, 450)

    def draw(self, im, tc):
        c = self.c; j = c.N["jaw_mm"]; d = ImageDraw.Draw(im)
        i = int(tc * FPS); fr = self.r1.get(i) if tc < 6.0 else self.r2.get(int(round((tc - 6.0) * FPS)))
        if fr is None: fr = np.zeros((450, 800, 3), np.uint8)
        im.paste(np_to_pil(fr), (24, 76)); d.rectangle([24, 76, 824, 526], outline=GREEN_D, width=3)
        lab = "Simulation footage: the robot drives in" if tc < 6.0 else "Simulation footage: the arm reaches a diseased leaf"
        d.rounded_rectangle([34, 86, 34 + text_w(lab, 22, True) + 20, 118], radius=8, fill=GREEN_D); text(im, (44, 89), lab, 22, WHITE, True)
        # right panel: jaw capture region, to scale (30 px per mm)
        x0, x1 = 850, 1256; text(im, (x0, 76), "The shear jaws, to scale", 24, INK, True)
        L = Layer(x1 - x0, 400); S = 30.0; cxm, cym = 203, 170; pd = c.N["petiole_d_mm"]
        L.rect((cxm - j * S, 20, cxm + j * S, 320), fill=(46, 125, 79, 50)); L.line([(cxm - j * S, 20), (cxm - j * S, 320)], GREEN, 3); L.line([(cxm + j * S, 20), (cxm + j * S, 320)], GREEN, 3)
        L.circle((cxm, cym), pd / 2 * S, fill=(150, 170, 90, 255), outline=(90, 110, 50, 255), width=3)
        a = prog(tc, self.cap_t(1) + 0.6, 1.5); b = prog(tc, self.cap_t(1) + 4.6, 1.5); off = lerp(lerp(0, self.err, a), 1.5, b)
        ok = abs(off) <= j; col = GREEN if ok else RED; ax = cxm + off * S
        L.line([(ax - 18, cym - 18), (ax + 18, cym + 18)], col, 5); L.line([(ax - 18, cym + 18), (ax + 18, cym - 18)], col, 5)
        L.arrow((cxm, 342), (cxm + j * S - 2, 342), GREEN, 3, 10); L.arrow((cxm, 342), (cxm - j * S + 2, 342), GREEN, 3, 10)
        paste(im, L, (x0, 150))
        text(im, (x0 + cxm, 150 + 354), f"\u00b1{j:.2f} mm: the capture region", 22, GREEN, True, anchor="ma")
        text(im, (x0 + cxm, 150 + 384), f"(olive circle: the stalk, {pd:.1f} mm thick)", 18, GREY, anchor="ma")
        if tc > self.cap_t(1) + 0.5:
            text(im, (x0, 76 + 34), f"cut point {abs(off):.1f} mm off: " + ("captured" if ok else "MISS"), 24, col, True)
            if a >= 1 and b < 0.05: text(im, (x0, 76 + 66), f"(today's typical error: {self.err:.1f} mm)", 20, GREY)


class Ch03(Chap):
    num, title, sub, dur = 3, "The perception chain", "From a camera picture to a cut point for the arm", 15.0

    def setup(self):
        c = self.c; self.set_caps(["The wrist camera (RealSense D405) gives a colour and a depth picture.",
                                   "YOLO finds diseased leaves. Its model, best.pt, comes from the AI team and is fixed.",
                                   "Depth turns pixels into 3-D points, giving the cut point on the stalk.",
                                   "The arm moves the shear there."])
        tid = "a1_L2"; e = c.fr_ex[tid]; rgb = e["rgb"]; z = np.load(f"{D.FR}/{tid}_best.npz"); depth = z["depth"]
        pw = 188; ph = 106; self.th = []
        self.th.append(Image.fromarray(rgb).resize((pw, ph), Image.LANCZOS))
        t2 = Image.fromarray(rgb).copy(); draw_dets(t2, c.dets[tid], (640, 360), (0, 0, 640, 360), label=False, kp_r=8, lw=4); self.th.append(t2.resize((pw, ph), Image.LANCZOS))
        self.th.append(np_to_pil(depth_colour(depth)).resize((pw, ph), Image.NEAREST))
        # cut point estimate (option B, 3 stops, from the result file) projected into this frame
        est = [x for x in json.load(open(D.RES + "/optionb_ms_estimates.json"))["estimates"] if x["id"] == tid][0]
        cut_true = np.array(e["x"]["cut_point_world"]); cands = [k for k in est["candidates"] if "coarse_cut" in k]
        k = min(cands, key=lambda k: np.linalg.norm(np.array(k["coarse_cut"]) - cut_true)); uv, zz = D.project(e["R"], e["t"], np.array(k["coarse_cut"]))
        t4 = Image.fromarray(rgb).copy(); L = Layer(640, 360); u, v = uv[0]
        L.line([(u - 22, v - 22), (u + 22, v + 22)], (255, 255, 255, 255), 14); L.line([(u - 22, v + 22), (u + 22, v - 22)], (255, 255, 255, 255), 14)
        L.line([(u - 20, v - 20), (u + 20, v + 20)], (210, 69, 43, 255), 8); L.line([(u - 20, v + 20), (u + 20, v - 20)], (210, 69, 43, 255), 8); paste(t4, L, (0, 0)); self.th.append(t4.resize((pw, ph), Image.LANCZOS))
        w = c.w; sv = c.sv[tid][0]; w.pose((sv["stop"]["x"], sv["stop"]["y"], sv["stop"]["yaw"]), sv["q"])
        ov = w.free(380, 214, [sv["stop"]["x"], -0.1, 0.45], 2.2, 90, -30); self.th.append(Image.fromarray(ov).resize((pw, ph), Image.LANCZOS))
        self.names = [("1  Camera", "colour + depth from the wrist camera"), ("2  YOLO", "finds diseased leaves (model fixed)"), ("3  3-D points", "depth gives distance to every pixel"),
                      ("4  Cut point", "the spot on the stalk to cut"), ("5  Arm", "moves the shear there")]
        self.when = [0.3, self.cap_t(1) + 0.3, self.cap_t(2) + 0.2, self.cap_t(2) + 1.6, self.cap_t(3) + 0.1]

    def draw(self, im, tc):
        d = ImageDraw.Draw(im); bw, gap = 214, 38; x0 = (W - (5 * bw + 4 * gap)) // 2; y0 = 120
        for i in range(5):
            a = prog(tc, self.when[i], 0.5)
            if a <= 0: continue
            x = x0 + i * (bw + gap); dy = int((1 - a) * 24); y = y0 + dy
            card = Image.new("RGB", (bw, 330), WHITE); cd = ImageDraw.Draw(card)
            cd.rounded_rectangle([0, 0, bw - 1, 329], radius=14, fill=LIGHT, outline=GREEN if i != 1 else BLUE, width=3)
            text(card, (14, 12), self.names[i][0], 26, GREEN_D, True); card.paste(self.th[i], (13, 56)); cd.rectangle([13, 56, 13 + 188, 56 + 106], outline=GREY, width=1)
            text(card, (14, 178), self.names[i][1], 21, INK, maxw=bw - 28)
            if i == 1:
                Lk = Layer(60, 30); Lk.rect((8, 12, 28, 28), fill=BLUE, radius=3); Lk.d.arc([10 * 2, 2 * 2, 26 * 2, 22 * 2], 180, 360, fill=BLUE, width=6); paste(card, Lk, (14, 262))
                text(card, (50, 264), "fixed, AI team", 20, BLUE, True)
            if a < 1: card = Image.blend(Image.new("RGB", card.size, WHITE), card, a)
            im.paste(card, (x, y))
            if i > 0:
                p = prog(tc, self.when[i] - 0.25, 0.4); L = Layer(gap + 10, 40); L.arrow((2, 20), (2 + (gap + 6) * p, 20), GREEN, 4, 12); paste(im, L, (x - gap - 4, y + 100))
        if tc > self.when[4] + 1.2:
            text(im, (W // 2, 500), "camera picture  >  detector  >  3-D points  >  cut point  >  arm", 26, GREEN_D, True, anchor="ma")


class Ch04(Chap):
    num, title, sub, dur = 4, "What the model is", "best.pt from the AI team, tried on real photos", 20.0

    def setup(self):
        c = self.c; self.set_caps(["The model draws a box around every diseased leaf or leaflet it finds.",
                                   "Each box has one red dot, the keypoint: the base of a LEAFLET, one small blade of a leaf.",
                                   "It is not at the petiole, the stalk where the whole leaf joins the stem, which is where we cut.",
                                   f"Disease names are often wrong: only {c.pv['pv_correct']} of {c.pv['pv_n']} right on our real test photos."])
        self.pw, self.ph = 296, 330; self.panels = []
        for name, im, dets in c.photos:
            base = fit(Image.fromarray(im), self.pw, self.ph, bg=LIGHT); self.panels.append((name, base, dets, im.shape[1::-1]))

    def draw(self, im, tc):
        d = ImageDraw.Draw(im); n = len(self.panels); x0 = (W - n * self.pw - (n - 1) * 20) // 2; y0 = 84
        for i, (name, base, dets, size) in enumerate(self.panels):
            a = prog(tc, 0.2 + 0.25 * i, 0.5)
            if a <= 0: continue
            p = base.copy(); box = tc > self.cap_t(0) + 0.4; kp = tc > self.cap_t(1) + 0.4
            if box or kp: draw_dets(p, dets, size, (0, 0, self.pw, self.ph), boxes=box, kpts=kp, label=(len(dets) <= 4), kp_r=6 if len(dets) > 4 else 8, lw=2 if len(dets) > 4 else 3,
                                    ring=(0.5 + 0.5 * math.sin(tc * 4)) if (kp and self.cap_t(2) - 0.2 < tc < self.cap_t(3)) else None)
            if a < 1: p = Image.blend(Image.new("RGB", p.size, WHITE), p, a)
            im.paste(p, (x0 + i * (self.pw + 20), y0)); d.rectangle([x0 + i * (self.pw + 20), y0, x0 + i * (self.pw + 20) + self.pw, y0 + self.ph], outline=GREEN_D, width=2)
            lab = "single leaf photo" if len(dets) <= 2 else f"{len(dets)} leaflets found"
            text(im, (x0 + i * (self.pw + 20), y0 + self.ph + 8), f"real photo: {lab}", 20, GREY)
        # legend
        yl = y0 + self.ph + 56
        if tc > self.cap_t(0) + 0.4:
            d.rectangle([x0, yl + 4, x0 + 34, yl + 28], outline=BLUE, width=3); text(im, (x0 + 44, yl), "box + disease name", 24, INK)
        if tc > self.cap_t(1) + 0.4:
            L = Layer(40, 40); L.circle((20, 20), 11, fill=WHITE); L.circle((20, 20), 9, fill=RED); paste(im, L, (x0 + 360, yl - 6)); text(im, (x0 + 404, yl), "keypoint: base of a leaflet", 24, INK)
        if tc > self.cap_t(3) + 0.3:
            text(im, (x0 + 780, yl), f"names right: {c_ok(self)}", 24, RED, True)


def c_ok(ch): return f"{ch.c.pv['pv_correct']} of {ch.c.pv['pv_n']}"


class Ch05(Chap):
    num, title, sub, dur = 5, "Problem 1: unrealistic leaves", "The model saw almost nothing in our first simulated plants", 15.0

    def setup(self):
        c = self.c; sp = c.N["spike"]; self.set_caps([f"Problem 1: our first simulated leaves looked unreal. On {c.old_n} old pictures the model found {c.old_total} leaf.",
                                                      f"Fix: real leaf photos as textures. In a first test it found {sp[0]} of {sp[1]} leaves.",
                                                      f"Now it finds a median of {c.med_dets:.0f} leaves per camera view. Solved."])
        pw, ph = 380, 214; self.pw, self.ph = pw, ph; old = c.old["area1_left_close.png"]
        self.imgs = [(Image.fromarray(old[0]), old[1], "Old simulated leaves", RED, f"{len(old[1])} detection in this picture"),
                     (Image.fromarray(c.spike_img), None, "Test: real leaf photos as textures", AMBER, f"{sp[0]} of {sp[1]} leaves found"),
                     (Image.fromarray(c.new_img), c.new_dets, "New render: photo-textured leaves (GPU)", GREEN, f"{len(c.new_dets)} detections in this picture")]
        self.pan = []
        for img, dets, lab, col, cnt in self.imgs:
            p = fit(img, pw, ph, bg=LIGHT)
            if dets is not None: draw_dets(p, dets, img.size, (0, 0, pw, ph), label=False, kp_r=5, lw=2)
            self.pan.append((p, lab, col, cnt))

    def draw(self, im, tc):
        d = ImageDraw.Draw(im); x0 = (W - 3 * self.pw - 2 * 42) // 2
        for i, (p, lab, col, cnt) in enumerate(self.pan):
            a = prog(tc, 0.2 + [0.0, self.cap_t(1) - 0.2, self.cap_t(2) - 0.2][i], 0.5)
            if a <= 0: continue
            x = x0 + i * (self.pw + 42); y = 92
            text(im, (x, y), lab, 22, INK, True, maxw=self.pw); pp = p if a >= 1 else Image.blend(Image.new("RGB", p.size, WHITE), p, a)
            im.paste(pp, (x, y + 62)); d.rectangle([x, y + 62, x + self.pw, y + 62 + self.ph], outline=col, width=3)
            text(im, (x, y + 62 + self.ph + 12), cnt, 24, col, True, maxw=self.pw)
            if i > 0:
                L = Layer(44, 40); L.arrow((4, 20), (40, 20), GREEN_D, 4, 12); paste(im, L, (x - 42, y + 62 + self.ph // 2 - 20))
        if tc > self.cap_t(2) + 1.0:
            ic = status_icon("ok", 22); paste(im, ic, (x0, 480)); text(im, (x0 + 56, 482), "Solved: real leaf photos as textures in the simulator", 28, GREEN, True)


def find_row(rows, tid): return next(r for r in rows if r["target"] == tid)


class Ch06(Chap):
    num, title, sub, dur = 6, "Method 1: leaflet points to the cut point", "Find each leaflet's base, fit a line, extend it to the stem", 30.0

    def setup(self):
        c = self.c; N = c.N; p3 = N["p3"]; self.p3 = p3; lim = N["lim"]
        self.set_caps(["Method 1: find each leaflet's base (red dots), fit a line along the stalk, and extend it to the stem.",
                       "Here is the model on a simulated wrist-camera view. The red dots are the points it found.",
                       f"Result: only {p3['matched']} of {p3['visible']} visible leaflets were found ({p3['recall'] * 100:.1f} %). The rule asks for {lim['P3_recall'] * 100:.0f} %.",
                       "Why: inside a plant the model boxes whole leaves, so there are too few leaflet points to fit a line."])
        tid = "a1_L2"; self.tid = tid; self.row = find_row(c.best_rows, tid); e = c.fr_ex[tid]
        self.fw, self.fh = 616, 347; img = Image.fromarray(e["rgb"]).resize((self.fw, self.fh), Image.LANCZOS); draw_dets(img, c.dets[tid], (640, 360), (0, 0, self.fw, self.fh), label=False, kp_r=8, lw=3)
        self.img_a = img; self.img_b = img.resize((496, 279), Image.LANCZOS)

    def idea(self, im, tc):
        t0 = 0.5; L = Layer(596, 440)
        L.rect((40, 20, 64, 430), fill=(*BLUE, 255)); pts = [(64, 260), (180, 230), (300, 205), (420, 190), (540, 185)]
        L.line(pts, (150, 140, 70, 255), 9)
        xs = [150, 235, 320, 410, 500]
        for i, xx in enumerate(xs):
            yy = np.interp(xx, [p[0] for p in pts], [p[1] for p in pts]); sgn = -1 if i % 2 == 0 else 1
            ang = math.radians(sgn * 55); ex, ey = xx + 34 * math.cos(ang) * 1.0, yy + 34 * math.sin(ang) * 1.0
            L.poly([(ex + 50 * math.cos(u) * math.cos(ang) - 22 * math.sin(u) * math.sin(ang), ey + 50 * math.cos(u) * math.sin(ang) + 22 * math.sin(u) * math.cos(ang)) for u in np.linspace(0, 2 * math.pi, 36)], fill=(70, 150, 95, 230))
        k = int(max(0, (tc - t0) / 0.55)); k = min(k, 5)
        for i in range(k):
            xx = xs[i]; yy = np.interp(xx, [p[0] for p in pts], [p[1] for p in pts]); L.circle((xx, yy), 9, fill=WHITE); L.circle((xx, yy), 7, fill=RED)
        if tc > t0 + 5 * 0.55 + 0.2:
            p = prog(tc, t0 + 5 * 0.55 + 0.2, 1.2); x1 = lerp(500, 70, p); yy0 = np.interp(500, [q[0] for q in pts], [q[1] for q in pts]); yy1 = yy0 + (70 - 500) * ((yy0 - np.interp(150, [q[0] for q in pts], [q[1] for q in pts])) / (500 - 150))
            L.line([(500, yy0), (x1, yy0 + (x1 - 500) * ((yy0 - np.interp(150, [q[0] for q in pts], [q[1] for q in pts])) / (500 - 150)))], AMBER, 4, dash=9)
            if p >= 1:
                cx, cy = 90, yy1 - 8; L.line([(cx - 14, cy - 14), (cx + 14, cy + 14)], RED, 6); L.line([(cx - 14, cy + 14), (cx + 14, cy - 14)], RED, 6)
        paste(im, L, (24, 90)); text(im, (30, 70), "the idea (drawing)", 22, GREY)
        if k >= 1: text(im, (40, 546), "red dots: leaflet bases", 22, RED, True)
        if tc > t0 + 5 * 0.55 + 1.4: text(im, (350, 546), "dashed line to the stem: cut point (X)", 22, AMBER, True)

    def draw(self, im, tc):
        c = self.c; N = c.N; lim = N["lim"]; d = ImageDraw.Draw(im); tB = self.cap_t(2)
        if tc < tB:
            self.idea(im, tc)
            a = prog(tc, self.cap_t(1), 0.6)
            if a > 0:
                p = self.img_a if a >= 1 else Image.blend(Image.new("RGB", self.img_a.size, WHITE), self.img_a, a); im.paste(p, (640, 130)); d.rectangle([640, 130, 640 + self.fw, 130 + self.fh], outline=GREEN_D, width=2)
                text(im, (640, 76), "wrist-camera view (simulation)", 22, GREY); text(im, (640, 478), f"the model found {len(c.dets[self.tid])} boxes / dots in this view", 22, INK)
        else:
            im.paste(self.img_b, (760, 150)); d.rectangle([760, 150, 760 + 496, 150 + 279], outline=GREEN_D, width=2); text(im, (760, 100), "the same kind of view", 22, GREY)
            text(im, (760, 440), f"{self.row['n_visible']} true leaflets visible here, {self.row['n_matched']} found", 22, RED, True); text(im, (760, 470), f"{self.row['n_detections']} boxes: mostly whole leaves", 22, INK)
            g = prog(tc, tB, 1.4); p3 = N["p3"]; p5 = N["p5"]; p7 = N["p7_look"]; rl = N["p7_relook"]; x, w = 40, 660
            bar_row(im, x, 140, w, 28, g * p3["recall"], RED, "Leaflets found", f"{p3['recall'] * 100:.1f} %", lim["P3_recall"], f"need {lim['P3_recall'] * 100:.0f} %")
            bar_row(im, x, 270, w, 28, g * p5["marked"] / p5["of"], RED, "Diseased leaves recognised", f"{p5['marked']} of {p5['of']}", lim["P5_n"] / 12, f"need {lim['P5_n']}")
            bar_row(im, x, 400, w, 28, g * rl["n_le_jaw"] / 12, RED, f"Cut points within {N['jaw_mm']:.2f} mm", f"{rl['n_le_jaw']} of 12")
            text(im, (x, 470), f"Cut points estimated at all: {p7['n_with_estimate']} of 12 (median error {p7['median_mm_with_estimate']:.1f} mm)", 22, INK)
            if g >= 1:
                for i, yy in enumerate((110, 240, 370)): paste(im, status_icon("fail", 18), (700 + 0, yy - 4))
        return


class Ch07(Chap):
    num, title, sub, dur = 7, "Method 2: option B, one parking spot", "The model says WHICH leaf; depth geometry says WHERE", 35.0

    def setup(self):
        c = self.c; N = c.N; ob = N["ob"]; lim = N["lim"]; rows = c.fr_rows
        found = [r for r in rows if r["found"]]; miss = [r for r in rows if not r["found"]]
        self.good = max(found, key=lambda r: r["view_deg"])["target"]; self.bad = min([r for r in miss if r["cut_hidden"]], key=lambda r: r["view_deg"])["target"]
        mina = min(r["found"] and r["view_deg"] or 999 for r in rows); nbelow = sum(1 for r in miss if r["view_deg"] < mina)
        self.cutd = c.w.targets[self.good][0]["cut_distance_from_stem"] * 100
        dist_miss = float(np.median([r["cam_dist_m"] for r in miss]))
        self.set_caps(["Method 2: the model only says WHICH leaf is diseased. Depth then fits a cylinder to the main stem and another to that leaf's stalk.",
                       f"The cut point is the point on the stalk's axis, {self.cutd:.0f} cm from the stem.",
                       "The key picture: what the wrist camera really sees. From the side the stalk (red) is clear. Seen end-on, it hides behind leaves.",
                       f"Stalk found for {len(found)} of 12 leaves, all seen at {mina:.0f} degrees or more. {nbelow} of the {len(miss)} misses were seen below that.",
                       f"One spot: {ob['B1']['selected']} of 12 leaves chosen, stalk found {ob['B2']['petiole_found']}, none within {N['jaw_mm']:.2f} mm. Why: end-on views from about {dist_miss:.1f} m."])
        self.ex = {}
        for tid in (self.good, self.bad):
            e = c.fr_ex[tid]; R, t, x = e["R"], e["t"], e["x"]; col = Image.fromarray(e["rgb"]).copy(); L = Layer(640, 360)
            base = np.array(x["petiole_base_world"]); cut = np.array(x["cut_point_world"]); far = cut + 0.5 * (cut - base)
            seg_uv, _ = D.project(R, t, np.stack([base, far])); L.line([tuple(p) for p in seg_uv], (255, 255, 255, 255), 7); L.line([tuple(p) for p in seg_uv], (210, 69, 43, 255), 4)
            cu, _ = D.project(R, t, cut); u, v = cu[0]
            L.line([(u - 16, v - 16), (u + 16, v + 16)], (255, 255, 255, 255), 10); L.line([(u - 16, v + 16), (u + 16, v - 16)], (255, 255, 255, 255), 10)
            L.line([(u - 14, v - 14), (u + 14, v + 14)], (0, 0, 0, 255), 5); L.line([(u - 14, v + 14), (u + 14, v - 14)], (0, 0, 0, 255), 5); paste(col, L, (0, 0))
            mk = Image.fromarray(D.mask_image(e)); L2 = Layer(640, 360); L2.line([(u - 14, v - 14), (u + 14, v + 14)], (0, 0, 0, 255), 5); L2.line([(u - 14, v + 14), (u + 14, v - 14)], (0, 0, 0, 255), 5); paste(mk, L2, (0, 0))
            self.ex[tid] = (col.resize((400, 225), Image.LANCZOS), mk.resize((400, 225), Image.NEAREST))
        self.rows = rows

    def scene(self, im, tc):
        t0 = 0.4; L = Layer(740, 440); stem_x = 120
        L.rect((stem_x - 12, 10, stem_x + 12, 430), fill=(*BLUE, 255)); pts = [(stem_x, 250), (260, 235), (420, 245), (560, 275)]
        L.line(pts, (150, 140, 70, 255), 12)
        for (px, py, ang) in ((300, 195, -50), (385, 295, 50), (480, 205, -50), (545, 310, 50)):
            a_ = math.radians(ang); L.poly([(px + 52 * math.cos(u) * math.cos(a_) - 22 * math.sin(u) * math.sin(a_), py + 52 * math.cos(u) * math.sin(a_) + 22 * math.sin(u) * math.cos(a_)) for u in np.linspace(0, 2 * math.pi, 36)], fill=(70, 150, 95, 220))
        a1 = prog(tc, t0, 0.6)
        if a1 > 0: L.rect((250, 120, 700, 400), outline=(*BLUE, int(255 * a1)), width=4)
        rng = np.random.default_rng(3)
        if tc > t0 + 1.4:
            a = prog(tc, t0 + 1.4, 0.8)
            for k in range(70): L.circle((stem_x + rng.normal(0, 7), 20 + rng.random() * 400), 2.5, fill=(0, 0, 0, int(200 * a)))
            L.rect((stem_x - 20, 10, stem_x + 20, 430), outline=(*SKY, int(255 * a)), width=4)
        if tc > t0 + 2.6:
            a = prog(tc, t0 + 2.6, 0.8)
            for k in range(50):
                xx = 140 + rng.random() * 420; yy = np.interp(xx, [p[0] for p in pts], [p[1] for p in pts]); L.circle((xx, yy + rng.normal(0, 4)), 2.5, fill=(0, 0, 0, int(200 * a)))
            L.poly([(140, 235 - 20), (570, 270 - 18), (570, 270 + 18), (140, 235 + 18)], outline=(*AMBER, int(255 * a)), width=4)
        if tc > t0 + 4.0:
            a = prog(tc, t0 + 4.0, 0.6); sx = stem_x + 12; cxp = sx + 0.32 * (560 - sx)
            cyp = np.interp(cxp, [p[0] for p in pts], [p[1] for p in pts])
            L.arrow((sx, 350), (cxp, 350), (*INK, int(255 * a)), 3, 11); L.arrow((cxp, 350), (sx, 350), (*INK, int(255 * a)), 3, 11)
            L.line([(cxp - 18, cyp - 18), (cxp + 18, cyp + 18)], (*RED, int(255 * a)), 7); L.line([(cxp - 18, cyp + 18), (cxp + 18, cyp - 18)], (*RED, int(255 * a)), 7)
            L.ctext(((sx + cxp) / 2, 380), f"{self.cutd:.0f} cm", 26, INK, True)
        paste(im, L, (24, 90))
        items = [("1", "Model: WHICH leaf is diseased", BLUE, t0), ("2", "Depth: fit the main-stem cylinder", SKY, t0 + 1.4), ("3", "Depth: fit the stalk cylinder", AMBER, t0 + 2.6), ("4", f"Cut point: on the stalk axis, {self.cutd:.0f} cm from the stem", RED, t0 + 4.0)]
        for i, (n, s, col, ts) in enumerate(items):
            a = prog(tc, ts, 0.4)
            if a <= 0: continue
            y = 120 + i * 100; ImageDraw.Draw(im).ellipse([790, y, 830, y + 40], fill=col); text(im, (810, y + 5), n, 26, WHITE, True, anchor="ma"); text(im, (846, y + 4), s, 24, INK, True, maxw=400)

    def demo(self, im, tc):
        d = ImageDraw.Draw(im)
        for r, tid in enumerate((self.good, self.bad)):
            row = find_row(self.rows, tid); y = 76 + r * 240; col, mk = self.ex[tid]; ok = row["found"]
            a = prog(tc, 0.1 + r * 0.9, 0.5); 
            if a <= 0: continue
            im.paste(col, (24, y)); im.paste(mk, (440, y)); d.rectangle([24, y, 424, y + 225], outline=GREEN_D, width=2); d.rectangle([440, y, 840, y + 225], outline=GREEN_D, width=2)
            d.rounded_rectangle([30, y + 6, 30 + text_w("what the camera sees", 18, True) + 14, y + 30], radius=6, fill=(0, 0, 0)); text(im, (37, y + 8), "what the camera sees", 18, WHITE, True)
            d.rounded_rectangle([446, y + 6, 446 + text_w("what is what", 18, True) + 14, y + 30], radius=6, fill=(0, 0, 0)); text(im, (453, y + 8), "what is what", 18, WHITE, True)
            xx = 862; head = "FROM THE SIDE" if ok else "SEEN END-ON"; text(im, (xx, y), head, 26, GREEN if ok else RED, True); text(im, (xx, y + 38), tid, 20, GREY)
            text(im, (xx, y + 70), f"view angle: {row['view_deg']:.0f} deg to the stalk", 22, INK, True)
            text(im, (xx, y + 104), f"stalk pixels near the cut: {row['petiole_px']}", 24, INK); text(im, (xx, y + 138), f"main-stem pixels: {row['stem_px']}", 24, INK)
            paste(im, status_icon("ok" if ok else "fail", 18), (xx, y + 176)); text(im, (xx + 46, y + 180), "stalk found" if ok else "stalk NOT found", 24, GREEN if ok else RED, True)
        # legend
        lg = [((46, 125, 79), "target leaflets"), ((233, 162, 59), "target stalk"), ((210, 69, 43), "stalk within 3 cm of the cut"), ((47, 102, 144), "its main stem"), ((150, 156, 152), "everything else")]
        x = 24
        for colr, s in lg:
            d.rectangle([x, 562, x + 22, 584], fill=colr); text(im, (x + 30, 562), s, 20, INK); x += 30 + text_w(s, 20) + 26

    def chart(self, im, tc, t0):
        d = ImageDraw.Draw(im); rows = self.rows; n = len(rows); g = prog(tc, t0, 1.6); x0, dx = 70, 62; bw = 40
        specs = [("view angle to the stalk (deg)", [r["view_deg"] for r in rows], 90.0, 86), ("stalk pixels near the cut", [r["petiole_px"] for r in rows], None, 236), ("main-stem pixels", [r["stem_px"] for r in rows], None, 386)]
        for lab, vals, vmax, y in specs:
            vmax = vmax or max(vals) * 1.05; text(im, (30, y - 6), lab, 22, INK, True); base = y + 124
            d.line([30, base, x0 + n * dx, base], fill=MID, width=2)
            for i, v in enumerate(vals):
                h = int(100 * g * v / vmax); colr = GREEN if rows[i]["found"] else RED
                d.rectangle([x0 + i * dx, base - h, x0 + i * dx + bw, base], fill=colr)
                if g >= 1: text(im, (x0 + i * dx + bw // 2, base - h - 20), f"{v:.0f}", 16, INK, anchor="ma")
        for i, r in enumerate(rows): text(im, (x0 + i * dx + bw // 2, 534), r["target"], 17, GREY, anchor="ma")
        d.rectangle([30, 562, 52, 582], fill=GREEN); text(im, (60, 560), "stalk found", 20, INK); d.rectangle([190, 562, 212, 582], fill=RED); text(im, (220, 560), "not found", 20, INK)

    def results(self, im, tc, t0):
        N = self.c.N; ob = N["ob"]; lim = N["lim"]; x = 850; y = 100; jaw = N["jaw_mm"]
        items = [("Leaves chosen", f"{ob['B1']['selected']} of 12", ob["B1"]["selected"] >= lim["B1_n"]), ("Stalk found", f"{ob['B2']['petiole_found']} of 12", ob["B2"]["petiole_found"] >= lim["B2_n"]),
                 ("Median error", f"{ob['B3']['median_mm_found']:.1f} mm (n={ob['B3']['n']})", ob["B3"]["median_mm_all12"] <= lim["B3_mm"]),
                 (f"Within {jaw:.2f} mm", f"{ob['B4']['final_within_jaw']} of 12", ob["B4"]["final_within_jaw"] >= lim["B4_n"])]
        text(im, (x, 76), "One parking spot", 26, GREEN_D, True)
        for i, (lab, val, ok) in enumerate(items):
            a = prog(tc, t0 + 0.3 * i, 0.4)
            if a <= 0: continue
            yy = y + 20 + i * 100; ImageDraw.Draw(im).rounded_rectangle([x, yy, x + 400, yy + 84], radius=12, fill=LIGHT, outline=GREEN if ok else RED, width=3)
            text(im, (x + 14, yy + 8), lab, 22, INK); text(im, (x + 14, yy + 38), val, 28, GREEN if ok else RED, True); paste(im, status_icon("ok" if ok else "fail", 18), (x + 354, yy + 22))

    def draw(self, im, tc):
        t2, t3, t4 = self.cap_t(2), self.cap_t(3), self.cap_t(4)
        if tc < t2: self.scene(im, tc)
        elif tc < t3: self.demo(im, tc - t2)
        else:
            self.chart(im, tc, t3)
            if tc >= t4: self.results(im, tc, t4)


class Ch08(Chap):
    num, title, sub, dur = 8, "Method 3: more parking spots", "Same method, but the robot looks at each leaf from 3 places", 35.0
    OV = dict(w=516, h=290, la=None, dist=2.2, az=90, el=-30)

    def setup(self):
        c = self.c; N = c.N; ob, ms = N["ob"], N["ms"]; self.tid = c.demo; sv = c.sv[self.tid]; self.sv = sv; self.x, self.area = c.w.targets[self.tid]
        a0, best = sv[0]["angle_deg"], max(sv, key=lambda s: s["angle_deg"]); self.best = sv.index(best)
        step = abs(c.dxs[1]) * 100
        self.set_caps([f"Method 3: the same method, but the base parks at {len(c.dxs)} spots per work area, {step:.0f} cm apart. Each spot gives a different view of the same leaf.",
                       f"Leaf {self.tid}: from the first spot we look end-on ({a0:.0f} degrees). {step:.0f} cm back we see the stalk from the side ({best['angle_deg']:.0f} degrees).",
                       "Top view: the camera ray against the stalk. The closer to 90 degrees, the clearer the stalk.",
                       f"Results: leaves chosen {ob['B1']['selected']} to {ms['B1']['selected']} of 12, stalk found {ob['B2']['petiole_found']} to {ms['B2']['petiole_found']}, median error {ob['B3']['median_mm_found']:.1f} to {ms['B3']['median_mm_found']:.1f} mm.",
                       f"But still {ms['B4']['final_within_jaw']} of 12 cut points within {N['jaw_mm']:.2f} mm. Something else is wrong."])
        st = self.area["stop_pose"]; self.la = [st["x"], -0.1 if self.x["side"] == "right" else 0.1, 0.45]
        self.az = 90 if self.x["side"] == "right" else -90
        base = 1.0; segs = []; t = 0.0; segs.append((0.0, 1.0, "intro", 0)); t = 1.0
        for k in range(len(sv)):
            segs += [(t, t + 1.4, "unfold", k)]; t += 1.4; segs += [(t, t + 3.0, "hold", k)]; t += 3.0; segs += [(t, t + 1.0, "fold", k)]; t += 1.0
            if k < len(sv) - 1: segs += [(t, t + 1.3, "slide", k)]; t += 1.3
        f = (self.cap_t(3) - 0.4) / t; self.segs = [(a * f, b * f, kd, k) for a, b, kd, k in segs]; self.tend = self.segs[-1][1]
        self.cut = np.array(self.x["cut_point_world"]); L = c.w.man["layout"]; self.plants = L["plants_right_x" if self.x["side"] == "right" else "plants_left_x"]; self.sy = -1 if self.x["side"] == "right" else 1

    def state(self, tc):
        sv = self.sv; w = self.c.w; qh = w.q_home
        for a, b, kd, k in self.segs:
            if a <= tc <= b or (tc > self.tend and kd == "fold" and k == len(sv) - 1):
                u = (tc - a) / max(1e-6, b - a); u = ease(min(1.0, max(0.0, u))); s = sv[k]["stop"]; base = np.array([s["x"], s["y"], s["yaw"]]); q = qh
                if kd == "unfold": q = qh + (sv[k]["q"] - qh) * u
                elif kd == "hold": q = sv[k]["q"]
                elif kd == "fold": q = sv[k]["q"] + (qh - sv[k]["q"]) * u
                elif kd == "slide": n = sv[k + 1]["stop"]; base = np.array([lerp(s["x"], n["x"], u), s["y"], s["yaw"]])
                return base, q, k, kd, (1.0 if kd in ("hold", "unfold") else (1 - u if kd == "fold" else 0.0)), u
        return np.array([sv[-1]["stop"]["x"], sv[-1]["stop"]["y"], sv[-1]["stop"]["yaw"]]), qh, len(sv) - 1, "fold", 0.0, 1.0

    def live(self, im, tc):
        w = self.c.w; d = ImageDraw.Draw(im); base, q, k, kd, vis, u = self.state(tc); w.pose(tuple(base), q)
        ov = Image.fromarray(w.free(516, 290, self.la, 2.2, self.az, -30)); wr = Image.fromarray(w.wrist(704, 396))
        uv, _ = w.project_free(self.cut, 516, 290, self.la, 2.2, self.az, -30); L = Layer(516, 290); u0, v0 = uv[0]
        L.circle((u0, v0), 13, outline=(255, 255, 255, 255), width=5); L.circle((u0, v0), 13, outline=(210, 69, 43, 255), width=3); paste(ov, L, (0, 0))
        uv, zz = w.project_wrist(self.cut, 704, 396); u1, v1 = uv[0]
        if zz[0] > 0 and 0 <= u1 < 704 and 0 <= v1 < 396:
            L = Layer(704, 396); L.circle((u1, v1), 16, outline=(255, 255, 255, 255), width=6); L.circle((u1, v1), 16, outline=(210, 69, 43, 255), width=3); paste(wr, L, (0, 0))
        im.paste(ov, (20, 66)); d.rectangle([20, 66, 536, 356], outline=GREEN_D, width=2); im.paste(wr, (556, 66)); d.rectangle([556, 66, 1260, 462], outline=GREEN_D, width=2)
        for (lx, ly, lt) in ((562, 72, "wrist camera (GPU render)"), (26, 72, "overview (GPU render)")):
            d.rounded_rectangle([lx, ly, lx + text_w(lt, 18, True) + 16, ly + 26], radius=6, fill=(0, 0, 0)); text(im, (lx + 8, ly + 3), lt, 18, WHITE, True)
        # chips
        for i, s in enumerate(self.sv):
            x = 556 + i * 236; on = (i == k and kd in ("unfold", "hold", "fold")); ang = s["angle_deg"]; col = RED if ang < 45 else (AMBER if ang < 70 else GREEN)
            d.rounded_rectangle([x, 474, x + 228, 474 + 112], radius=12, fill=LIGHT if not on else WHITE, outline=col if on else MID, width=4 if on else 2)
            dxcm = s["dx"] * 100; nm = "start spot" if abs(dxcm) < 1e-6 else (f"{abs(dxcm):.0f} cm " + ("back" if dxcm < 0 else "ahead"))
            text(im, (x + 12, 480), f"Spot {i + 1}", 22, INK, True); text(im, (x + 12 + text_w(f"Spot {i + 1}", 22, True) + 10, 484), nm, 18, GREY); text(im, (x + 12, 520), f"{ang:.0f}°", 38, col, True)
            text(im, (x + 100, 534), "end-on" if ang < 45 else ("side view" if ang >= 70 else "oblique"), 22, col, True)
        self.schem(im, tc, base, k, kd, vis)

    def schem(self, im, tc, base, k, kd, vis):
        c = self.c; w, h = 516, 228; S = 205.0; x0 = self.sv[0]["stop"]["x"]; L = Layer(w, h); ymax = 0.44
        sx = lambda x: w / 2 + (x - x0) * S; sy = lambda y: (ymax - y) * S
        L.rect((0, 0, w, h), fill=(246, 248, 246, 255))
        for px in self.plants:
            if abs(px - x0) < 1.2: L.circle((sx(px), sy(self.sy * 0.5)), 4.5, fill=(*BLUE, 255))
        L.line([(0, sy(self.sy * 0.5)), (w, sy(self.sy * 0.5))], (190, 200, 195, 255), 1.5, dash=5)
        L.rect((sx(base[0] - 0.35), sy(0.255), sx(base[0] + 0.35), sy(-0.255)), fill=(225, 230, 226, 255), outline=(*GREY, 255), width=2)
        for i, s in enumerate(self.sv): L.circle((sx(s["stop"]["x"]), sy(0.0)), 3.5, fill=(*GREY, 255)); L.ctext((sx(s["stop"]["x"]), sy(0.0) - 14), str(i + 1), 17, GREY, True)
        st = np.array(self.x["stem_xy_world"]); pd = np.array(self.x["petiole_dir_world"][:2]); pd = pd / np.linalg.norm(pd); end = st + 0.10 * pd
        L.line([(sx(st[0]), sy(st[1])), (sx(end[0]), sy(end[1]))], (*AMBER, 255), 6); L.circle((sx(st[0]), sy(st[1])), 7, fill=(*BLUE, 255))
        L.circle((sx(self.cut[0]), sy(self.cut[1])), 5, fill=(*RED, 255))
        if vis > 0.05 and kd in ("unfold", "hold", "fold"):
            s = self.sv[k]; ang = s["angle_deg"]; col = RED if ang < 45 else (AMBER if ang < 70 else GREEN); cp = s["cam_pos"]
            L.line([(sx(cp[0]), sy(cp[1])), (sx(self.cut[0]), sy(self.cut[1]))], (*col, int(255 * vis)), 3); L.circle((sx(cp[0]), sy(cp[1])), 6, fill=(*col, int(255 * vis)))
            L.ctext(((sx(cp[0]) + sx(self.cut[0])) / 2 + 40, (sy(cp[1]) + sy(self.cut[1])) / 2 - 2), f"{ang:.0f}°", 22, col, True)
        paste(im, L, (20, 364)); ImageDraw.Draw(im).rectangle([20, 364, 536, 592], outline=GREEN_D, width=2)
        text(im, (28, 367), "top view (drawn from the real positions)", 18, GREY)
        text(im, (28, 570), "blue: stem   amber: stalk   red: cut point   grey: robot", 18, GREY)

    def results(self, im, tc, t0):
        N = self.c.N; ob, ms = N["ob"], N["ms"]; lim = N["lim"]; jaw = N["jaw_mm"]
        rows = [("Diseased leaf chosen (need " + str(lim["B1_n"]) + " of 12)", ob["B1"]["selected"], ms["B1"]["selected"], 12, "of 12", lim["B1_n"] / 12),
                ("Stalk found (need " + str(lim["B2_n"]) + " of 12)", ob["B2"]["petiole_found"], ms["B2"]["petiole_found"], 12, "of 12", lim["B2_n"] / 12),
                ("Stalk axis within 10 deg of the truth", ob["B2"]["axis_ok_le_10deg"], ms["B2"]["axis_ok_le_10deg"], 12, "of 12", lim["B2_n"] / 12),
                (f"Median error of the cut point (need {lim['B3_mm']:.0f} mm)", ob["B3"]["median_mm_found"], ms["B3"]["median_mm_found"], 20.0, "mm", lim["B3_mm"] / 20.0),
                (f"Within the jaws, {jaw:.2f} mm (need {lim['B4_n']} of 12)", ob["B4"]["final_within_jaw"], ms["B4"]["final_within_jaw"], 12, "of 12", lim["B4_n"] / 12)]
        d = ImageDraw.Draw(im); text(im, (40, 70), "", 20)
        d.rectangle([40, 74, 62, 94], fill=(120, 150, 175)); text(im, (70, 72), "one parking spot", 22, INK); d.rectangle([300, 74, 322, 94], fill=GREEN); text(im, (330, 72), f"{len(self.sv)} parking spots", 22, INK); text(im, (1100, 100), f"verdict, {len(self.sv)} spots", 18, GREY)
        for i, (lab, a, b, mx, unit, lm) in enumerate(rows):
            a_ = prog(tc, t0 + 0.35 * i, 1.0); y = 142 + i * 88
            if prog(tc, t0 + 0.35 * i, 0.3) <= 0: continue
            text(im, (40, y - 32), lab, 22, INK, True)
            for j, (v, colr) in enumerate(((a, (120, 150, 175)), (b, GREEN))):
                yy = y + j * 28; wbar = 600; fw = int(wbar * min(1.0, v / mx) * a_)
                d.rounded_rectangle([40, yy, 40 + wbar, yy + 22], radius=8, fill=LIGHT)
                if fw > 8: d.rounded_rectangle([40, yy, 40 + fw, yy + 22], radius=8, fill=colr)
                text(im, (40 + wbar + 14, yy - 1), (f"{v:.1f} mm" if unit == "mm" else f"{v} {unit}"), 22, INK, True)
            lx = 40 + int(600 * lm); d.line([lx, y - 6, lx, y + 56], fill=INK, width=3)
            ok = (b <= lm * mx) if unit == "mm" else (b >= lm * mx - 1e-9)
            if a_ >= 1: paste(im, status_icon("ok" if ok else "fail", 16), (1100, y + 4)); text(im, (1140, y + 8), "pass" if ok else "fail", 22, GREEN if ok else RED, True)
        text(im, (700, 566), "tick = the pass limit", 18, GREY)

    def draw(self, im, tc):
        if tc < self.cap_t(3): self.live(im, tc)
        else: self.results(im, tc, self.cap_t(3) + 0.2)


class Ch09(Chap):
    num, title, sub, dur = 9, "Problem found: drawn vs physical stalk", "In the simulator, what you see is not what you hit", 25.0

    def setup(self):
        c = self.c; N = c.N; jaw = N["jaw_mm"]; self.tid = "a1_L1"; w = c.w; self.x, self.area = w.targets[self.tid]; self.rg = c.rings[self.tid]
        g6 = gap_mm = D.gap_at(self.rg, 0.06); self.gap_mm = g6[0] * 1000; self.pdraw = g6[2]; self.pphys = g6[3]
        ga = np.array([[g[f"gap_{k}cm_mm"] for k in D.DISTS_CM] for g in c.gaps]); self.ga = ga; lo, hi = ga[:, 3].min(), ga[:, 3].max()
        self.set_caps(["In the simulation, the stalk you SEE is not where the stalk physically is.",
                       f"Red: the hidden collision shape that the shear really hits. At the cut point the drawn stalk is {self.gap_mm:.1f} mm away from it.",
                       f"At 6 cm from the stem the gap is {lo:.1f} to {hi:.1f} mm on all {len(c.gaps)} leaves. The shear captures only {jaw:.2f} mm.",
                       "So here even a perfect camera cannot hit the physical cut point at 6 cm. On a real plant this gap does not exist."])
        import mujoco; m = c.w.m; self.gid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_GEOM, self.x["petiole_geom"]); self.g0 = (int(m.geom_group[self.gid]), m.geom_rgba[self.gid].copy())
        pdh = np.array(self.x["petiole_dir_world"]); side = np.cross(pdh, [0, 0, 1.0]); side /= np.linalg.norm(side); self.az0 = float(np.degrees(np.arctan2(-side[1], -side[0])))
        self.la = np.asarray(self.pphys, float) + np.array([0, 0, 0.0])

    def cam(self, tc):
        k = prog(tc, 0.0, self.cap_t(2) - 0.5); dist = lerp(0.24, 0.115, k); az = self.az0 + 8 * math.sin(tc * 0.5); return dist, az

    def live(self, im, tc):
        c = self.c; w = c.w; m = w.m; d = ImageDraw.Draw(im); sp = self.area["stop_pose"]; w.pose((sp["x"], sp["y"], sp["yaw"]), w.q_home)
        a = prog(tc, self.cap_t(1) - 0.3, 0.8); m.geom_group[self.gid] = 1 if a > 0.01 else self.g0[0]; m.geom_rgba[self.gid] = [0.9, 0.1, 0.1, 0.6 * a]
        dist, az = self.cam(tc); fw, fh = 776, 436; img = Image.fromarray(w.free(fw, fh, self.la, dist, az, -4))
        pts, _ = w.project_free(np.stack([self.pdraw, self.pphys]), fw, fh, self.la, dist, az, -4); (ud, vd), (up, vp) = pts
        L = Layer(fw, fh)
        if a > 0.01:
            xm = max(ud, up) + 46; L.line([(ud, vd), (xm, vd)], (*INK, 140), 1.5, dash=4); L.line([(up, vp), (xm, vp)], (*INK, 140), 1.5, dash=4)
            L.arrow((xm - 6, vd + 1 if vd < vp else vd - 1), (xm - 6, vp), (*RED, 255), 3, 9); L.arrow((xm - 6, vp + 1 if vp < vd else vp - 1), (xm - 6, vd), (*RED, 255), 3, 9)
            L.circle((ud, vd), 5, fill=(*GREEN, 255), outline=(255, 255, 255, 255), width=2); L.circle((up, vp), 5, fill=(*RED, 255), outline=(255, 255, 255, 255), width=2)
            L.line([(ud, vd), (ud - 60, vd + 70)], (255, 255, 255, 255), 3); L.line([(up, vp), (up + 50, vp - 70)], (255, 255, 255, 255), 3)
            L.line([(ud, vd), (ud - 60, vd + 70)], (*GREEN, 255), 1.5); L.line([(up, vp), (up + 50, vp - 70)], (*RED, 255), 1.5)
        paste(img, L, (0, 0)); im.paste(img, (24, 76)); d.rectangle([24, 76, 24 + fw, 76 + fh], outline=GREEN_D, width=3)
        if a > 0.01:
            xm = max(ud, up) + 46
            def chip(txt, x, y, col):
                tw = text_w(txt, 20, True) + 16; x = min(max(24 + 8, x), 24 + fw - tw - 8); y = min(max(76 + 8, y), 76 + fh - 34)
                d.rounded_rectangle([x, y, x + tw, y + 28], radius=7, fill=(255, 255, 255), outline=col, width=2); text(im, (x + 8, y + 3), txt, 20, col, True)
            chip("drawn stalk (what the camera sees)", 24 + ud - 270, 76 + vd + 70, GREEN); chip("physical stalk (what the shear hits)", 24 + up - 40, 76 + vp - 100, RED)
            if tc > self.cap_t(1) + 0.8: chip(f"{self.gap_mm:.1f} mm", 24 + xm + 6, 76 + (vd + vp) / 2 - 14, RED)
        m.geom_group[self.gid] = self.g0[0]; m.geom_rgba[self.gid] = self.g0[1]
        text(im, (24 + fw + 24, 90), "Same leaf, two stalks", 26, GREEN_D, True)
        text(im, (24 + fw + 24, 140), "Drawn stalk (green dot): the mesh you see. The camera and the depth image show only this one.", 22, INK, maxw=430)
        text(im, (24 + fw + 24, 270), "Physical stalk (red): the hidden collision capsule. This is the shape the shear really has to catch.", 22, INK, maxw=430)
        text(im, (24 + fw + 24, 400), "The camera can only measure the drawn one.", 22, RED, True, maxw=430)

    def chart(self, im, tc, t0):
        c = self.c; jaw = c.N["jaw_mm"]; w, h = 720, 440; L = Layer(w, h); ga = self.ga; xs = [110 + i * 190 for i in range(4)]; y0, y1, ymax = 380, 30, 5.2
        yy = lambda v: y0 - (y0 - y1) * v / ymax
        L.line([(70, y0), (690, y0)], (*GREY, 255), 2); L.line([(70, y0), (70, y1)], (*GREY, 255), 2)
        for v in range(0, 6): L.line([(66, yy(v)), (74, yy(v))], (*GREY, 255), 2); L.ctext((50, yy(v)), str(v), 18, GREY, anchor="rm")
        L.line([(70, yy(jaw)), (690, yy(jaw))], (*RED, 255), 3, dash=9)
        rng = np.random.default_rng(1); med = []
        for i, xv in enumerate(xs):
            p = prog(tc, t0 + 0.4 + 0.7 * i, 0.7); med.append(float(np.median(ga[:, i])))
            if p > 0:
                for j, v in enumerate(ga[:, i]): L.circle((xv + (j - 5.5) * 5, yy(v * p)), 5, fill=(*BLUE, 255))
            L.ctext((xv, y0 + 24), f"{D.DISTS_CM[i]} cm", 22, INK, True)
        for i in range(3):
            p = prog(tc, t0 + 0.4 + 0.7 * (i + 1), 0.7)
            if p > 0: L.line([(xs[i], yy(med[i])), (lerp(xs[i], xs[i + 1], p), yy(lerp(med[i], med[i + 1], p)))], (*AMBER, 255), 4)
        paste(im, L, (40, 100)); text(im, (110, 76), "gap between the drawn and the physical stalk [mm]", 22, INK, True)
        text(im, (40, 566), "distance of the cut point from the main stem", 20, GREY)
        text(im, (770, 140), f"capture limit {jaw:.2f} mm", 24, RED, True); text(im, (770, 100), "dots: the 12 leaves", 22, BLUE, True); text(im, (770, 180), "amber line: median", 22, AMBER, True)
        for i in range(4):
            if prog(tc, t0 + 0.4 + 0.7 * i, 0.5) > 0: text(im, (770, 240 + i * 40), f"{D.DISTS_CM[i]} cm: {ga[:, i].min():.1f} to {ga[:, i].max():.1f} mm", 24, INK)

    def draw(self, im, tc):
        if tc < self.cap_t(2): self.live(im, tc)
        else: self.chart(im, tc, self.cap_t(2))


class Ch10(Chap):
    num, title, sub, dur = 10, "Idea: cut closer to the stem", "At the clearest point, where the drawn and the physical stalk nearly agree", 20.0

    def setup(self):
        c = self.c; N = c.N; jaw = N["jaw_mm"]; rows = c.fr_rows; self.ga = np.array([[g[f"gap_{k}cm_mm"] for k in D.DISTS_CM] for g in c.gaps])
        self.vis = [sum(1 for r in rows if r["vis"][k] >= 0.5) for k in D.DISTS_CM]; self.gmax = self.ga.max(0); self.gmed = np.median(self.ga, 0)
        ok = [i for i in range(4) if self.gmax[i] < jaw]; self.sweet = D.DISTS_CM[max(ok)] if ok else None
        same = len(set(self.vis)) == 1
        cap2 = f"On the worst leaf the gap stays under {jaw:.2f} mm up to {self.sweet} cm." if self.sweet else "The gap exceeds the capture region at every distance."
        cap3 = (f"The stalk is in view on {self.vis[0]} of 12 leaves at every distance, so cutting closer costs no visibility." if same else f"The stalk is in view on {self.vis[0]} of 12 leaves at 3 cm and {self.vis[-1]} at 6 cm.")
        self.set_caps([f"Idea: cut closer to the stem. At {D.DISTS_CM[0]} cm the drawn and the physical stalk differ by only {self.gmed[0]:.1f} mm (median).", cap2, cap3,
                       "Risk: the jaws then work right beside the main stem, so the plan needs a clearance check."])

    def draw(self, im, tc):
        jaw = self.c.N["jaw_mm"]; d = ImageDraw.Draw(im); w, h = 780, 470; L = Layer(w, h); cols = [150 + i * 170 for i in range(4)]
        g = prog(tc, 0.4, 1.4); gv = prog(tc, 0.4 + 2.0, 1.4); ymax = 5.2; base2 = 405; top2 = 255; yy = lambda v: base2 - (base2 - top2) * v / ymax
        L.line([(60, base2), (730, base2)], (*GREY, 255), 2); L.line([(60, yy(jaw)), (730, yy(jaw))], (*RED, 255), 3, dash=9)
        base1 = 175; top1 = 30; L.line([(60, base1), (730, base1)], (*GREY, 255), 2)
        for i, xv in enumerate(cols):
            hv = (base1 - top1) * self.vis[i] / 12 * g; L.rect((xv - 38, base1 - hv, xv + 38, base1), fill=(*SKY, 255))
            ok = self.gmax[i] < jaw; hg = (base2 - top2) * self.gmax[i] / ymax * gv; L.rect((xv - 38, base2 - hg, xv + 38, base2), fill=(*(GREEN if ok else RED), 255))
            L.line([(xv - 44, yy(self.gmed[i] * gv)), (xv + 44, yy(self.gmed[i] * gv))], (*INK, 255), 3)
            L.ctext((xv, base2 + 20), f"{D.DISTS_CM[i]} cm", 22, INK, True); L.ctext((xv, base1 + 20), f"{D.DISTS_CM[i]} cm", 20, GREY)
            if g >= 1: L.ctext((xv, base1 - (base1 - top1) * self.vis[i] / 12 - 14), f"{self.vis[i]}", 22, INK, True)
            if gv >= 1: L.ctext((xv, base2 - hg - 14), f"{self.gmax[i]:.1f}", 22, INK, True)
        L.ctext((66, yy(jaw) - 14), f"capture {jaw:.2f} mm", 20, RED, True, anchor="lm")
        paste(im, L, (30, 100))
        text(im, (40, 74), "stalk in view (leaves out of 12)", 22, BLUE, True); text(im, (40, 100 + 222), "worst-case gap, drawn vs physical stalk [mm]", 22, INK, True)
        text(im, (40, 566), "black tick = median over the 12 leaves", 18, GREY)
        # right: stem clearance
        x0 = 840; text(im, (x0, 76), "Closer to the stem", 24, GREEN_D, True); L2 = Layer(420, 330)
        a = prog(tc, self.cap_t(3) - 0.2, 0.7)
        L2.rect((40, 10, 90, 320), fill=(*BLUE, 255)); L2.line([(90, 160), (400, 150)], (*AMBER, 255), 10)
        for i, k in enumerate(D.DISTS_CM):
            xx = 90 + (k - 2.5) / 3.5 * 300; colr = GREEN if self.gmax[i] < jaw else RED; L2.line([(xx, 130), (xx, 190)], (*colr, 255), 4); L2.ctext((xx, 210), f"{k}", 20, colr, True)
        L2.ctext((250, 240), "cm from the stem", 18, GREY)
        if a > 0: L2.rect((70, 105, 215, 215), outline=(*RED, int(255 * a)), width=4, radius=12); L2.ctext((142, 92), "jaws here?", 22, (*RED, int(255 * a)), True)
        paste(im, L2, (x0, 110)); text(im, (x0, 450), "green: gap under the capture limit on every leaf", 20, GREEN, maxw=420)
        if a > 0: text(im, (x0, 500), "red box: tight space next to the main stem: check clearance", 20, RED, True, maxw=420)


class Ch11(Chap):
    num, title, sub, dur = 11, "Scoreboard", "Which problem each method solved", 20.0

    def setup(self):
        c = self.c; N = c.N; ob, ms, r1 = N["ob"], N["ms"], N
        self.set_caps(["Scoreboard, part 1. Green tick = solved. Half circle = partly. Red cross = not solved. Grey dash = not applicable or not reached.",
                       "Part 2. The stalk is now found from the side, but the physical-stalk gap and the close-up moves still stop us."])
        p3, p5, p7, rl = N["p3"], N["p5"], N["p7_look"], N["p7_relook"]; jaw = N["jaw_mm"]; lim = N["lim"]
        n_end_single = sum(1 for t in c.sv if c.sv[t][0]["angle_deg"] < 45); best_min = min(max(s["angle_deg"] for s in c.sv[t] if s["ok"]) for t in c.sv)
        cu1 = sum(1 for r in N["ob_rows"] if r.get("closeup") == "ok"); cu3 = sum(1 for r in N["ms_rows"] if r.get("closeup") == "ok")
        g6 = float(np.median([g["gap_6cm_mm"] for g in c.gaps]))
        sd = lambda ok, part=False: "ok" if ok else ("part" if part else "fail")
        self.rows = [
            ("Unrealistic leaves", [("ok", f"{c.med_dets:.0f} per view")] * 3, f"Photo textures: old stills {c.old_total} detection in {c.old_n}; now a median of {c.med_dets:.0f} per view."),
            ("Too few leaflet points", [("fail", f"{p3['matched']} of {p3['visible']}"), ("ok", "not needed"), ("ok", "not needed")], "Method 1 needs many leaflet points; option B needs only to know which leaf."),
            ("Model mistakes", [("fail", f"{p5['marked']} of 12 flagged"), ("part", f"{ob['B1']['selected']} of 12 chosen"), ("part", f"{ms['B1']['selected']} of 12 chosen")], f"Labels are often wrong: healthy leaves also flagged ({ob['B5']['healthy_leaves_selected']} with 1 spot, {ms['B5']['healthy_leaves_selected']} with 3). Cuts on distractors: {ms['B5']['distractor_cut_targets']}."),
            ("End-on views", [("na", "not measured"), ("fail", f"{n_end_single} of 12 under 45°"), ("ok", f"all {best_min:.0f}° or more")], "A wrist camera that points where the shear points looks end-on; other parking spots give side views."),
            ("Hidden stalk", [("na", "not reached"), ("fail", f"found {ob['B2']['petiole_found']} of 12"), ("ok", f"found {ms['B2']['petiole_found']} of 12")], f"But the stalk axis is within 10 degrees for only {ms['B2']['axis_ok_le_10deg']} of 12 (need {lim['B2_n']})."),
            ("Drawn vs physical stalk", [("na", "not reached"), ("fail", f"{g6:.1f} mm at 6 cm"), ("fail", f"{g6:.1f} mm at 6 cm")], f"In this simulator the camera cannot see the physical stalk; the capture region is {jaw:.2f} mm."),
            ("Close-up reachability", [("na", "not reached"), ("fail", f"{cu1} of 12 close-ups"), ("part", f"{cu3} of 12 close-ups")], "The arm often has no valid pose for a close look at the stalk."),
            (f"{jaw:.2f} mm precision", [("fail", f"{rl['n_le_jaw']} of 12"), ("fail", f"{ob['B4']['final_within_jaw']} of 12"), ("fail", f"{ms['B4']['final_within_jaw']} of 12")], f"Best median error {ms['B3']['median_mm_found']:.1f} mm; the rule needs {lim['B4_n']} of 12 within the jaws.")]

    def draw(self, im, tc):
        d = ImageDraw.Draw(im); page = 0 if tc < self.cap_t(1) else 1; t = tc - (0 if page == 0 else self.cap_t(1)); rows = self.rows[page * 4:page * 4 + 4]
        heads = ["Method 1\nleaflet line", "Option B\n1 spot", "Option B\n3 spots"]; xs = [480, 660, 840]
        for i, h in enumerate(heads):
            for j, ln in enumerate(h.split("\n")): text(im, (xs[i], 68 + j * 24), ln, 22 if j == 0 else 18, GREEN_D if j == 0 else GREY, j == 0, anchor="ma")
        d.line([30, 118, 1250, 118], fill=GREEN_D, width=3)
        for r, (name, cells, why) in enumerate(rows):
            a = prog(t, 0.3 + 0.55 * r, 0.5)
            if a <= 0: continue
            y = 124 + r * 108
            d.rectangle([30, y, 1250, y + 104], fill=LIGHT if r % 2 == 0 else WHITE)
            text(im, (44, y + 10), name, 28, INK, True, maxw=300)
            for i, (kind, txt) in enumerate(cells):
                paste(im, status_icon(kind, 20), (xs[i] - 24, y + 6)); text(im, (xs[i], y + 60), txt, 20, INK, anchor="ma")
            text(im, (958, y + 10), why, 19, INK, maxw=282)
        if t > 0.2:
            x = 30
            for kind, lab in (("ok", "solved"), ("part", "partly"), ("fail", "not solved"), ("na", "n/a")):
                paste(im, status_icon(kind, 11), (x, 559)); text(im, (x + 30, 562), lab, 18, GREY); x += 40 + text_w(lab, 18) + 14
            text(im, (1250, 562), f"part {page + 1} of 2", 18, GREY, anchor="ra")


class Ch12(Chap):
    num, title, sub, dur = 12, "Next steps", "Where the work goes from here", 10.0

    def setup(self):
        N = self.c.N; jaw = N["jaw_mm"]
        self.set_caps(["Next: fix the simulator, cut where the stalk is clearest, then repeat the precision test and the full mission."])
        self.items = ["Fix the simulator's stalk, so the drawn and the physical stalk are the same.",
                      f"Cut at the clearest point, 3 to 5 cm from the stem, with a check that the jaws clear the stem.",
                      f"Run test B4 again: cut points within {jaw:.2f} mm, from the 3-spot views.",
                      "Connect the close-up arm moves to the full mission (test B7)."]

    def draw(self, im, tc):
        for i, s in enumerate(self.items):
            a = prog(tc, 0.3 + 1.6 * i, 0.5)
            if a <= 0: continue
            y = 100 + i * 112; dy = int((1 - a) * 20); L = Layer(60, 60); L.circle((30, 30), 26, fill=(*GREEN, 255)); L.ctext((30, 30), str(i + 1), 30, WHITE, True); paste(im, L, (60, y + dy))
            layer = im.copy(); text(layer, (140, y + 8 + dy), s, 32, INK, True, maxw=1080); im.paste(Image.blend(im, layer, a))


# =============================================================================================================== timeline
class Timeline:
    def __init__(self, chaps):
        self.chaps = chaps; self.starts = []; t = 0.0
        for ch in chaps: self.starts.append(t); t += ch.dur - XFADE
        self.total = t + XFADE

    def frame(self, t):
        act = [(i, c) for i, c in enumerate(self.chaps) if self.starts[i] - 1e-9 <= t < self.starts[i] + c.dur]
        if len(act) == 1 or t < 1e-9:
            i, c = act[0]; return c.frame(t - self.starts[i])
        (i, a), (j, b) = act[0], act[-1]; k = (t - self.starts[j]) / XFADE
        return Image.blend(a.frame(t - self.starts[i]), b.frame(t - self.starts[j]), ease(k))


def main():
    args = sys.argv[1:]
    if not args: sys.exit(__doc__)
    out = args[0]; stills = None
    if "--stills" in args: k = args.index("--stills"); stills = (args[k + 1], args[k + 2])
    guard = V.Guard(); t0 = time.time(); ctx = build_ctx(guard)
    chaps = [cls(ctx) for cls in (Ch01, Ch02, Ch03, Ch04, Ch05, Ch06, Ch07, Ch08, Ch09, Ch10, Ch11, Ch12)]
    for ch in chaps: ch.setup()
    tl = Timeline(chaps); print(f"[setup] done in {time.time() - t0:.0f} s; video length {tl.total:.1f} s ({int(tl.total * FPS)} frames); CPU peak {guard.peak_cpu:.0f} C", flush=True)
    if stills:
        d, spec = stills; os.makedirs(d, exist_ok=True)
        for s in spec.split(","):
            n, tt = s.split(":"); ch = chaps[int(n) - 1]; im = ch.frame(float(tt) + (0 if not ch.card else 0)); im.save(f"{d}/ch{int(n):02d}_{float(tt):05.1f}.jpg", quality=88)
        guard.check(True); print("stills written"); os._exit(0)
    sink = V.Sink(out, "h264_nvenc"); nf = int(tl.total * FPS); t1 = time.time()
    for i in range(nf):
        guard.check(); sink.write(tl.frame(i / FPS))
        if i % 150 == 0: print(f"[render] frame {i}/{nf}  {i / FPS:6.1f} s  elapsed {time.time() - t1:5.0f} s  CPU {cpu_temp():.0f} C", flush=True)
    rc = sink.close(); stats = dict(frames=nf, seconds=tl.total, encoder=sink.encoder, ffmpeg_rc=rc, cpu_peak_c=guard.peak_cpu, gpu_peak_c=guard.peak_gpu, pauses=guard.pauses, paused_s=guard.paused_s,
                                    wall_s=time.time() - t0, starts=[round(s, 2) for s in tl.starts], titles=[c.title or "Title" for c in chaps], durs=[c.dur for c in chaps])
    json.dump(stats, open(out + ".stats.json", "w"), indent=1); print(json.dumps(stats)); os._exit(0 if rc == 0 else 1)


if __name__ == "__main__":
    main()
