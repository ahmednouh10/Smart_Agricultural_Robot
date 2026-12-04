"""Drawing, timing, thermal-guard and ffmpeg helpers for the perception demonstration video (no frame is ever written to disk)."""
import glob
import json
import math
import subprocess
import threading
import time

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1280, 720, 30
HEADER_H, CAP_H = 58, 128
CY0, CH = HEADER_H, H - HEADER_H - CAP_H          # content region of a normal slide: y 58 .. 592 (height 534)
GREEN_D = (22, 63, 44); GREEN = (46, 125, 79); RED = (210, 69, 43); AMBER = (233, 162, 59); BLUE = (47, 102, 144)
WHITE = (255, 255, 255); INK = (28, 34, 31); GREY = (118, 126, 122); LIGHT = (237, 241, 238); MID = (205, 212, 207)
SKY = (86, 180, 233); PURPLE = (204, 121, 167)
FONT_DIR = "/usr/share/fonts/truetype/dejavu/"
_fonts = {}


def font(size, bold=False):
    k = (int(size), bool(bold))
    if k not in _fonts:
        _fonts[k] = ImageFont.truetype(FONT_DIR + ("DejaVuSans-Bold.ttf" if bold else "DejaVuSans.ttf"), int(size))
    return _fonts[k]


def ease(x):
    x = min(1.0, max(0.0, x)); return x * x * (3 - 2 * x)


def prog(t, t0, dur):
    """0..1 progress of an animation that starts at t0 and lasts dur (eased)."""
    return ease((t - t0) / dur) if dur > 0 else float(t >= t0)


def lerp(a, b, x): return a + (b - a) * x


def mix(c1, c2, x): return tuple(int(round(lerp(a, b, x))) for a, b in zip(c1, c2))


def text_w(s, size, bold=False): return font(size, bold).getlength(s)


def wrap(s, size, bold, maxw):
    lines, cur = [], ""
    for w in s.split():
        t = (cur + " " + w).strip()
        if text_w(t, size, bold) <= maxw or not cur: cur = t
        else: lines.append(cur); cur = w
    if cur: lines.append(cur)
    return lines


def text(im, xy, s, size=28, fill=INK, bold=False, anchor="la", maxw=None, spacing=1.25, align="left"):
    """Draw text (optionally word-wrapped to maxw); returns the bottom y of the block. anchor: PIL anchor of the first line's box."""
    d = ImageDraw.Draw(im)
    lines = wrap(s, size, bold, maxw) if maxw else [s]
    x, y = xy; lh = int(size * spacing)
    for i, ln in enumerate(lines):
        px = x
        if align == "center" and maxw: px = x + (maxw - text_w(ln, size, bold)) / 2
        d.text((px, y + i * lh), ln, font=font(size, bold), fill=fill, anchor=anchor)
    return y + len(lines) * lh


def fade_text(im, xy, s, alpha, **kw):
    """Draw text with opacity alpha by blending a crop (alpha 1 = plain text)."""
    if alpha <= 0.01: return
    if alpha >= 0.99: text(im, xy, s, **kw); return
    x0, y0 = 0, 0; box = (0, 0, im.width, im.height)
    layer = im.copy(); text(layer, xy, s, **kw); im.paste(Image.blend(im, layer, alpha))


def np_to_pil(a): return Image.fromarray(np.ascontiguousarray(a))


def fit(img, w, h, bg=None, mode="contain"):
    """Resize a PIL image into a w x h box (contain: letterboxed on bg, cover: cropped)."""
    iw, ih = img.size
    s = min(w / iw, h / ih) if mode == "contain" else max(w / iw, h / ih)
    nw, nh = max(1, int(round(iw * s))), max(1, int(round(ih * s)))
    r = img.resize((nw, nh), Image.LANCZOS if s < 1 else Image.BICUBIC)
    out = Image.new("RGB", (w, h), bg or WHITE)
    out.paste(r, ((w - nw) // 2, (h - nh) // 2))
    return out


class Layer:
    """Anti-aliased vector drawing: everything is drawn at 2x on a transparent canvas and box-filtered down."""

    def __init__(self, w, h, s=2):
        self.w, self.h, self.s = int(w), int(h), s
        self.im = Image.new("RGBA", (self.w * s, self.h * s), (0, 0, 0, 0)); self.d = ImageDraw.Draw(self.im)

    def _p(self, pts): return [(x * self.s, y * self.s) for x, y in pts]

    def line(self, pts, fill, width=2, dash=None):
        if dash:
            (x0, y0), (x1, y1) = pts[0], pts[-1]; L = math.hypot(x1 - x0, y1 - y0); n = int(L // (dash * 2)) + 1
            for i in range(n):
                a = i * dash * 2 / L; b = min(1.0, (i * 2 + 1) * dash / L)
                if a >= 1: break
                self.d.line(self._p([(lerp(x0, x1, a), lerp(y0, y1, a)), (lerp(x0, x1, b), lerp(y0, y1, b))]), fill=fill, width=int(width * self.s))
        else:
            self.d.line(self._p(pts), fill=fill, width=int(width * self.s), joint="curve")

    def circle(self, c, r, fill=None, outline=None, width=2):
        x, y = c; s = self.s
        self.d.ellipse([(x - r) * s, (y - r) * s, (x + r) * s, (y + r) * s], fill=fill, outline=outline, width=int(width * s))

    def rect(self, box, fill=None, outline=None, width=2, radius=0):
        x0, y0, x1, y1 = box; s = self.s
        if radius: self.d.rounded_rectangle([x0 * s, y0 * s, x1 * s, y1 * s], radius=radius * s, fill=fill, outline=outline, width=int(width * s))
        else: self.d.rectangle([x0 * s, y0 * s, x1 * s, y1 * s], fill=fill, outline=outline, width=int(width * s))

    def poly(self, pts, fill=None, outline=None, width=2):
        self.d.polygon(self._p(pts), fill=fill, outline=outline)
        if outline and width > 1: self.d.line(self._p(list(pts) + [pts[0]]), fill=outline, width=int(width * self.s), joint="curve")

    def arrow(self, p0, p1, fill, width=3, head=12):
        (x0, y0), (x1, y1) = p0, p1; L = math.hypot(x1 - x0, y1 - y0)
        if L < 2: return
        ux, uy = (x1 - x0) / L, (y1 - y0) / L; hb = (x1 - ux * head, y1 - uy * head)
        self.line([p0, hb], fill, width)
        self.poly([p1, (hb[0] - uy * head * 0.55, hb[1] + ux * head * 0.55), (hb[0] + uy * head * 0.55, hb[1] - ux * head * 0.55)], fill=fill)

    def ctext(self, xy, s, size, fill=INK, bold=False, anchor="mm"):
        self.d.text((xy[0] * self.s, xy[1] * self.s), s, font=font(size * self.s, bold), fill=fill, anchor=anchor)

    def out(self):
        return self.im.convert("RGBa").reduce(self.s).convert("RGBA")


def paste(im, layer, xy):
    o = layer.out() if isinstance(layer, Layer) else layer
    im.paste(o, (int(xy[0]), int(xy[1])), o)


def draw_check(L, c, r, col=GREEN):
    L.circle(c, r, fill=col); x, y = c
    L.line([(x - r * 0.45, y + r * 0.02), (x - r * 0.1, y + r * 0.38), (x + r * 0.5, y - r * 0.36)], WHITE, max(2, r * 0.26))


def draw_cross(L, c, r, col=RED):
    L.circle(c, r, fill=col); x, y = c; k = r * 0.4
    L.line([(x - k, y - k), (x + k, y + k)], WHITE, max(2, r * 0.26)); L.line([(x - k, y + k), (x + k, y - k)], WHITE, max(2, r * 0.26))


def draw_half(L, c, r, col=AMBER):
    L.circle(c, r, fill=WHITE, outline=col, width=max(2, r * 0.18))
    x, y = c; s = L.s
    L.d.pieslice([(x - r) * s, (y - r) * s, (x + r) * s, (y + r) * s], 90, 270, fill=col)
    L.circle(c, r, outline=col, width=max(2, r * 0.18))


def draw_dash(L, c, r, col=GREY):
    L.circle(c, r, fill=MID); x, y = c; L.line([(x - r * 0.45, y), (x + r * 0.45, y)], WHITE, max(2, r * 0.26))


def status_icon(kind, r=16):
    L = Layer(2 * r + 4, 2 * r + 4); c = (r + 2, r + 2)
    {"ok": draw_check, "part": draw_half, "fail": draw_cross, "na": draw_dash}[kind](L, c, r)
    return L


# ------------------------------------------------------------------------------------------------------ thermal guard
def cpu_temp():
    for d in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if open(d + "/name").read().strip() == "k10temp": return int(open(d + "/temp1_input").read()) / 1000.0
        except OSError: pass
    return None


def gpu_temp():
    try:
        r = subprocess.run(["nvidia-smi", "--query-gpu=temperature.gpu", "--format=csv,noheader,nounits"], capture_output=True, text=True, timeout=10)
        return float(r.stdout.strip().split("\n")[0])
    except Exception: return None


class Guard:
    """Thermal rules of the brief: heavy work starts at CPU <= 65 C; poll every 2.5 s; pause at >= 78 C, resume at <= 65 C.
    check() is cheap (it reads the sensor only every 2.5 s) and blocks while paused."""

    def __init__(self, start_max=65.0, pause_at=78.0, resume_at=65.0, period=2.5):
        self.pause_at, self.resume_at, self.period = pause_at, resume_at, period
        self.peak_cpu, self.peak_gpu, self.pauses, self.paused_s = 0.0, 0.0, 0, 0.0; self._last = 0.0; self._n = 0
        t = cpu_temp()
        if t is None: raise SystemExit("CPU temperature unreadable: refusing to start")
        while t > start_max:
            print(f"[guard] CPU {t:.1f} C > {start_max}: waiting before the start", flush=True); time.sleep(3); t = cpu_temp()
        self.peak_cpu = t

    def check(self, force=False):
        now = time.time()
        if not force and now - self._last < self.period: return
        self._last = now; t = cpu_temp(); self._n += 1
        if t is not None: self.peak_cpu = max(self.peak_cpu, t)
        if self._n % 4 == 1:
            g = gpu_temp()
            if g is not None: self.peak_gpu = max(self.peak_gpu, g)
        if t is not None and t >= self.pause_at:
            self.pauses += 1; t0 = time.time(); print(f"[guard] CPU {t:.1f} C: pausing until <= {self.resume_at}", flush=True)
            while t is not None and t > self.resume_at: time.sleep(2.5); t = cpu_temp(); self.peak_cpu = max(self.peak_cpu, t or 0)
            self.paused_s += time.time() - t0; self._last = time.time()


# ------------------------------------------------------------------------------------------------------ ffmpeg sink / clip reader
class Sink:
    """Raw RGB frames -> ffmpeg stdin -> H.264 MP4 (h264_nvenc on the NVIDIA GPU; libx264 veryfast, 2 threads as the fallback)."""

    def __init__(self, path, encoder="h264_nvenc"):
        base = ["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an"]
        if encoder == "h264_nvenc":
            enc = ["-c:v", "h264_nvenc", "-preset", "p5", "-tune", "hq", "-rc", "vbr", "-cq", "24", "-b:v", "0", "-maxrate", "8M", "-bufsize", "16M", "-pix_fmt", "yuv420p"]
        else:
            enc = ["-c:v", "libx264", "-preset", "veryfast", "-threads", "2", "-crf", "22", "-pix_fmt", "yuv420p"]
        self.encoder = encoder; self.p = subprocess.Popen(base + enc + ["-movflags", "+faststart", path], stdin=subprocess.PIPE); self.n = 0

    def write(self, im):
        a = np.asarray(im, dtype=np.uint8)
        assert a.shape == (H, W, 3), a.shape
        self.p.stdin.write(a.tobytes()); self.n += 1

    def close(self):
        self.p.stdin.close(); return self.p.wait()


class ClipReader:
    """Sequential reader of a segment of a video file (ffmpeg pipe, RGB, scaled to w x h; started on first use): get(i) returns frame i of the segment."""

    def __init__(self, path, ss, dur, w, h):
        self.path, self.ss, self.dur, self.w, self.h = path, ss, dur, w, h; self.p = None; self.i = -1; self.cur = None; self.sz = w * h * 3

    def _start(self):
        self.close()
        self.p = subprocess.Popen(["ffmpeg", "-loglevel", "error", "-ss", str(self.ss), "-t", str(self.dur), "-i", self.path, "-vf", f"fps={FPS},scale={self.w}:{self.h}",
                                   "-f", "rawvideo", "-pix_fmt", "rgb24", "-"], stdout=subprocess.PIPE); self.i = -1; self.cur = None

    def get(self, i):
        i = max(0, i)
        if self.p is None or i < self.i: self._start()
        while self.i < i:
            b = self.p.stdout.read(self.sz)
            if len(b) < self.sz: break
            self.cur = np.frombuffer(b, np.uint8).reshape(self.h, self.w, 3).copy(); self.i += 1
        return self.cur

    def close(self):
        try:
            if self.p is not None: self.p.stdout.close(); self.p.kill(); self.p.wait()
        except Exception: pass
        self.p = None
