#!/usr/bin/env python3
"""Explainer video: how the robot chooses its close-up view. Everything shown comes from one recorded leaf (mission real_c17, leaf cam2_left_1 = a2_L2, SIMULATION): the depth
pictures, the candidate views and their costs are recomputed with the robot's own functions; the recomputed choice is compared with the recorded one before anything is drawn.
The voice is made offline: a Piper voice file (VOICE=<name>.onnx with its .json beside it) and the system's espeak-ng library for the phonemes. Without VOICE the video is silent.
usage (yolo venv, workspace sourced, NVIDIA EGL): view_choice_video.py still <s>... | view_choice_video.py video <out.mp4>"""
import ctypes, glob, inspect, json, math, os, pickle, re, subprocess, sys, unicodedata, wave
os.environ.setdefault("MUJOCO_GL", "egl"); os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/10_nvidia.json")
from concurrent.futures import ProcessPoolExecutor
import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
RUN, LEAF, T0, T1 = os.path.expanduser("~/.ros/a5_runs/real_c17/"), "cam2_left_1", 1025.0, 1170.0
TMP = os.environ.get("VIDEO_TMP", "/tmp/view_choice_video"); os.makedirs(TMP, exist_ok=True)
W, H, FPS = 1920, 1080, 30
BG, TEXT, MUTED, FREE, BLOCK, PICK, CAM = (13, 18, 16), (242, 240, 230), (165, 177, 168), (120, 220, 145), (255, 115, 85), (255, 209, 102), (142, 202, 230)


# ------------------------------------------------------------------------------------------------ data: recomputed with the robot's own code, checked against the recording
def load():
    f = os.path.join(TMP, "data.pkl")
    if os.path.exists(f):
        return pickle.load(open(f, "rb"))
    import p3_report as P
    from greenhouse_a5_bringup import cam_gateway_core as C
    from greenhouse_perception.camera_model import Intrinsics
    src = inspect.getsource(C.close_up_views); assert src.count("    return out") == 1
    exec(src.replace("    return out", "    STATS.append((len(sol['q']), len(cand)))\n    return out").replace("def close_up_views", "def views_counted"), C.__dict__); C.STATS = []
    ts = lambda p: int(re.search(r"_(\d+)\.npz", p)[1]) / 1e3
    g = P.load_run(RUN)["by"]["gateway"]; intr = Intrinsics.from_fovy(848, 480); cfg = C.CamConfig()
    looks = [e for e in g if e.get("kind") == "look_pose" and e["leaf"] == LEAF and "visible" in e and T0 < e["t_sim"] < T1]
    ends = [e for e in g if e.get("kind") == "refine" and e["leaf"] == LEAF and T0 < e["t_sim"] < T1]
    Z = [np.load(p) for p in sorted(glob.glob(RUN + f"refine_{LEAF}_*.npz"), key=ts) if T0 < ts(p) < T1]
    kin, fk = C.make_camera_fk(open(RUN + "model/robot_mission.urdf").read())

    def base(cam, q):                                                    # base pose from the camera pose and the joint angles
        p, R = fk.pose(np.asarray(q, float)[None]); Rb = cam[:3, :3] @ R[0].T
        return cam[:3, 3] - Rb @ p[0], Rb

    def grid2(z):                                                        # every second pixel in both directions, as the robot stores a picture
        X = (z["cloud"].astype(float) - z["cam"][:3, 3]) @ z["cam"][:3, :3]; u, v = (np.round(X[:, i] / X[:, 2] * f_ + c).astype(int) for i, f_, c in ((0, intr.fx, intr.cx), (1, intr.fy, intr.cy)))
        return z["cloud"][(u % 2 == 0) & (v % 2 == 0)]
    B = [base(z["cam"], l["q"]) for z, l in zip(Z, looks)]; B = B[:3] + [B[2]] * (len(B) - 3)
    seen, col, first, scans = C.Seen(), {}, {}, []
    for k, p in enumerate(p for p in sorted(glob.glob(RUN + "scan_*.npz"), key=ts) if 840 < ts(p) < looks[0]["t_sim"]):
        z = np.load(p); d = z["depth_mm"] / 1000.0; d = np.where((d > 0) & (d < cfg.max_range), d, 0.0); vv, uu = np.nonzero(d[::2, ::2]); vv, uu = 2 * vv, 2 * uu
        pts = np.stack([(uu - intr.cx) / intr.fx, (vv - intr.cy) / intr.fy, np.ones(len(uu))], 1) * d[vv, uu][:, None] @ z["cam"][:3, :3].T + z["cam"][:3, 3]
        seen.add(pts); scans.append((p, z["cam"]))
        for key, c in zip(map(tuple, np.floor(pts / seen.vs).astype(int)), z["rgb"][vv, uu]):
            if key not in col: col[key] = c / 255.0; first[key] = k
    steps, used = [], []
    for i, (l, e, z) in enumerate(zip(looks, ends, Z)):
        tr = C.Track(LEAF, "left", z["cut"], z["junction"], z["dir"], z["stem_xy"]); bp, bR = B[i]
        V = C.views_counted(kin, fk, tr, bp, bR, seen, cfg, used=used, q_near=l["q"]); D = [np.abs(v["q"] - np.array(l["q"])).max() for v in V]; j = int(np.argmin(D))
        print(f"view {i + 1}: recorded v {l['visible']} n {l['n']} push {l['push']} | recomputed v {V[j]['visible']} n {len(V)} push {V[j]['push']} rank {j} dq {D[j]:.4f} | poses solved, kept {C.STATS[-1]}")
        assert D[j] < 0.05 and j <= 1 and V[j]["visible"] == l["visible"]
        for v in V:
            p, R = fk.pose(v["q"][None]); v["cam"] = np.eye(4); v["cam"][:3, :3] = bR @ R[0]; v["cam"][:3, 3] = bR @ p[0] + bp
        steps.append(dict(V=V, j=j, look=l, end=e, rgb=z["rgb"], cam=z["cam"], stats=C.STATS[-1])); used.append(l["q"]); seen.add(grid2(z))
    z = Z[0]; off = Mission().stalk_base(ts(scans[-3][0]), scans[-3][1]) - z["junction"]; print("junction of the scan to the real stalk base, mm:", round(1e3 * float(np.linalg.norm(off)), 1))
    out = dict(off=float(np.linalg.norm(off)), steps=steps, col=col, first=first, scans=scans, J=z["junction"], d=z["dir"] / np.linalg.norm(z["dir"]), stem=z["stem_xy"], vs=seen.vs, K=(intr.fx, intr.fy, intr.cx, intr.cy), eye=cfg.eye_base)
    pickle.dump(out, open(f, "wb")); return out


# ------------------------------------------------------------------------------------------------ 3-D: MuJoCo draws the plants, and the voxels, cameras and rays
class World:
    """The robot's memory: voxels in the colours of the pictures, camera frames, rays."""

    def __init__(self, D):
        import mujoco
        self.mj, self.D = mujoco, D
        self.m = mujoco.MjModel.from_xml_string('<mujoco><visual><global offwidth="1920" offheight="1080"/><quality offsamples="8"/><headlight ambient=".55 .55 .55" diffuse=".5 .5 .5" specular="0 0 0"/></visual><worldbody><light dir="-.3 .6 -1" diffuse=".35 .35 .35" castshadow="false"/></worldbody></mujoco>')
        self.d = mujoco.MjData(self.m); mujoco.mj_forward(self.m, self.d)
        self.gl = mujoco.GLContext(W, H); self.gl.make_current(); self.con = mujoco.MjrContext(self.m, mujoco.mjtFontScale.mjFONTSCALE_100); mujoco.mjr_setBuffer(mujoco.mjtFramebuffer.mjFB_OFFSCREEN, self.con)
        self.scn = mujoco.MjvScene(self.m, 30000); self.scn.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0; self.scn.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0
        mujoco.mjv_updateScene(self.m, self.d, mujoco.MjvOption(), None, mujoco.MjvCamera(), mujoco.mjtCatBit.mjCAT_ALL, self.scn)
        self.ov = mujoco.MjvScene(self.m, 3000); self.ov.flags[mujoco.mjtRndFlag.mjRND_SHADOW] = 0; self.ov.flags[mujoco.mjtRndFlag.mjRND_SKYBOX] = 0; mujoco.mjv_updateScene(self.m, self.d, mujoco.MjvOption(), None, mujoco.MjvCamera(), mujoco.mjtCatBit.mjCAT_ALL, self.ov)
        self.scn.ngeom = self.ov.ngeom = 0; self.target = D["J"] + 0.016 * D["d"]
        K = np.array(sorted(D["col"], key=lambda k: D["first"][k])); P = (K + 0.5) * D["vs"]; near = np.linalg.norm(P - self.target, axis=1) < 0.30
        self.vox, self.upto = K[near], np.array([D["first"][tuple(k)] for k in K[near]])
        for k, p in zip(self.vox, P[near]): self.add(mujoco.mjtGeom.mjGEOM_BOX, [D["vs"] * 0.47] * 3, p, None, (*np.clip(np.array(D["col"][tuple(k)]) * 1.25, 0, 1), 1), self.scn)
        self.n_vox = self.scn.ngeom

    def add(self, kind, size, pos, mat, rgba, scene=None):
        s = scene or self.ov; g = s.geoms[s.ngeom]; self.mj.mjv_initGeom(g, kind, np.asarray(size, float), np.asarray(pos, float), np.eye(3).ravel() if mat is None else np.asarray(mat, float).ravel(), np.asarray(rgba, np.float32)); s.ngeom += 1; return g

    def line(self, a, b, r, rgb, al=1.0):
        g = self.ov.geoms[self.ov.ngeom]; self.mj.mjv_initGeom(g, self.mj.mjtGeom.mjGEOM_CAPSULE, np.zeros(3), np.zeros(3), np.zeros(9), np.array([*np.array(rgb) / 255.0, al], np.float32))
        self.mj.mjv_connector(g, self.mj.mjtGeom.mjGEOM_CAPSULE, r, np.asarray(a, float), np.asarray(b, float)); g.emission = 0.25; self.ov.ngeom += 1

    def ball(self, p, r, rgb, al=1.0):
        self.add(self.mj.mjtGeom.mjGEOM_SPHERE, [r] * 3, p, None, (*np.array(rgb) / 255.0, al)).emission = 0.5

    def camera_frame(self, T, rgb, s=0.022, r=0.0007, al=1.0):
        c = [T[:3, 3] + T[:3, :3] @ np.array([x * s * 0.9, y * s * 0.52, s]) for x, y in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
        for i in range(4): self.line(T[:3, 3], c[i], r, rgb, al); self.line(c[i], c[(i + 1) % 4], r, rgb, al)

    def petiole(self):
        D = self.D; self.line(D["J"], D["J"] + 0.05 * D["d"], 0.0012, PICK)
        for a in (0.008, 0.012, 0.016, 0.020, 0.025): self.ball(D["J"] + a * D["d"], 0.0024, TEXT)

    def render(self, eye, at, fovy=38.0, n_vox=None, dim=1.0):
        """The voxels (all, or only the first ones while the memory fills), then the marks on top of them."""
        f = at - eye; f = f / np.linalg.norm(f); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f); n = 0.02; top = n * math.tan(math.radians(fovy / 2)); out = []
        self.scn.ngeom = self.n_vox if n_vox is None else n_vox; self.gl.make_current(); rect = self.mj.MjrRect(0, 0, W, H)
        for s in (self.scn, self.ov):
            for c in s.camera: c.pos[:], c.forward[:], c.up[:] = eye, f, u; c.frustum_near, c.frustum_far, c.frustum_bottom, c.frustum_top, c.frustum_center, c.frustum_width = n, 4.0, -top, top, 0.0, 0.0
            a = np.empty((H, W, 3), np.uint8); self.mj.mjr_render(rect, s, self.con); self.mj.mjr_readPixels(a, None, rect, self.con); out.append(a[::-1])
            if self.ov.ngeom == 0: break
        im = np.maximum(out[0] * dim, np.array(BG)).astype(np.float32)
        if len(out) > 1: a = np.clip(out[1].max(2, keepdims=True) / 110.0, 0, 1); im = im * (1 - a) + out[1] * a
        return im.astype(np.uint8)


class Mission:
    """Outside view: the recorded joint and base states of the mission."""

    def __init__(self):
        import mujoco
        from greenhouse_perception.mirror import strip_plugins
        h = json.load(open(RUN + "leaf_cut.header.json")); n, self.nq = h["row_len"], h["nq"]; A = np.memmap(RUN + "leaf_cut.bin", dtype="<f8", mode="r"); self.A = A[:len(A) // n * n].reshape(-1, n); src = os.path.dirname(h["mjcf_source"]); D = os.path.join(TMP, f"model_{os.getpid()}"); os.makedirs(D, exist_ok=True)
        for x in os.listdir(src):
            if not os.path.lexists(os.path.join(D, x)): os.symlink(os.path.join(src, x), os.path.join(D, x))
        open(os.path.join(D, "scene_view.xml"), "w").write(strip_plugins(open(h["mjcf_source"]).read())); self.mj = mujoco; self.m = mujoco.MjModel.from_xml_path(os.path.join(D, "scene_view.xml"))
        self.m.vis.global_.offwidth, self.m.vis.global_.offheight = W, H; self.d = mujoco.MjData(self.m); self.r = mujoco.Renderer(self.m, H, W)

    def stalk_base(self, t, cam, body="petiole_body_a2_L2"):
        """True base of the stalk in the robot's frame (through the camera, whose pose is known in both)."""
        self.d.qpos[:] = self.A[np.searchsorted(self.A[:, 0], t), 1:1 + self.nq]; self.mj.mj_forward(self.m, self.d); c = self.d.camera("d405_color")
        return cam[:3, :3] @ (c.xmat.reshape(3, 3) @ np.diag([1, -1, -1])).T @ (self.d.body(body).xpos - c.xpos) + cam[:3, 3]

    def shot(self, t, at, dist, az, el):
        i = min(np.searchsorted(self.A[:, 0], t), len(self.A) - 1); self.d.qpos[:] = self.A[i, 1:1 + self.nq]; self.mj.mj_forward(self.m, self.d); c = self.mj.MjvCamera(); c.lookat[:] = at; c.distance, c.azimuth, c.elevation = dist, az, el
        self.r.update_scene(self.d, c); return self.r.render().copy()


# ------------------------------------------------------------------------------------------------ voice
SPEECH = dict(
    intro=["How does the robot decide where to put its camera? It uses geometry, and a cost function. There is no learning in this step."],
    target=["First, the target. YOLO finds the sick leaf, and the scan estimates its stalk: a junction point p, and a direction d. The camera must see five points on this line. The estimate is rough. Here, it is {off} millimetres away from the real stalk base."],
    memory=["Second, the occupancy memory. Every depth image goes into a voxel grid with five millimetre cells. An occupied voxel can block a view. Space that was never seen counts as free."],
    candidates=["Third, the candidate views. The robot samples twenty thousand random arm poses, plus a fixed grid. Inverse kinematics points the camera at the target. After the filters, {n} clearly different views are left."],
    rays=["Fourth, ray casting. Rays go from the camera to the five target points. Here they hit occupied voxels, so the visibility is zero.", "This view is clear for both eyes of the stereo camera, so its visibility is one hundred percent."],
    cost=["Fifth, every view gets a cost, J. It rewards visibility, and a view of the stalk from the side, next to the main stem. Distance, arm movement, and leaves in the way of the gripper add cost. The robot starts with the best visibility group. There, the lowest cost wins, if MoveIt finds no collision."],
    loop=["Now the robot moves, takes a picture, and traces the stalk. If that fails, the picture goes into the memory, and all views are scored again. For this leaf, all four views were predicted to be fully visible. Three of them failed. The fourth one gave the cut point."],
    limits=["So this is a simple, greedy rule. It looks where the view is least blocked, not where it learns the most. In four simulated missions, only 31 of 168 close-ups gave a usable cut point. Full next best view planning is future work."])


def voice(D):
    """Speak every text once: TMP/voice.npz (one clip per entry, 22050 Hz)."""
    f, v = os.path.join(TMP, "voice.npz"), os.environ.get("VOICE")
    if os.path.exists(f) or not v: return
    import onnxruntime as ort
    L = ctypes.CDLL("libespeak-ng.so.1"); L.espeak_Initialize(2, 0, None, 0); L.espeak_SetVoiceByName(b"en-us"); L.espeak_TextToPhonemes.restype = ctypes.c_char_p; L.espeak_TextToPhonemes.argtypes = [ctypes.POINTER(ctypes.c_char_p), ctypes.c_int, ctypes.c_int]

    def ipa(t):
        p, o = ctypes.c_char_p(t.encode()), []
        while p.value: o.append(L.espeak_TextToPhonemes(ctypes.byref(p), 1, 2).decode())
        return re.sub(r"\([a-z-]+\)", "", unicodedata.normalize("NFD", " ".join(x for x in o if x))).strip().replace("kaɪnmˈæɾɪks", "kˌɪnəmˈæɾɪks")        # espeak says "kinematics" wrong
    ids = json.load(open(v + ".json"))["phoneme_id_map"]; o = ort.SessionOptions(); o.intra_op_num_threads = 4; m = ort.InferenceSession(v, o, providers=["CPUExecutionProvider"]); clips = {}
    for name, texts in SPEECH.items():
        for i, t in enumerate(texts):
            X = []
            for part in re.findall(r"[^.?!]+[.?!]+", t.format(off=round(1e3 * D["off"]), n=len(D["steps"][0]["V"]))):
                q = " ".join(ipa(w.strip()) + c for w, c in re.findall(r"([^,.:;?!]+)([,.:;?!]?)\s*", part.strip())); assert not {c for c in q if c not in ids}, q
                k = [1, 0] + [n for c in q for n in (*ids[c], 0)] + [2]; a = m.run(None, dict(input=np.array([k], np.int64), input_lengths=np.array([len(k)], np.int64), scales=np.array([0.5, 1.08, 0.333], np.float32)))[0].squeeze()
                X += [a / max(0.01, np.abs(a).max()) * 0.85, np.zeros(int(0.32 * 22050), np.float32)]
            clips[f"{name}_{i}"] = np.concatenate(X[:-1])
    np.savez(f, **clips)


# ------------------------------------------------------------------------------------------------ 2-D: text and charts
_F = {}
def font(size, weight="Regular"):
    if (size, weight) not in _F:
        p = subprocess.run(["fc-match", "-f", "%{file}", f"Lato:style={weight}"], capture_output=True, text=True).stdout; _F[(size, weight)] = ImageFont.truetype(p, size)
    return _F[(size, weight)]


def ease(x): x = min(max(x, 0.0), 1.0); return x * x * (3 - 2 * x)


def shade(im, top=230, bottom=300, k=0.88):
    """Darken the top and bottom edge so that text stays readable on any picture."""
    a = np.zeros(H, np.float32); a[:top] = np.linspace(k, 0, top); a[H - bottom:] = np.maximum(a[H - bottom:], np.clip(np.linspace(0, 1.7 * k, bottom), 0, k)); a = a[:, None, None]
    return (im * (1 - a) + np.array(BG, np.float32) * a).astype(np.uint8)


def write(im, step, title, lines, al=1.0):
    """Step number and title at the top left, the explanation at the bottom left."""
    im = Image.fromarray(im); o = Image.new("RGBA", (W, H), (0, 0, 0, 0)); d = ImageDraw.Draw(o); a = int(255 * al); x = 90
    if step: d.text((x, 62), step, font=font(58, "Bold"), fill=(*PICK, a)); x += int(d.textlength(step, font=font(58, "Bold"))) + 26
    d.text((x, 62), title, font=font(58, "Bold"), fill=(*TEXT, a))
    for i, l in enumerate(lines): assert d.textlength(l, font=font(40)) <= W - 180, l; d.text((90, H - 78 - 56 * (len(lines) - i)), l, font=font(40), fill=(*TEXT, a))
    im.paste(o, (0, 0), o); return np.asarray(im)


def mark(d, p, ok, s=17, w=7):
    """Tick or cross (drawn: the font has none)."""
    x, y = p
    if ok: d.line([(x - s, y), (x - s * 0.25, y + s * 0.75), (x + s, y - s * 0.8)], fill=FREE, width=w, joint="curve")
    else: d.line([(x - s * .8, y - s * .8), (x + s * .8, y + s * .8)], fill=BLOCK, width=w); d.line([(x - s * .8, y + s * .8), (x + s * .8, y - s * .8)], fill=BLOCK, width=w)


def pixel(P, T, K):
    q = T[:3, :3].T @ (np.asarray(P, float) - T[:3, 3]); return np.array([K[0] * q[0] / q[2] + K[2], K[1] * q[1] / q[2] + K[3]])


def screen(P, eye, at, fovy=38.0):
    f = (at - eye) / np.linalg.norm(at - eye); r = np.cross(f, [0, 0, 1]); r /= np.linalg.norm(r); u = np.cross(r, f); q = np.asarray(P, float) - eye; s = H / 2 / math.tan(math.radians(fovy / 2)) / (q @ f)
    return np.array([W / 2 + s * (q @ r), H / 2 - s * (q @ u)])


def orbit(at, az, dist, up): a = math.radians(az); return at + dist * np.array([math.cos(a), math.sin(a), up])


class Film:
    CUTS = (("intro", 7.0), ("target", 8.5), ("memory", 9.0), ("candidates", 10.5), ("rays", 13.0), ("cost", 13.0), ("loop", 13.5), ("limits", 9.5))

    def __init__(self):
        self.D = D = load(); self.w = World(D); self.mission = None; self.dur, self.t0, self.length, _ = self.timing()
        V = D["steps"][0]["V"]; self.pick = V[D["steps"][0]["j"]]; look = lambda v: (v["cam"][:3, 3] - self.w.target) / np.linalg.norm(v["cam"][:3, 3] - self.w.target)
        self.hidden = min((v for v in V if v["visible"] == 0.0 and v["standoff"] > 0.18), key=lambda v: abs(np.degrees(np.arccos(look(v) @ look(self.pick))) - 30))        # a hidden view about 30 deg beside the chosen one
        self.fans = {id(v): [[self.cast(v["cam"][:3, 3] + e * v["cam"][:3, 0], s) for s in self.samples()] for e in (0.0, D["eye"])] for v in (self.hidden, self.pick)}
        for v in (self.hidden, self.pick): assert min(sum(ok for _, ok in f) for f in self.fans[id(v)]) == round(5 * v["visible"])

    @classmethod
    def timing(cls):
        """Scene lengths: long enough for the voice. The pictures of a scene are stretched with it. Returns also [(start of a clip, clip)]."""
        f = os.path.join(TMP, "voice.npz"); Z = dict(np.load(f)) if os.path.exists(f) else {}; dur, at = [], []
        for n, d in cls.CUTS: c = [Z[k] for k in sorted(Z) if k.startswith(n + "_")]; dur.append(max(d * (1.0 if not c else 0.75), len(c) * (max(map(len, c)) / 22050 + 0.9) if c else 0))
        t0 = np.cumsum([0] + dur)
        for (n, _), d, t in zip(cls.CUTS, dur, t0): c = [Z[k] for k in sorted(Z) if k.startswith(n + "_")]; at += [(t + 0.45 + d * i / len(c), x) for i, x in enumerate(c)]
        return dur, t0, float(t0[-1]) + 0.8, at

    def samples(self): return [self.D["J"] + a * self.D["d"] for a in (0.008, 0.012, 0.016, 0.020, 0.025)]

    def frame(self, t):
        i = min(int(np.searchsorted(self.t0, t, side="right")) - 1, len(self.CUTS) - 1); name, base = self.CUTS[i]; x = t - self.t0[i]; im = getattr(self, name)(min(x / self.dur[i], 1) * base, base)
        if x < 0.4 and i: p, d = self.CUTS[i - 1]; a = ease(x / 0.4); im = (getattr(self, p)(d - 1e-3, d) * (1 - a) + im * a).astype(np.uint8)        # short cross-fade
        k = min(1.0, (self.length - t) / 0.7); return (im * k).astype(np.uint8) if k < 1 else im

    # ---- scenes
    def intro(self, x, dur):
        if self.mission is None: self.mission = Mission()
        k = x / dur; im = self.mission.shot(1027 + 19 * k, (3.42, 0.12, 0.62), 1.75 - 0.35 * ease(k), 180 + 14 * k, -9)
        return write(shade(im, 260, 380), "", "How the robot chooses its camera view", ["Close-up view selection by geometry and a cost function. No learning.", "Example: one sick leaf from a recorded simulation mission."])

    def target(self, x, dur):
        D = self.D; p, T = D["scans"][-3]; rgb = np.load(p)["rgb"]; c = pixel(self.w.target, T, D["K"]); z = 1.5 + 2.2 * ease(x / 3.0); h = 480 / z; w = h * W / H
        x0, y0 = np.clip(c[0] - w * 0.5, 0, 848 - w), np.clip(c[1] - h * 0.5, 0, 480 - h); M = np.array([[W / w, 0, -x0 * W / w], [0, H / h, -y0 * H / h]]); im = Image.fromarray(shade(cv2.warpAffine(rgb, M, (W, H), flags=cv2.INTER_CUBIC), 230, 380, 0.92)); d = ImageDraw.Draw(im, "RGBA")
        at = lambda P: tuple(M @ np.array([*pixel(P, T, D["K"]), 1.0])); J, dr = D["J"], D["d"]; a = ease((x - 2.6) / 0.8)
        if a > 0:
            e = at(J + 0.032 * a * dr); s = at(J); d.line([s, e], fill=(*PICK, 255), width=7); v = np.subtract(e, s); n = v / max(np.linalg.norm(v), 1e-6); q = np.array([-n[1], n[0]])
            d.polygon([tuple(np.add(e, 26 * n)), tuple(np.add(e, 15 * q)), tuple(np.subtract(e, 15 * q))], fill=(*PICK, 255)); d.ellipse([s[0] - 15, s[1] - 15, s[0] + 15, s[1] + 15], outline=(*PICK, 255), width=6)
            d.text((s[0] - 34, s[1] - 66), "junction p", font=font(38, "Bold"), fill=PICK, anchor="rs", stroke_width=3, stroke_fill=BG); d.text((e[0] + 44, e[1] + 14), "direction d", font=font(38, "Bold"), fill=PICK, anchor="ls", stroke_width=3, stroke_fill=BG)
        for k, l in enumerate((0.008, 0.012, 0.016, 0.020, 0.025)):
            if x > 4.2 + 0.25 * k: s = at(J + l * dr); d.ellipse([s[0] - 10, s[1] - 10, s[0] + 10, s[1] + 10], fill=TEXT, outline=BG, width=3)
        return write(np.asarray(im), "1", "Target from the scan", ["YOLO finds the sick leaf. The scan estimates its stalk (petiole): junction p and direction d.", "The view target is 5 points, 8 to 25 mm along d.", f"The estimate is rough: here p is {1e3 * D['off']:.0f} mm from the real stalk base."])

    def memory(self, x, dur):
        w = self.w; w.ov.ngeom = 0; k = ease((x - 0.3) / 5.2); n = max(int(np.searchsorted(w.upto, k * (w.upto.max() + 1))), 1); g = min(int(k * (w.upto.max() + 1)) + 1, len(self.D["scans"]))
        im = shade(w.render(orbit(w.target, -158 + 3.2 * x, 0.66, 0.24), w.target + [0, 0, 0.0], n_vox=n), 200, 380, 0.9); im = Image.fromarray(im); d = ImageDraw.Draw(im)
        d.text((W - 90, 72), f"{g} of {len(self.D['scans'])} depth images", font=font(38), fill=MUTED, anchor="ra"); d.text((W - 90, 122), f"{n:,} voxels near the leaf", font=font(38), fill=MUTED, anchor="ra")
        return write(np.asarray(im), "2", "Occupancy memory", ["Every depth image is added to a voxel grid with 5 mm cells. An occupied voxel can block a view.", "Space that was never seen counts as free."])

    def ring(self, d, eye, at, r=30):
        s = screen(self.w.target, eye, at); d.ellipse([s[0] - r, s[1] - r, s[0] + r, s[1] + r], outline=PICK, width=5); return s

    def candidates(self, x, dur):
        w = self.w; w.ov.ngeom = 0; S = self.D["steps"][0]; V = S["V"]; n = int(np.clip((x - 3.4) / 3.6, 0, 1) * len(V)); az = -158 + 3.2 * 9 + 2.2 * x
        for v in V[:n]: w.camera_frame(v["cam"], CAM)
        w.petiole(); at = w.target + np.array([0.03, 0, 0.03]); eye = orbit(at, az, 0.70, 0.26); im = Image.fromarray(shade(w.render(eye, at), 200, 380, 0.9)); d = ImageDraw.Draw(im); self.ring(d, eye, at)
        rows = (("20,000", "random arm poses, plus a grid"), (f"{S['stats'][0]}", "solved by inverse kinematics"), (f"{S['stats'][1]}", "pass the filters"), (f"{len(V)}", "clearly different views"))
        for i, (a, b) in enumerate(rows):
            if x > 0.6 + 1.0 * i: y = 190 + 78 * i; c = CAM if i == 3 else TEXT; d.text((W - 580, y), a, font=font(52, "Bold"), fill=c, anchor="rs"); d.text((W - 560, y), b, font=font(34), fill=c if i == 3 else MUTED, anchor="ls")
        return write(np.asarray(im), "3", "Candidate views", ["Inverse kinematics puts the target on the camera's optical axis, 11 to 22 cm away.", "Filters: line of sight at least 30° off the stalk axis, and 4 cm away from views already tried."])

    def cast(self, cam, sample):
        """(end of the ray, free?) with the rule of viewsearch.visibility."""
        D = self.D; v = sample - cam; L = np.linalg.norm(v); u = v / L
        for t in np.arange(0.02, L - 0.006, 0.004):
            p = cam + t * u
            if tuple(np.floor(p / D["vs"]).astype(int)) in D["col"] and np.linalg.norm(np.cross(p - D["J"], D["d"])) > 0.008: return p, False
        return sample, True

    def rays(self, x, dur):
        w, D = self.w, self.D; first = x < dur / 2; v = self.hidden if first else self.pick; y = x if first else x - dur / 2; T = v["cam"]; w.ov.ngeom = 0; vs = D["vs"]
        for o in (self.hidden, self.pick): w.camera_frame(o["cam"], CAM if o is v else (62, 86, 96), r=0.0008)
        w.petiole(); fan = self.fans[id(v)]
        for i in range(5):
            k = ease((y - 0.8 - 0.45 * i) / 0.45)
            for f, off in zip(fan, (0.0, D["eye"])):
                end, ok = f[i]; e = T[:3, 3] + off * T[:3, 0]
                if k > 0: w.line(e, e + k * (end - e), 0.0006, FREE if ok else BLOCK)
                if k >= 1 and not ok: w.add(w.mj.mjtGeom.mjGEOM_BOX, [vs * 0.5] * 3, (np.floor(end / vs) + 0.5) * vs, None, (*np.array(BLOCK) / 255.0, 1))
        at = w.target + np.array([0.03, -0.055, 0.045]); eye = orbit(at, 176 + 1.0 * x, 0.50, 0.12); im = Image.fromarray(shade(w.render(eye, at, dim=0.5), 200, 380, 0.9)); d = ImageDraw.Draw(im); done = int(np.clip((y - 0.8) / 0.45, 0, 5)); n = [sum(ok for _, ok in f[:done]) for f in fan]
        if done:
            d.text((W - 90, 160), f"v = {min(n)} / 5", font=font(84, "Bold"), fill=BLOCK if first else FREE, anchor="rs"); d.text((W - 90, 214), f"left eye {n[0]}, right eye {n[1]}", font=font(36), fill=MUTED, anchor="rs"); d.text((W - 90, 262), "blocked view" if first else "clear view", font=font(36), fill=MUTED, anchor="rs")
        return write(np.asarray(im), "4", "Ray casting: expected visibility", ["A ray goes from the camera to each target point. It is blocked at the first occupied voxel.", "Both eyes of the stereo camera are checked. The worse one gives the visibility v."])

    def cost(self, x, dur):
        im = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(im); S = self.D["steps"][0]; tier = lambda v: 0 if v["visible"] >= 0.4 else 1 if v["visible"] >= 0.15 else 2; V = sorted(S["V"], key=lambda v: (tier(v), v["cost"]))
        parts = (("J = ", TEXT), ("−2v", FREE), (" − sin θ − min(s, 0.7)", TEXT), (" + 2d + 0.15 Δq", TEXT), (" + min(2, n/800)", BLOCK)); u = 90
        for i, (s, c) in enumerate(parts):
            if x > 0.3 + 0.5 * i: d.text((u, 232), s, font=font(60, "Bold"), fill=c, anchor="ls")
            u += d.textlength(s, font=font(60, "Bold"))
        defs = (("v", "visible share of the target"), ("θ", "angle between line of sight and stalk"), ("s", "stalk seen beside the main stem"), ("d", "camera distance in m"), ("Δq", "largest joint move in rad"), ("n", "leaf points the gripper would push"))
        if x > 2.6:
            for i, (a, b) in enumerate(defs): cx, cy = 90 + 600 * (i % 3), 306 + 54 * (i // 3); d.text((cx, cy), a, font=font(34, "Bold"), fill=TEXT, anchor="ls"); d.text((cx + 58, cy), b, font=font(32), fill=MUTED, anchor="ls")
        x0, y0, bw, sc = 150, 640, 54, 88; n = np.clip((x - 4.0) / 3.0, 0, 1) * len(V)
        if x > 3.6: d.line([(x0 - 20, y0), (x0 + bw * (len(V) + 1.2), y0)], fill=(90, 102, 95), width=2); d.text((x0 - 34, y0 - 10), "J", font=font(34, "Bold"), fill=MUTED, anchor="rs"); d.text((x0 - 34, y0 + 26), "0", font=font(28), fill=MUTED, anchor="rs")
        gap = 0; last = 0; edges = {}
        for i, v in enumerate(V):
            if tier(v) != last: gap += 60; last = tier(v)
            cx = x0 + bw * i + gap; edges.setdefault(tier(v), [cx, cx])[1] = cx + bw - 10
            if i < n: k = ease(n - i); c = PICK if (i == 0 and x > 7.6) else (FREE if tier(v) == 0 else (105, 120, 112)); q = y0 - sc * v["cost"] * k; d.rectangle([cx, min(y0, q), cx + bw - 10, max(y0, q)], fill=c)
        if n >= len(V):
            for k, (a, b) in edges.items(): lab = ("v ≥ 0.40: tried first", "0.15 ≤ v < 0.40: second", "v < 0.15: tried last")[k]; d.text(((a + b) / 2 if k else a, 890), lab, font=font(32), fill=FREE if k == 0 else MUTED, anchor="ms" if k else "ls")
        if x > 7.6: d.text((x0 + bw - 4, y0 - 22), f"chosen: J = −{abs(V[0]['cost']):.2f}", font=font(36, "Bold"), fill=PICK, anchor="ls")
        return write(np.asarray(im), "5", "Cost of every view", ["The lowest cost in the best visibility group wins, if MoveIt finds the arm pose free of collisions."])

    def loop(self, x, dur):
        im = Image.new("RGB", (W, H), BG); d = ImageDraw.Draw(im); why = ("tracing results disagree", "only 1 of 10 traces agrees", "trace leads away from the leaf", "cut point found"); tw, th = 604, 342
        for i, s in enumerate(self.D["steps"]):
            a = ease((x - 0.3 - 2.3 * i) / 0.5)
            if a <= 0: continue
            ok = i == 3; px, py = 90 + (tw + 22) * (i % 2), 166 + (th + 22) * (i // 2); z = 1.6; x0, y0 = 424 * (1 - 1 / z), 240 * (1 - 1 / z); p = Image.fromarray(s["rgb"]).resize((tw, th), Image.LANCZOS, box=(x0, y0, 848 - x0, 480 - y0))
            if ok:
                c = (pixel(s["end"]["cut_odom"], s["cam"], self.D["K"]) - (x0, y0)) * z * tw / 848; q = ImageDraw.Draw(p)
                if x > 8.6: q.ellipse([c[0] - 13, c[1] - 13, c[0] + 13, c[1] + 13], outline=PICK, width=5); q.line([(c[0] - 26, c[1]), (c[0] + 26, c[1])], fill=PICK, width=3); q.line([(c[0], c[1] - 26), (c[0], c[1] + 26)], fill=PICK, width=3)
            im.paste(Image.blend(Image.new("RGB", (tw, th), BG), p, a), (px, py)); d.text((px + 16, py + 40), f"View {i + 1}", font=font(34, "Bold"), fill=TEXT, anchor="ls", stroke_width=4, stroke_fill=BG)
            if x > 0.3 + 2.3 * i + 1.2: d.rectangle([px, py + th - 56, px + tw, py + th], fill=BG); d.rectangle([px, py + th - 56, px + tw, py + th], outline=FREE if ok else (60, 72, 66), width=2); mark(d, (px + 34, py + th - 28), ok, 13, 6); d.text((px + 66, py + th - 17), why[i], font=font(31), fill=FREE if ok else TEXT, anchor="ls")
        rows = (("Look", "Move to the view, take the", "depth picture, trace the stalk."), ("Update", "If that fails, add the picture", "to the voxel memory."), ("Repeat", "Score all views again. At most", "6 views in one attempt."))
        for i, (a, b, c) in enumerate(rows):
            if x > 0.6 + 2.0 * i: y = 212 + 190 * i; d.text((1384, y), a, font=font(44, "Bold"), fill=PICK, anchor="ls"); d.text((1384, y + 52), b, font=font(33), fill=TEXT, anchor="ls"); d.text((1384, y + 94), c, font=font(33), fill=TEXT, anchor="ls")
        return write(np.asarray(im), "6", "Look, update, repeat", ["Predicted visibility was 100 % in all 4 views. Only view 4 gave a cut point, and the leaf was cut."] if x > 9.6 else ["Recorded pictures of the same leaf:"])

    def limits(self, x, dur):
        w = self.w; w.ov.ngeom = 0; at = w.target; im = Image.fromarray(w.render(orbit(at, -150 + 2.0 * x, 0.66, 0.24), at, dim=0.25)); d = ImageDraw.Draw(im)
        rows = (("Greedy:", "it asks where the view is least blocked, not where it learns the most."), ("Optimistic:", "space that was never seen counts as free."), ("No stop rule:", "hidden views are tried last, but they are still tried."))
        for i, (a, b) in enumerate(rows):
            k = ease((x - 0.6 - 1.3 * i) / 0.5); y = 300 + 118 * i; c = lambda q: tuple(int(BG[j] + (q[j] - BG[j]) * k) for j in range(3))
            if k > 0: d.text((90, y), a, font=font(46, "Bold"), fill=c(PICK), anchor="ls"); d.text((400, y), b, font=font(42), fill=c(TEXT), anchor="ls")
        if x > 5.0: d.text((90, 760), "31 of 168", font=font(100, "Bold"), fill=TEXT, anchor="ls"); d.text((560, 760), "close-ups gave a usable cut point (4 simulated missions)", font=font(42), fill=MUTED, anchor="ls")
        return write(np.asarray(im), "", "A simple view rule, not full next-best-view planning", ["Future work: next-best-view planning, which picks the view with the highest information gain."] if x > 6.2 else [])


FILM = []
def segment(a):
    i, n0, n1, out = a; FILM or FILM.append(Film()); f = FILM[0]; p = subprocess.Popen(["ffmpeg", "-y", "-loglevel", "error", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{W}x{H}", "-r", str(FPS), "-i", "-", "-an", "-c:v", "libx264", "-preset", "medium", "-crf", "19", "-pix_fmt", "yuv420p", out], stdin=subprocess.PIPE)
    for n in range(n0, n1): p.stdin.write(f.frame(n / FPS).tobytes())
    p.stdin.close(); assert p.wait() == 0; return out


def main():
    D = load(); voice(D); _, t0, length, clips = Film.timing(); print("length", round(length, 1), "scenes", {n: round(float(t), 1) for (n, _), t in zip(Film.CUTS, t0)})
    if sys.argv[1] == "still":
        f = Film()
        for s in sys.argv[2:]: cv2.imwrite(os.path.join(TMP, f"still_{float(s):05.1f}.jpg"), f.frame(float(s))[:, :, ::-1])
        return
    out, n, k = sys.argv[2], int(length * FPS), 3; e = np.linspace(0, n, 4 * k + 1).astype(int); sound = []
    with ProcessPoolExecutor(k) as ex: parts = list(ex.map(segment, [(i, e[i], e[i + 1], os.path.join(TMP, f"part{i:02d}.mp4")) for i in range(4 * k)]))
    open(os.path.join(TMP, "parts.txt"), "w").write("".join(f"file '{p}'\n" for p in parts))
    if clips:
        a = np.zeros(int(length * 22050) + 1, np.float32)
        for t, c in clips: j = int(t * 22050); assert not a[j:j + len(c)].any() and j + len(c) < len(a); a[j:j + len(c)] = c
        w = wave.open(os.path.join(TMP, "voice.wav"), "wb"); w.setnchannels(1); w.setsampwidth(2); w.setframerate(22050); w.writeframes((a * 32767).astype("<i2").tobytes()); w.close(); sound = ["-i", os.path.join(TMP, "voice.wav"), "-c:a", "aac", "-b:a", "128k", "-ar", "44100"]
        open(os.path.splitext(out)[0] + "_narration.md", "w").write("# How the robot chooses its camera view: narration of the video\n\nSimulation (mission real_c17, one sick leaf). Nothing has run on the real robot.\n" + "".join(f"\n## {int(t) // 60}:{int(t) % 60:02d}\n\n" + "\n\n".join(SPEECH[c]).format(off=round(1e3 * D["off"]), n=len(D["steps"][0]["V"])) + "\n" for (c, _), t in zip(Film.CUTS, t0)))
    subprocess.run(["ffmpeg", "-y", "-loglevel", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(TMP, "parts.txt"), *sound, "-c:v", "copy", "-movflags", "+faststart", out], check=True); print("wrote", out)


if __name__ == "__main__":
    main()
