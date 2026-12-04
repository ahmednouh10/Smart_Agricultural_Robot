#!/usr/bin/env python3
"""Tomato aisle world for the MuJoCo model (generate_mjcf.py --world tomato_aisle). Config: config/tomato_aisle.yaml.

One straight aisle along +x (centre line y = 0, the robot starts at x = 0 facing +x) between two raised beds with young
tomato plants on both sides: stems with nodes, compound leaves (rachis + pinnate, serrated, curved and drooping leaflets,
generated here as meshes from leaflet outlines), fruit trusses (flattened spheres, red / orange / green, calyx), twine
strings to a crop wire, tunnel hoops. Every plant part the robot never touches is visual only (contype = conaffinity = 0).

Target leaves (old, yellowing, spotted lower leaves the robot prunes), 3 work areas x 2 sides x 2 heights:
  petiole_body_<id>  plant side of the petiole: 3 spring slides (compliant petiole base), collision capsule petiole_<id>
                     (contype 0, conaffinity 1: touches only the robot) around the cut point, the only part the jaws touch
  leaf_<id>          the leaf: free body, rachis in 3 segments joined by 2+2 spring hinges (droops, flexes, falls)
  leaf_weld_<id>     weld equality leaf <-> petiole body. The greenhouse.leaf_cut plugin (package greenhouse_mujoco_plugins)
                     deactivates it when both shear jaws press the petiole with the cut force: the leaf falls.
Falling leaves land on the beds / floor (contype 2 on the leaf, conaffinity 2 on the beds and an invisible floor plane);
they do not touch the robot. The robot's own contacts (explicit wheel pairs) are unchanged.

Each target is designed with the analytic IK of the arm (tools/arm_ik.py, the same IK the mission uses): the petiole
azimuth is the one the jaw plane can cross at the chosen wrist pitch from the area's stop pose, and the target must stay
reachable (lift and singularity margins) for stop errors. The design goes to the manifest (<out>.aisle.json).
Pure XML + numpy (system Python), deterministic (fixed seed)."""
import json, math, os, struct, sys, zlib
import xml.etree.ElementTree as ET
import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(os.path.realpath(os.path.join(HERE, "tomato_aisle.py")))   # source tree (symlink-install)
TOOLS = os.path.normpath(os.path.join(PKG, "..", "..", "..", "tools"))            # ros2_ws/tools (arm_ik.py)


def f4(v, d=5):
    return " ".join(f"{float(x):.{d}g}" for x in np.ravel(v))


def unit(v):
    v = np.asarray(v, float); n = np.linalg.norm(v); return v / n if n > 0 else v


def Rz(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])


def Ry(a):
    c, s = math.cos(a), math.sin(a); return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def Rx(a):
    c, s = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def quat(R):
    t = np.trace(R)
    if t > 0:
        s = 2 * math.sqrt(t + 1); q = [0.25 * s, (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s]
    else:
        i = int(np.argmax(np.diag(R)))
        if i == 0:
            s = 2 * math.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2]); q = [(R[2, 1] - R[1, 2]) / s, 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s]
        elif i == 1:
            s = 2 * math.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2]); q = [(R[0, 2] - R[2, 0]) / s, (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s]
        else:
            s = 2 * math.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1]); q = [(R[1, 0] - R[0, 1]) / s, (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s]
    q = np.array(q); q /= np.linalg.norm(q); return q if q[0] >= 0 else -q


# ====================================================================================================== textures (PNG)
def write_png(path, rgb):
    """Minimal PNG writer (8-bit RGB), no PIL needed."""
    h, w, _ = rgb.shape; raw = b"".join(b"\x00" + rgb[i].tobytes() for i in range(h))
    chunk = lambda t, d: struct.pack(">I", len(d)) + t + d + struct.pack(">I", zlib.crc32(t + d) & 0xFFFFFFFF)
    with open(path, "wb") as f:
        f.write(b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 2, 0, 0, 0))
                + chunk(b"IDAT", zlib.compress(raw, 9)) + chunk(b"IEND", b""))


def _noise(rng, n, cells):
    g = rng.random((cells + 1, cells + 1)); x = np.linspace(0, cells, n, endpoint=False)
    i = x.astype(int); f = x - i; f = f * f * (3 - 2 * f)
    a = g[i][:, i] * (1 - f)[None, :] + g[i][:, i + 1] * f[None, :]
    b = g[i + 1][:, i] * (1 - f)[None, :] + g[i + 1][:, i + 1] * f[None, :]
    return a * (1 - f)[:, None] + b * f[:, None]


def leaf_textures(folder):
    """leaf.png: light grey with veins (tinted by the material colour); leaf_old.png: yellowing leaf with brown
    early-blight-like lesions (used untinted). u (image x) runs along the leaflet midrib, v = 0.5 is the midrib."""
    os.makedirs(folder, exist_ok=True)
    out = {k: os.path.join(folder, f"{k}.png") for k in ("leaf", "leaf_old")}
    if all(os.path.exists(p) for p in out.values()): return out
    rng = np.random.default_rng(5); n = 256
    yy, xx = np.mgrid[0:n, 0:n] / n
    vein = np.zeros((n, n))
    vein = np.maximum(vein, np.clip(1 - np.abs(yy - 0.5) / 0.012, 0, 1))                          # midrib
    for k in range(1, 10):                                                                       # lateral veins
        u0 = k / 10.0
        for sgn in (1, -1):
            v_line = 0.5 + sgn * (xx - u0) / 0.30 * 0.5                                          # towards the tip
            m = (xx >= u0) & (xx <= u0 + 0.30)
            vein = np.maximum(vein, m * np.clip(1 - np.abs(yy - v_line) / 0.006, 0, 1) * 0.7)
    base = 0.80 + 0.07 * (_noise(rng, n, 6) - 0.5) + 0.04 * (_noise(rng, n, 24) - 0.5)
    g = np.clip(base + 0.16 * vein, 0, 1)
    write_png(out["leaf"], (np.stack([g, g, g], -1) * 255).astype(np.uint8))
    # old leaf: yellow-green, chlorosis towards the margin, brown lesions with yellow halo
    edge = np.abs(yy - 0.5) * 2
    col = np.stack([0.55 + 0.25 * edge, 0.62 + 0.05 * edge, 0.20 + 0.0 * edge], -1)
    col *= (0.92 + 0.16 * (_noise(rng, n, 8) - 0.5))[..., None]
    col = col + 0.12 * vein[..., None] * np.array([0.6, 0.6, 0.3])
    for _ in range(14):
        cx, cy, r = rng.uniform(0.1, 0.95), rng.uniform(0.15, 0.85), rng.uniform(0.02, 0.05)
        d = np.hypot(xx - cx, (yy - cy)) / r
        halo = np.clip(1.6 - d, 0, 1) * (d > 0.9)
        col = col * (1 - 0.5 * halo[..., None]) + 0.5 * halo[..., None] * np.array([0.85, 0.78, 0.25])
        ring = 0.75 + 0.25 * np.cos(d * 9)
        spot = (d < 1.0)[..., None]
        col = np.where(spot, np.array([0.36, 0.25, 0.11]) * ring[..., None], col)
    write_png(out["leaf_old"], (np.clip(col, 0, 1) * 255).astype(np.uint8))
    return out


# ====================================================================================================== meshes
class Mesh:
    def __init__(self): self.v, self.n, self.t, self.f = [], [], [], []

    def grid(self, P, T=None, double=True, flip=False):
        """Quad grid P (R, C, 3) -> triangles; normals from the grid; double = both sides (thin leaf blades)."""
        R, C, _ = P.shape
        du = np.gradient(P, axis=0); dw = np.gradient(P, axis=1)
        N = np.cross(du, dw); N /= np.maximum(np.linalg.norm(N, axis=-1, keepdims=True), 1e-12)
        if flip: N = -N
        if T is None: T = np.zeros((R, C, 2))
        def add(Pp, Nn, rev):
            b = len(self.v); self.v.extend(Pp.reshape(-1, 3)); self.n.extend(Nn.reshape(-1, 3)); self.t.extend(T.reshape(-1, 2))
            for i in range(R - 1):
                for j in range(C - 1):
                    a, bb, c, d = b + i * C + j, b + (i + 1) * C + j, b + (i + 1) * C + j + 1, b + i * C + j + 1
                    self.f += [(a, c, bb), (a, d, c)] if rev else [(a, bb, c), (a, c, d)]
        add(P, N, flip)
        if double: add(P - 0.0002 * N, -N, not flip)

    def shift(self, o):
        m = Mesh(); m.v = [np.asarray(v) - o for v in self.v]; m.n, m.t, m.f = self.n, self.t, self.f; return m

    def asset(self, parent, name):
        V = np.array(self.v); a = dict(name=name, vertex=f4(V, 5), normal=f4(np.array(self.n), 3),
                                       face=" ".join(f"{i} {j} {k}" for i, j, k in self.f), inertia="shell")
        if self.t: a["texcoord"] = f4(np.array(self.t), 3)
        ET.SubElement(parent, "mesh", **a)
        return name


def leaflet(p, phi, side, length, beta, droop, cup, curl, twist, rows=11):
    """Leaflet grid attached at rachis point p (rachis pitch phi in the leaf's x-z plane): ovate, pointed, serrated."""
    t3 = np.array([math.cos(phi), 0, math.sin(phi)]); y = np.array([0, 1.0, 0]); n = np.array([-math.sin(phi), 0, math.cos(phi)])
    u = unit(math.cos(beta) * t3 + math.sin(beta) * side * y - math.tan(droop) * n)
    w = unit(np.cross(n, u)); nn = unit(np.cross(u, w))
    ts = np.linspace(0, 1, rows); xs = np.array([-1, -0.5, 0, 0.5, 1.0])
    P = np.zeros((rows, 5, 3)); T = np.zeros((rows, 5, 2))
    for i, t in enumerate(ts):
        hw = 0.5 * 0.5 * length * max(0.05, math.sin(math.pi * t ** 0.8)) ** 0.85
        wt = math.cos(twist * t) * w + math.sin(twist * t) * nn
        for j, x in enumerate(xs):
            s_ = 0.84 if (abs(x) == 1 and i % 2 == 1 and 0 < i < rows - 1) else 1.0             # serrated margin
            P[i, j] = p + t * length * u + x * hw * s_ * wt + nn * (cup * x * x * hw - curl * t * t * length)
            T[i, j] = (t, 0.5 + 0.5 * x * s_)
    return P, T


def compound_leaf(rng, L, rise, droop, tube=True, specs=None, straight=0.0):
    """A tomato compound leaf in its own frame (origin = petiole base on the stem axis, x = horizontal direction, z up).
    Returns rachis curve sampler and leaflets [(s_attach, grid P, texcoords T)]. specs (list, optional) receives one dict per
    leaflet (attachment point, rachis pitch, side, length, angles, kind): the photo leaflets are built from it."""
    ns = 41; s = np.linspace(0, L, ns)
    if straight > 0:                       # A4.5: the drawn petiole follows the physical capsule axis (straight, pitch = rise) up to straight * L, then droops as before
        phi = rise - droop * (np.clip(s - straight * L, 0, None) / (L * (1 - straight))) ** 1.4
    else: phi = rise - droop * (s / L) ** 1.4
    ds = np.diff(s); x = np.concatenate([[0], np.cumsum(ds * np.cos(0.5 * (phi[1:] + phi[:-1])))])
    z = np.concatenate([[0], np.cumsum(ds * np.sin(0.5 * (phi[1:] + phi[:-1])))])
    curve = np.stack([x, np.zeros_like(x), z], -1)
    at = lambda sv: (np.array([np.interp(sv, s, curve[:, k]) for k in range(3)]), float(np.interp(sv, s, phi)))
    lf = []
    jit = lambda a, b: rng.uniform(a, b)

    def mk(p, phi, side, length, beta, droop, cup, curl, twist, rows=11, sa=0.0):       # records the spec, then as before
        if specs is not None:
            specs.append(dict(p=np.array(p, float), phi=float(phi), side=int(side), length=float(length), beta=float(beta), droop=float(droop),
                              cup=float(cup), curl=float(curl), twist=float(twist), rows=rows, sa=float(sa),
                              kind="tip" if beta == 0.0 else ("small" if rows < 11 else "main")))
        return leaflet(p, phi, side, length, beta, droop, cup, curl, twist, rows)
    for frac, size, beta in ((0.38, 0.26, 68), (0.57, 0.32, 58), (0.76, 0.33, 48)):          # 3 leaflet pairs
        for side in (1, -1):
            sa = (frac + jit(-0.015, 0.015)) * L; p, ph = at(sa)
            lf.append((sa, *mk(p, ph, side, size * L * jit(0.88, 1.1), math.radians(beta + jit(-8, 8)), math.radians(jit(12, 30)),
                                    jit(0.05, 0.25), jit(0.05, 0.18), jit(-0.4, 0.4), sa=sa)))
    for frac in (0.475, 0.665):                                                                # small interstitial leaflets
        for side in (1, -1):
            sa = frac * L; p, ph = at(sa)
            lf.append((sa, *mk(p, ph, side, 0.09 * L * jit(0.7, 1.2), math.radians(jit(60, 85)), math.radians(jit(5, 20)),
                                    0.1, 0.05, 0.0, rows=7, sa=sa)))
    p, ph = at(L * 0.985)
    lf.append((L, *mk(p, ph, 1, 0.36 * L * jit(0.9, 1.1), 0.0, math.radians(jit(5, 20)), jit(0.05, 0.2), jit(0.05, 0.15),
                           jit(-0.3, 0.3), sa=L)))
    return s, curve, at, lf


def tube_grid(curve, r0, r1, s_all, s_lo, s_hi):
    """Square-section tube (petiole / rachis) along the part s_lo..s_hi of the curve, radius r0 -> r1 over the leaf."""
    m = (s_all >= s_lo - 1e-9) & (s_all <= s_hi + 1e-9); idx = np.where(m)[0]
    if len(idx) < 2: return None
    C = curve[idx]; L = s_all[-1]; ang = np.linspace(0, 2 * math.pi, 7)
    P = np.zeros((len(idx), len(ang), 3))
    for k, i in enumerate(idx):
        t = unit(curve[min(i + 1, len(curve) - 1)] - curve[max(i - 1, 0)])
        e1 = unit(np.cross(t, [0, 1.0, 0])); e2 = np.cross(t, e1); r = r0 + (r1 - r0) * s_all[i] / L
        for j, a in enumerate(ang): P[k, j] = C[k] + r * (math.cos(a) * e1 + math.sin(a) * e2)
    return P


def calyx_mesh():
    m = Mesh(); n = 6
    for k in range(n):
        a = 2 * math.pi * k / n
        d = np.array([math.cos(a), math.sin(a), 0]); w = np.array([-math.sin(a), math.cos(a), 0])
        ts = np.linspace(0, 1, 6); P = np.zeros((6, 3, 3))
        for i, t in enumerate(ts):
            hw = 0.0035 * (1 - t) ** 0.8 + 0.0003
            for j, x in enumerate((-1, 0, 1)):
                P[i, j] = d * 0.019 * t + w * x * hw + np.array([0, 0, 0.004 * t - 0.009 * t * t + 0.002 * (1 - abs(x))])
        m.grid(P)
    P = np.zeros((2, 7, 3))                                                                    # stalk stub
    for j, a in enumerate(np.linspace(0, 2 * math.pi, 7)):
        P[0, j] = [0.0016 * math.cos(a), 0.0016 * math.sin(a), 0.0]; P[1, j] = [0.0013 * math.cos(a), 0.0013 * math.sin(a), 0.008]
    m.grid(P, double=False, flip=True)
    return m


# ====================================================================================================== photo leaflets
class PhotoLibrary:
    """PlantVillage leaf photos (meshes/leaf_photos, built by leaf_photo_lib.py): outline grid + texture per photo, in the
    leaflet frame (origin = leaflet base, a axis = base -> tip, unit = base-tip distance). numpy only."""

    def __init__(self, folder):
        j = json.load(open(os.path.join(folder, "leaf_lib.json")))
        self.folder = os.path.abspath(folder); self.n = int(j["grid"]); self.photos = {p["name"]: p for p in j["photos"]}
        self.by_class = {}
        for p in j["photos"]: self.by_class.setdefault(p["cls"], []).append(p["name"])
        self._outline, self._declared = {}, set()

    def declare(self, asset, name):
        """texture + material of one photo (once)."""
        if name in self._declared: return
        p = self.photos[name]; self._declared.add(name)
        ET.SubElement(asset, "texture", name=f"ph_{name}", type="2d", file=os.path.join(self.folder, p["texture"]))
        ET.SubElement(asset, "material", name=f"ph_{name}", texture=f"ph_{name}", rgba="1 1 1 1", specular="0.08", shininess="0.15")

    def outline(self, name, grid):
        """(A, B, UV, F): vertex coordinates in the leaflet frame (units of the base-tip distance), texcoords, front faces (CCW seen
        from the +normal side) of the outline mask reduced to grid x grid cells."""
        key = (name, grid)
        if key in self._outline: return self._outline[key]
        p = self.photos[name]; n = self.n
        m = np.unpackbits(np.frombuffer(__import__("base64").b64decode(p["mask"]), np.uint8))[: n * n].reshape(n, n).astype(bool)
        e = np.linspace(0, n, grid + 1).round().astype(int)                            # any grid size: block mean over [e_i, e_i+1)
        I = np.pad(np.cumsum(np.cumsum(m.astype(float), 0), 1), ((1, 0), (1, 0)))
        blk = I[np.ix_(e[1:], e[1:])] - I[np.ix_(e[:-1], e[1:])] - I[np.ix_(e[1:], e[:-1])] + I[np.ix_(e[:-1], e[:-1])]
        cell = blk / np.outer(np.diff(e), np.diff(e)) >= 0.5
        vid, V, F = {}, [], []

        def v(i, j):
            if (i, j) not in vid: vid[(i, j)] = len(V); V.append((j / grid, i / grid))                # image coords (x right, y down), 0..1
            return vid[(i, j)]
        for i in range(grid):
            for j in range(grid):
                if cell[i, j]:
                    a, b, c, d = v(i, j), v(i, j + 1), v(i + 1, j + 1), v(i + 1, j)
                    F += [(a, d, c), (a, c, b)]                                                       # y down in the image -> CCW in the frame
        V = np.array(V); bs, tp = np.array(p["base"]), np.array(p["tip"])
        d = np.stack([V[:, 0] - bs[0], -(V[:, 1] - bs[1])], 1); ut = np.array([tp[0] - bs[0], -(tp[1] - bs[1])]); Lp = float(np.linalg.norm(ut)); ut /= Lp
        A = (d @ ut) / Lp; B = (d @ np.array([-ut[1], ut[0]])) / Lp
        UV = np.stack([V[:, 0], V[:, 1]], 1)
        self._outline[key] = (A, B, UV, np.array(F, int)); return self._outline[key]


def photo_leaflet(lib, name, grid, spec, width_scale=0.8, length_scale=1.0):
    """Mesh (both sides) of one photo leaflet, bent like leaflet(): same attachment point p, droop / cup / curl / twist.
    The photo's leaflet base sits exactly on spec['p'] (the rachis attachment point)."""
    A, B, UV, F = lib.outline(name, grid)
    p, phi, side, beta, droop = spec["p"], spec["phi"], spec["side"], spec["beta"], spec["droop"]
    t3 = np.array([math.cos(phi), 0, math.sin(phi)]); y = np.array([0, 1.0, 0]); n = np.array([-math.sin(phi), 0, math.cos(phi)])
    u = unit(math.cos(beta) * t3 + math.sin(beta) * side * y - math.tan(droop) * n); w = unit(np.cross(n, u)); nn = unit(np.cross(u, w))
    ln = spec["length"] * length_scale; a = A * ln; lat = B * ln * width_scale
    tw = spec["twist"] * A
    wv = np.cos(tw)[:, None] * w[None, :] + np.sin(tw)[:, None] * nn[None, :]
    P = (p[None, :] + a[:, None] * u[None, :] + lat[:, None] * wv
         + nn[None, :] * (spec["cup"] * lat ** 2 / (0.25 * ln) - spec["curl"] * A ** 2 * ln)[:, None])
    N = np.zeros_like(P); tri = P[F]; fn = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    for c in range(3): np.add.at(N, F[:, c], fn)
    N /= np.maximum(np.linalg.norm(N, axis=1, keepdims=True), 1e-12)
    m = Mesh(); nv = len(P)
    m.v = list(P) + list(P - 0.0002 * N); m.n = list(N) + list(-N); m.t = list(UV) + list(UV)
    m.f = [tuple(f) for f in F] + [(f[0] + nv, f[2] + nv, f[1] + nv) for f in F]
    return m


# ====================================================================================================== target design (IK)
class Designer:
    """Petiole azimuth, stop pose and reach checks with the arm's analytic IK (tools/arm_ik.py)."""

    def __init__(self, urdf_path, footprint_to_base, cfg):
        sys.path.insert(0, TOOLS)
        import arm_ik                                    # noqa: E402  (the arm's analytic IK, parsed from the URDF)
        self.ik = arm_ik.ArmIK(urdf_path); self.h = np.asarray(footprint_to_base, float); self.c = cfg

    def wrist_R(self, q):
        return Rz(q[1] + q[2]) @ self.ik.R_w @ Ry(q[3])

    def solve(self, p_world, theta, base=(0.0, 0.0, 0.0), branch=None, seed=None):
        bx, by, byaw = base
        p_b = Rz(byaw).T @ (np.asarray(p_world) - np.array([bx, by, 0.0])) - self.h
        sols = self.ik.solve(p_b, theta)
        if branch is not None: sols = [s for s in sols if s["branch"] == branch]
        if not sols: return None
        if seed is not None: sols.sort(key=lambda s: float(np.abs(s["q"] - seed).sum()))
        else: sols.sort(key=lambda s: -abs(s["sin_phi"]))
        s = dict(sols[0]); R = Rz(byaw) @ self.wrist_R(s["q"]); s["approach"] = R[:, 0]; s["normal"] = R[:, 2]
        return s

    def design(self, stem_xy, z_cut, side, theta, rise, s_c, x_stop):
        """Fixed point: petiole azimuth psi so that the jaw plane at the IK solution crosses the petiole squarely."""
        psi = -side * math.pi / 2                                                    # straight towards the aisle
        sol = None
        for _ in range(40):
            d = np.array([math.cos(rise) * math.cos(psi), math.cos(rise) * math.sin(psi), math.sin(rise)])
            S = np.array([stem_xy[0], stem_xy[1], z_cut - s_c * math.sin(rise)]); C = S + s_c * d
            sol = self.solve(C, theta, (x_stop, 0, 0), branch=sol["branch"] if sol else None)
            if sol is None: return None
            a = sol["approach"]; psi_new = math.atan2(-a[1], -a[0])                  # petiole points against the approach
            if abs((psi_new - psi + math.pi) % (2 * math.pi) - math.pi) < 1e-7: psi = psi_new; break
            psi = psi_new
        d = np.array([math.cos(rise) * math.cos(psi), math.cos(rise) * math.sin(psi), math.sin(rise)])
        S = np.array([stem_xy[0], stem_xy[1], z_cut - s_c * math.sin(rise)]); C = S + s_c * d
        sol = self.solve(C, theta, (x_stop, 0, 0), branch=sol["branch"])
        dev = math.degrees((psi + side * math.pi / 2 + math.pi) % (2 * math.pi) - math.pi)
        pre = C - self.c["approach_offset"] * sol["approach"]
        sol_pre = self.solve(pre, theta, (x_stop, 0, 0), branch=sol["branch"], seed=sol["q"])
        if sol_pre is None: return None
        # robustness: stop errors
        e = self.c["stop_error_check"]; worst = dict(min_abs_sin_phi=9.0, lift_min=9.0, lift_max=-9.0, max_cross_loss_deg=0.0)
        ok_rob = True
        for dx in (-e["dx"], 0, e["dx"]):
            for dy in (-e["dy"], 0, e["dy"]):
                for dyaw in (-e["dyaw_deg"], 0, e["dyaw_deg"]):
                    b = (x_stop + dx, dy, math.radians(dyaw))
                    for P_, sd in ((C, sol["q"]), (pre, sol_pre["q"])):
                        s2 = self.solve(P_, theta, b, branch=sol["branch"], seed=sd)
                        if s2 is None or not s2["within_limits"]: ok_rob = False; continue
                        worst["min_abs_sin_phi"] = min(worst["min_abs_sin_phi"], abs(s2["sin_phi"]))
                        worst["lift_min"] = min(worst["lift_min"], s2["q"][0]); worst["lift_max"] = max(worst["lift_max"], s2["q"][0])
                        cr = math.degrees(math.asin(min(1, abs(float(d @ s2["normal"])))))
                        worst["max_cross_loss_deg"] = max(worst["max_cross_loss_deg"], math.degrees(math.asin(min(1, abs(float(d @ sol["normal"]))))) - cr)
        lo, hi = self.ik.limits[0]; m = self.c["lift_margin"]
        ok_nom = (lo + m <= sol["q"][0] <= hi - m and lo + m <= sol_pre["q"][0] <= hi - m
                  and abs(sol["sin_phi"]) >= self.c["min_sin_phi"] and abs(sol_pre["sin_phi"]) >= self.c["min_sin_phi"])
        ok_rob = ok_rob and worst["min_abs_sin_phi"] >= 0.1 and worst["lift_min"] >= lo and worst["lift_max"] <= hi
        cross = math.degrees(math.asin(min(1, abs(float(d @ sol["normal"])))))
        return dict(psi=psi, dev_deg=dev, S=S, C=C, d=d, pre=pre, sol=sol, sol_pre=sol_pre, cross_deg=cross,
                    ok=ok_nom and ok_rob and abs(dev) <= self.c["max_petiole_dev_deg"], ok_nominal=ok_nom, ok_robust=ok_rob, worst=worst)


# ====================================================================================================== the world
class TomatoAisle:
    def __init__(self, cfg_path, urdf_path, footprint_to_base, out_path, record=""):
        self.cfg = yaml.safe_load(open(cfg_path)); self.cfg_path = os.path.abspath(cfg_path)
        self.rng = np.random.default_rng(self.cfg["seed"]); self.out = os.path.abspath(out_path); self.record = record
        self.des = Designer(urdf_path, footprint_to_base, self.cfg["target"])
        self.targets, self.areas, self.qpos_extra = [], [], []
        pc = self.cfg.get("photo_leaves") or {}                                  # perception step: photo leaflets (leaf_photo_lib.py)
        self.pc = pc if pc.get("enabled") else None
        self.photo = PhotoLibrary(os.path.join(PKG, "..", "meshes", "leaf_photos")) if self.pc else None
        self.photo_leaves, self.target_photo, self._photo_types = [], {}, {}      # manifest: healthy + distractor leaves, target leaflets
        lay = self.cfg["layout"]
        self.y_line = lay["aisle_width"] / 2 + lay["line_from_edge"]
        self.y_far = lay["aisle_width"] / 2 + lay["bed_width"] - lay["line_from_edge"]
        self.bed_top = lay["bed_height"]
        n, sp, x0 = lay["n_plants"], lay["plant_spacing"], lay["x_first"]
        self.lines = {"left": [x0 + i * sp for i in range(n)], "right": [x0 + lay["right_line_shift"] + i * sp for i in range(n)]}
        self._plan_targets()

    # -------------------------------------------------------------- targets and stops
    def _plan_targets(self):
        T = self.cfg["target"]; th = math.radians(T["pitch_deg"]); rng = np.random.default_rng(self.cfg["seed"] + 1)
        for a, i_left in enumerate(self.cfg["target_plants"][: self.cfg["areas"]]):
            xl = self.lines["left"][i_left]
            ir = int(np.argmin([abs(x - xl) for x in self.lines["right"]])); xr = self.lines["right"][ir]
            specs = []
            for side, sgn, xs_, ip in (("left", 1, xl, i_left), ("right", -1, xr, ir)):
                stem = (xs_ + rng.uniform(-0.004, 0.004), sgn * self.y_line)
                for k, zc in enumerate(T["cut_heights"]):
                    specs.append(dict(side=side, sgn=sgn, stem=stem, plant=ip, k=k,
                                      z=zc + rng.uniform(-0.015, 0.015), rise=math.radians(rng.uniform(*T["petiole_rise_deg"])),
                                      L=rng.uniform(*T["length"])))
            best = None
            for x_stop in np.arange(xl - 0.45, xl + 0.10, 0.005):
                res = [self.des.design(s["stem"], s["z"], s["sgn"], th, s["rise"], T["cut_distance"], x_stop) for s in specs]
                if any(r is None or not r["ok"] for r in res): continue
                score = max(abs(r["dev_deg"]) for r in res)
                if best is None or score < best[0]: best = (score, x_stop, res)
            if best is None: raise RuntimeError(f"tomato_aisle: no stop pose reaches all targets of area {a + 1} (check reach)")
            _, x_stop, res = best
            self.areas.append(dict(index=a + 1, stop_pose=dict(x=round(float(x_stop), 4), y=0.0, yaw=0.0),
                                   target_plants=dict(left=f"plant_L{i_left:02d}", right=f"plant_R{ir:02d}"), sides=dict(left=[], right=[])))
            for s, r in zip(specs, res):
                tid = f"a{a + 1}_{s['side'][0].upper()}{s['k'] + 1}"
                self.targets.append(dict(id=tid, area=a + 1, side=s["side"], spec=s, r=r))
                self.areas[-1]["sides"][s["side"]].append(tid)

    # -------------------------------------------------------------- assets
    def add_assets(self, asset):
        tex = leaf_textures(os.path.join(PKG, "..", "meshes", "tomato_aisle"))
        ET.SubElement(asset, "texture", name="leaf_tex", type="2d", file=os.path.abspath(tex["leaf"]))
        ET.SubElement(asset, "texture", name="leaf_old_tex", type="2d", file=os.path.abspath(tex["leaf_old"]))
        mats = {"leaf_dark": ("0.27 0.47 0.16 1", "leaf_tex"), "leaf_mid": ("0.33 0.55 0.19 1", "leaf_tex"),
                "leaf_young": ("0.42 0.63 0.22 1", "leaf_tex"), "leaf_old": ("1 1 1 1", "leaf_old_tex")}
        for n, (rgba, t) in mats.items():
            ET.SubElement(asset, "material", name=n, texture=t, rgba=rgba, specular="0.15", shininess="0.25")
        for n, rgba, sp, sh in (("stem", "0.36 0.52 0.20 1", "0.1", "0.2"), ("stem_old", "0.55 0.55 0.25 1", "0.1", "0.2"),
                                ("tomato_red", "0.78 0.08 0.05 1", "0.55", "0.75"), ("tomato_orange", "0.90 0.42 0.08 1", "0.5", "0.7"),
                                ("tomato_breaker", "0.72 0.66 0.22 1", "0.5", "0.7"), ("tomato_green", "0.38 0.58 0.18 1", "0.5", "0.7"),
                                ("tomato_mature_green", "0.55 0.68 0.32 1", "0.5", "0.7"), ("calyx", "0.22 0.42 0.12 1", "0.1", "0.2"),
                                ("twine", "0.80 0.72 0.55 1", "0.05", "0.1"), ("steel", "0.70 0.72 0.75 1", "0.6", "0.6"),
                                ("mulch", "0.10 0.10 0.11 1", "0.5", "0.6")):
            ET.SubElement(asset, "material", name=n, rgba=rgba, specular=sp, shininess=sh)
        ET.SubElement(asset, "texture", name="bed_soil", type="2d", builtin="flat", width="512", height="512", rgb1="0.33 0.24 0.16",
                      rgb2="0.25 0.18 0.12", mark="random", random="0.3", markrgb="0.45 0.34 0.24")
        ET.SubElement(asset, "material", name="bed_soil", texture="bed_soil", texrepeat="6 6", texuniform="true", reflectance="0")
        ET.SubElement(asset, "material", name="aisle_soil", texture="soil", texrepeat="3 3", texuniform="true", reflectance="0")
        calyx_mesh().asset(asset, "calyx")
        # background compound leaves: 4 shapes x 3 sizes (meshes cannot be scaled per geom)
        self.leaf_meshes = []
        for shape in range(4):
            rise = math.radians([12, 25, 40, 55][shape]); droop = math.radians([75, 70, 60, 50][shape])
            for size, L in (("s", 0.12), ("m", 0.19), ("l", 0.25)):
                rng = np.random.default_rng(100 + 10 * shape + len(self.leaf_meshes))
                specs = []
                s, curve, at, lf = compound_leaf(rng, L, rise, droop, specs=specs)
                blade, rach = Mesh(), Mesh()
                for _, P, Tc in lf: blade.grid(P, Tc)
                rach.grid(tube_grid(curve, 0.0026 * L / 0.25 + 0.0008, 0.0008, s, 0, L), double=False, flip=True)
                name = f"tleaf_{shape}{size}"
                blade.asset(asset, name + "_blade"); rach.asset(asset, name + "_rachis")
                pts = np.array(blade.v)
                self.leaf_meshes.append(dict(name=name, shape=shape, size=size, L=L, rise=rise, pts=pts[:: 4], specs=specs, at=at))
        self.asset = asset

    def photo_type(self, entry, kind):
        """Photo leaflets of one background leaf type (shape x size) for kind = 'h0' / 'h1' (two healthy variants) or a disease
        class: [(mesh, material, spec)], created once. Photos are drawn with a generator seeded by (seed, shape, size, kind)."""
        key = (entry["name"], kind)
        if key in self._photo_types: return self._photo_types[key]
        import zlib
        pc = self.pc; cls = "healthy" if kind[0] == "h" and kind[1:].isdigit() else kind
        rng = np.random.default_rng([self.cfg["seed"] + 3, entry["shape"], "sml".index(entry["size"]), zlib.crc32(kind.encode())])
        out = []
        for i, sp in enumerate(entry["specs"]):
            names = self.photo.by_class[cls]; ph = names[int(rng.integers(len(names)))]
            grid = pc["grid_small"] if sp["kind"] == "small" else pc["grid_background"]
            mesh = photo_leaflet(self.photo, ph, grid, sp, pc["width_scale"], pc["length_scale"]).asset(self.asset, f"pl_{entry['name']}_{kind}_{i}")
            self.photo.declare(self.asset, ph); out.append((mesh, f"ph_{ph}", sp, ph, cls))
        self._photo_types[key] = out; return out

    # -------------------------------------------------------------- static scene
    def add_static(self, root, world, light=None):
        lay = self.cfg["layout"]; rng = self.rng
        x_end = max(self.lines["left"][-1], self.lines["right"][-1]) + 0.5; x_beg = min(self.lines["left"][0], self.lines["right"][0]) - 0.5
        if light is not None: light.set("diffuse", "0.35 0.35 0.35")
        floor = next((g for g in world.findall("geom") if g.get("name") == "floor"), None)
        if floor is not None: floor.set("material", "aisle_soil")          # finer soil texture (this world only)
        ET.SubElement(world, "light", name="sun", directional="true", castshadow="false",   # MuJoCo's directional shadow map
                                                                                       # gave blocky artefacts on the mulch pos="2 -3 6", dir="0.25 0.35 -1",
                      diffuse="0.55 0.54 0.50", specular="0.1 0.1 0.1")
        vis = ET.SubElement(root, "visual")
        ET.SubElement(vis, "global", offwidth="1920", offheight="1080")
        ET.SubElement(vis, "quality", shadowsize="4096", offsamples="8")
        ET.SubElement(vis, "headlight", ambient="0.30 0.30 0.30", diffuse="0.25 0.25 0.25", specular="0.05 0.05 0.05")
        ET.SubElement(vis, "map", znear="0.005", shadowclip="5")
        # beds (leaf landing: conaffinity 2), mulch, invisible floor plane for falling leaves
        ET.SubElement(world, "geom", name="leaf_ground", type="plane", size="30 30 0.1", contype="0", conaffinity="2", group="3", rgba="0 0 0 0")
        xm, xl = 0.5 * (x_beg + x_end), x_end - x_beg
        for name, sgn in (("bed_left", 1), ("bed_right", -1)):
            yc = sgn * (lay["aisle_width"] / 2 + lay["bed_width"] / 2)
            ET.SubElement(world, "geom", name=name, type="box", size=f4([xl / 2, lay["bed_width"] / 2, lay["bed_height"] / 2]),
                          pos=f4([xm, yc, lay["bed_height"] / 2]), contype="0", conaffinity="2", material="bed_soil")
            ET.SubElement(world, "geom", name=f"mulch_{name[4:]}", type="box", size=f4([xl / 2 - 0.05, lay["bed_width"] / 2 - 0.04, 0.002]),
                          pos=f4([xm, yc, lay["bed_height"] + 0.002]), contype="0", conaffinity="0", material="mulch")
        # plants
        lines = [("L", 1, self.y_line, self.lines["left"]), ("R", -1, self.y_line, self.lines["right"])]
        if lay.get("far_lines", True):
            lines += [("LF", 1, self.y_far, [x + 0.21 for x in self.lines["left"]]), ("RF", -1, self.y_far, [x + 0.17 for x in self.lines["right"]])]
        tg_by_plant = {}
        for t in self.targets: tg_by_plant.setdefault(("L" if t["side"] == "left" else "R", t["spec"]["plant"]), []).append(t)
        for tag, sgn, yabs, xs in lines:
            for i, x in enumerate(xs):
                tg = tg_by_plant.get((tag, i), [])
                xy = np.array(tg[0]["spec"]["stem"]) if tg else np.array([x, sgn * yabs])
                self._plant(world, f"plant_{tag}{i:02d}", xy, sgn, tg, far=len(tag) > 1, photo=self._photo_mode(tag, x, bool(tg)))
        # crop wires along each line, hoops
        for sgn in (1, -1):
            for yabs in ((self.y_line, self.y_far) if lay.get("far_lines", True) else (self.y_line,)):
                ET.SubElement(world, "geom", type="capsule", fromto=f4([x_beg - 0.3, sgn * yabs, lay["wire_height"], x_end + 0.3, sgn * yabs, lay["wire_height"]]),
                              size="0.0015", contype="0", conaffinity="0", material="steel", group="1")
        a, b = lay["house_width"] / 2, lay["house_height"]
        for xh in np.arange(-1.0, x_end + 1.0, lay["hoop_spacing"]):
            ang = np.linspace(0, math.pi, 15)
            pts = [(xh, a * math.cos(t), b * math.sin(t)) for t in ang]
            for p0, p1 in zip(pts[:-1], pts[1:]):
                ET.SubElement(world, "geom", type="capsule", fromto=f4([*p0, *p1]), size="0.021", contype="0", conaffinity="0", material="steel", group="1")
        ET.SubElement(world, "geom", type="capsule", fromto=f4([-1.0, 0, b, x_end + 1.0, 0, b]), size="0.02", contype="0", conaffinity="0", material="steel", group="1")
        self._cameras(world)

    def _photo_mode(self, tag, x, is_target_plant):
        """Photo-leaf zone of a plant: healthy photo leaves on the near-line plants within zone_dx (x) of a target plant of the same
        side; a distractor quota (diseased photo leaves the arm cannot reach, perception rule P10) on the neighbours and on the far
        line behind the work areas."""
        if self.pc is None: return None
        side = "left" if tag[0] == "L" else "right"; xt = [t["spec"]["stem"][0] for t in self.targets if t["side"] == side]
        dx = min(abs(x - v) for v in xt); far = len(tag) > 1; d = self.pc["distractors"]
        zone = (not far) and dx <= self.pc["zone_dx"]
        quota = d["per_plant"] if ((zone and not is_target_plant) or (far and dx <= d["far_line_dx"])) else 0
        return dict(zone=zone, quota=quota, far=far) if (zone or quota) else None

    def _reachable(self, C):
        """True if the cut point C (world) can be reached by the arm from ANY work-area stop pose (analytic IK, joint limits)."""
        th = math.radians(self.cfg["target"]["pitch_deg"])
        return any(self.des.solve(C, th, (a["stop_pose"]["x"], 0.0, 0.0)) is not None for a in self.areas)

    def _photo_kind(self, photo, name, xy, off, z0, hh, a_, roll, size, k_node):
        """Photo kind of one background leaf ('h0' / 'h1' healthy, a disease class for a distractor, None = procedural mesh) and its
        manifest record (ground truth: leaflet bases in the world frame, photo classes, cut point 6 cm along the petiole)."""
        R = Rz(a_) @ Rx(roll); o = np.array([xy[0] + off[0], xy[1] + off[1], z0 + hh])
        C = o + R @ size["at"](self.cfg["target"]["cut_distance"])[0]; dz = self.pc["distractors"]["z_range"]
        kind, role = None, None
        if photo["quota"] > 0 and dz[0] <= o[2] <= dz[1] and not self._reachable(C):
            photo["quota"] -= 1; role = "distractor"; cl = self.pc["target_classes"]
            kind = cl[len([l for l in self.photo_leaves if l["role"] == "distractor"]) % len(cl)]
        elif photo["zone"]:
            role = "healthy"; kind = f"h{(k_node + len(self.photo_leaves)) % self.pc['bg_variants']}"
        if kind is None: return None
        lv = self.photo_type(size, kind); n = len([l for l in self.photo_leaves if l["role"] == role])
        self.photo_leaves.append(dict(
            id=f"{role}_{n + 1:03d}", role=role, plant=name, leaf_type=size["name"], photo_kind=kind, stem_xy_world=[round(float(v), 5) for v in o[:2]],
            node_z_world=round(float(o[2]), 5), azimuth_deg=round(math.degrees(a_) % 360, 2), cut_point_world=[round(float(v), 5) for v in C],
            reachable_from_a_stop=bool(self._reachable(C)),
            leaflets=[dict(photo=ph, photo_class=cls, kind=sp["kind"], base_world=[round(float(v), 5) for v in (o + R @ sp["p"])])
                      for _, _, sp, ph, cls in lv]))
        return kind

    def _plant(self, world, name, xy, sgn, targets, far=False, photo=None):
        """Stem with nodes, background leaves (visual), fruit trusses, twine. targets: target leaves of this plant."""
        P = self.cfg["plant"]; lay = self.cfg["layout"]; rng = self.rng; z0 = self.bed_top
        body = ET.SubElement(world, "body", name=name, pos=f4([xy[0], xy[1], z0]))
        H = rng.uniform(*P["height"])
        V = dict(contype="0", conaffinity="0", group="1")
        # node heights (above the bed top)
        nodes = []; h = P["first_node"]
        while h < H - 0.04: nodes.append(h); h += rng.uniform(*P["node_spacing"])
        tz = [t["r"]["S"][2] - z0 for t in targets]
        nodes = [h for h in nodes if all(abs(h - z) > 0.04 for z in tz)]
        # stem: zig-zag polyline through the nodes, tapering
        hs = sorted(set([0.0] + nodes + tz + [H]))
        off = {hh: (np.array([rng.uniform(-0.006, 0.006), rng.uniform(-0.006, 0.006)]) if 0 < hh < H else np.zeros(2)) for hh in hs}
        for hh in tz: off[hh] = np.zeros(2)                       # target nodes exactly on the designed stem axis
        r0, r1 = P["stem_radius"]; rad = lambda hh: r0 + (r1 - r0) * hh / H
        for h0, h1 in zip(hs[:-1], hs[1:]):
            ET.SubElement(body, "geom", type="capsule", fromto=f4([*off[h0], h0, *off[h1], h1]), size=f4(0.5 * (rad(h0) + rad(h1))), material="stem", **V)
        for hh in hs[1:-1]:
            ET.SubElement(body, "geom", type="sphere", pos=f4([*off[hh], hh]), size=f4(1.35 * rad(hh)), material="stem", **V)
        ET.SubElement(body, "geom", type="capsule", fromto=f4([0.007, 0.0, 0.0, 0.007, 0.0, lay["wire_height"] - z0]), size="0.0012", material="twine", **V)
        # background leaves
        az = rng.uniform(0, 2 * math.pi); tgt_az = [t["r"]["psi"] for t in targets]
        for k_node, hh in enumerate(nodes):
            az += math.radians(self.cfg["plant"]["phyllotaxis_deg"] + rng.uniform(-15, 15))
            f = hh / H
            L = (rng.uniform(*P["leaf_length_low"]) * (1 - f) + rng.uniform(*P["leaf_length_top"]) * f) if f > 0.35 else rng.uniform(*P["leaf_length_low"])
            shape = int(np.clip(round(f * 3 + rng.uniform(-0.6, 0.6)), 0, 3))
            size = min(self.leaf_meshes, key=lambda m: abs(m["L"] - L) + 10 * (m["shape"] != shape))
            a_ = az
            for t_az, t_z in zip(tgt_az, tz):                        # keep the target leaves' petioles clear
                if abs(hh - t_z) < 0.12 and abs((a_ - t_az + math.pi) % (2 * math.pi) - math.pi) < math.radians(70):
                    a_ = t_az + math.copysign(math.radians(rng.uniform(80, 120)), (a_ - t_az + math.pi) % (2 * math.pi) - math.pi)
            roll = math.radians(rng.uniform(-12, 12))
            for _ in range(24):                                       # keep the aisle clear (robot path)
                R = Rz(a_) @ Rx(roll); pts = (R @ size["pts"].T).T + np.array([xy[0] + off[hh][0], xy[1] + off[hh][1], z0 + hh])
                if np.min(np.abs(pts[:, 1])) >= lay["leaf_clearance_y"] or far: break
                a_ += math.radians(12) * (1 if ((a_ - (-sgn * math.pi / 2)) % (2 * math.pi)) < math.pi else -1)
            else:
                continue                                              # cannot be placed: leaf removed (pruned)
            mat = "leaf_young" if f > 0.75 else ("leaf_mid" if f > 0.35 else "leaf_dark")
            q = quat(Rz(a_) @ Rx(roll)); pos = f4([*off[hh], hh])
            kind = None
            if photo is not None: kind = self._photo_kind(photo, name, xy, off[hh], z0, hh, a_, roll, size, k_node)
            if kind is None:
                ET.SubElement(body, "geom", type="mesh", mesh=size["name"] + "_blade", pos=pos, quat=f4(q), material=mat, **V)
            else:
                for mesh, pmat, *_ in self.photo_type(size, kind):
                    ET.SubElement(body, "geom", type="mesh", mesh=mesh, pos=pos, quat=f4(q), material=pmat, **V)
            ET.SubElement(body, "geom", type="mesh", mesh=size["name"] + "_rachis", pos=pos, quat=f4(q), material="stem", **V)
        # trusses: between leaves, lower trusses riper
        n_tr = int(rng.integers(P["trusses"][0], P["trusses"][1] + 1))
        tr_h = sorted(rng.uniform(0.18, max(0.2, H - 0.18), n_tr))
        for k, hh in enumerate(tr_h):
            a_ = rng.uniform(0, 2 * math.pi)
            if not far:                                                # trusses point along the row or away from the aisle
                a_ = sgn * math.pi / 2 + rng.uniform(-1.3, 1.3)
            d = np.array([math.cos(a_), math.sin(a_), 0.0]); base = np.array([0, 0, hh])
            p1 = base + 0.05 * d + np.array([0, 0, 0.012]); p2 = p1 + 0.06 * d - np.array([0, 0, 0.03])
            ET.SubElement(body, "geom", type="capsule", fromto=f4([*base, *p1]), size="0.0022", material="stem", **V)
            ET.SubElement(body, "geom", type="capsule", fromto=f4([*p1, *p2]), size="0.0019", material="stem", **V)
            nf = int(rng.integers(P["fruits_per_truss"][0], P["fruits_per_truss"][1] + 1))
            ripe = ["tomato_red", "tomato_orange", "tomato_breaker", "tomato_mature_green", "tomato_green"]
            for j in range(nf):
                u = (j + 0.5) / nf; pa = p1 + u * (p2 - p1)
                side_ = np.cross(d, [0, 0, 1.0]) * (0.022 if j % 2 else -0.022)
                r = rng.uniform(*P["fruit_radius"]) * (1.0 - 0.18 * u)
                c = pa + side_ + np.array([0, 0, -0.018 - r * 0.85])
                stage = min(4, max(0, int(k * 1.6 + u * 1.5 + rng.uniform(-0.6, 0.9))))
                ET.SubElement(body, "geom", type="capsule", fromto=f4([*pa, *(c + [0, 0, 0.85 * r])]), size="0.0012", material="stem", **V)
                ET.SubElement(body, "geom", type="ellipsoid", pos=f4(c), size=f4([r, r, 0.85 * r]),
                              quat=f4(quat(Rz(rng.uniform(0, 6.3)) @ Rx(rng.uniform(-0.2, 0.2)))), material=ripe[stage], **V)
                ET.SubElement(body, "geom", type="mesh", mesh="calyx", pos=f4(c + [0, 0, 0.85 * r - 0.0015]),
                              quat=f4(quat(Rz(rng.uniform(0, 6.3)))), material="calyx", **V)

    # -------------------------------------------------------------- target leaves (dynamic, after the robot)
    def add_targets(self, world, equality):
        T = self.cfg["target"]; rng = np.random.default_rng(self.cfg["seed"] + 2)
        kh, dh = T["hinge_stiffness"], T["hinge_damping"]
        for t in self.targets:
            r, s = t["r"], t["spec"]; tid = t["id"]; L = s["L"]; S = r["S"]; Rl = Rz(r["psi"]); ql = quat(Rl)
            rise = s["rise"]; sc = T["cut_distance"]; hl = T["petiole_half_length"]
            # plant side of the petiole: compliant base + collision capsule (only the robot touches it)
            pb = ET.SubElement(world, "body", name=f"petiole_body_{tid}", pos=f4(S, 7), quat=f4(ql, 9))
            cp = np.array([sc * math.cos(rise), 0, sc * math.sin(rise)])
            ET.SubElement(pb, "inertial", pos=f4(cp), mass=f4(T["petiole_mass"]), diaginertia="1e-7 1e-7 1e-7")
            for ax, nm in (("1 0 0", "x"), ("0 1 0", "y"), ("0 0 1", "z")):
                ET.SubElement(pb, "joint", name=f"petiole_{tid}_{nm}", type="slide", axis=ax, stiffness=f4(T["petiole_stiffness"]),
                              damping=f4(T["petiole_damping"]), armature="0.001", limited="false")
            e = np.array([math.cos(rise), 0, math.sin(rise)])
            ET.SubElement(pb, "geom", name=f"petiole_{tid}", type="capsule", fromto=f4([*(cp - hl * e), *(cp + hl * e)], 7),
                          size=f4(T["petiole_radius"]), contype="0", conaffinity="1", condim="3", friction="0.8 0.005 0.0001",
                          solref=f4(T["petiole_contact_solref"]), solimp=f4(T["petiole_contact_solimp"]), priority="1",
                          group="3", rgba="0.9 0.2 0.2 0.5")
            # the leaf: 3 rachis segments
            specs = []
            s_all, curve, at, lf = compound_leaf(rng, L, rise, math.radians(rng.uniform(45, 60)), specs=specs, straight=(self.pc or {}).get("petiole_follows_capsule", 0.0))
            if self.pc is not None:                                  # photo leaflets: the leaf's disease class, one photo per leaflet
                ti = [x["id"] for x in self.targets].index(tid); cls = self.pc["target_classes"][ti % len(self.pc["target_classes"])]
                rp = np.random.default_rng([self.cfg["seed"] + 3, 1000 + ti]); names = self.photo.by_class[cls]
                photo_names = [names[int(rp.integers(len(names)))] for _ in specs]
                for ph in set(photo_names): self.photo.declare(self.asset, ph)
                self.target_photo[tid] = dict(photo_class=cls, leaflets=[])
            bounds = [0.0, 0.43 * L, 0.69 * L, L + 1e-9]
            seg_parent = world; prev_o = np.zeros(3); m_tot = T["mass"]
            parts = []
            for k in range(3):
                lo, hi = bounds[k], bounds[k + 1]; o = at(lo)[0] if k else np.zeros(3)
                blade, pm = Mesh(), []
                for i_, (sa, P, Tc) in enumerate(lf):
                    if lo <= sa < hi:
                        if self.pc is None: blade.grid(P, Tc)
                        else:
                            m_ = photo_leaflet(self.photo, photo_names[i_], self.pc["grid_target"], specs[i_], self.pc["width_scale"], self.pc["length_scale"])
                            pm.append((m_, photo_names[i_], i_)); blade.v.extend(m_.v)                  # blade.v only feeds mass / inertia below
                tg = tube_grid(curve, 0.0028, 0.0009, s_all, lo, min(hi, L)); rach = Mesh()
                if tg is not None: rach.grid(tg, double=False, flip=True)
                parts.append((o, blade, rach, lo, hi, pm))
            nv = [max(1, len(p_[1].v)) + len(p_[2].v) for p_ in parts]; tot = sum(nv)
            for k, (o, blade, rach, lo, hi, pm) in enumerate(parts):
                name = f"leaf_{tid}" if k == 0 else f"leaf_{tid}_s{k + 1}"
                if k == 0: b = ET.SubElement(world, "body", name=name, pos=f4(S, 7), quat=f4(ql, 9))
                else: b = ET.SubElement(seg_parent, "body", name=name, pos=f4(o - prev_o, 7))
                pts = np.array(blade.v + rach.v) - o
                m = m_tot * nv[k] / tot; com = pts.mean(0); var = pts.var(0) + 1e-6
                ET.SubElement(b, "inertial", pos=f4(com, 6), mass=f4(m),
                              diaginertia=f4([m * (var[1] + var[2]), m * (var[0] + var[2]), m * (var[0] + var[1])]))
                if k == 0: ET.SubElement(b, "freejoint", name=f"leaf_{tid}_free")
                else:
                    for ax, nm in (("0 1 0", "pitch"), ("0 0 1", "yaw")):
                        ET.SubElement(b, "joint", name=f"leaf_{tid}_{nm}{k + 1}", type="hinge", axis=ax, stiffness=f4(kh[k - 1]),
                                      damping=f4(dh[k - 1]), armature="1e-6", limited="false")
                if blade.v and self.pc is None:
                    ET.SubElement(b, "geom", type="mesh", mesh=blade.shift(o).asset(self.asset, f"{name}_blade"), material="leaf_old",
                                  contype="0", conaffinity="0", group="1", mass="0")
                for m_, ph, i_ in pm:                                                         # photo leaflets (visual only)
                    ET.SubElement(b, "geom", type="mesh", mesh=m_.shift(o).asset(self.asset, f"{name}_lf{i_}"), material=f"ph_{ph}",
                                  contype="0", conaffinity="0", group="1", mass="0")
                    self.target_photo[tid]["leaflets"].append(dict(
                        index=i_, photo=ph, photo_class=self.target_photo[tid]["photo_class"], kind=specs[i_]["kind"], segment_body=name,
                        base_local=[round(float(v), 5) for v in specs[i_]["p"] - o],
                        base_design_world=[round(float(v), 5) for v in S + Rl @ specs[i_]["p"]]))
                if rach.v:
                    ET.SubElement(b, "geom", type="mesh", mesh=rach.shift(o).asset(self.asset, f"{name}_rachis"), material="stem_old",
                                  contype="0", conaffinity="0", group="1", mass="0")
                # landing contacts (beds, floor): rachis capsule + a sphere per leaflet
                a0, a1 = at(lo)[0] - o, at(min(hi, L))[0] - o
                ET.SubElement(b, "geom", type="capsule", fromto=f4([*a0, *a1]), size="0.004", contype="2", conaffinity="0",
                              condim="3", friction="0.9 0.01 0.001", group="3", mass="0", rgba="0.5 0.5 0.1 0.4")
                for sa, P, Tc in lf:
                    if lo <= sa < hi:
                        ET.SubElement(b, "geom", type="sphere", pos=f4(P[P.shape[0] // 2, 2] - o), size="0.006", contype="2", conaffinity="0",
                                      condim="3", friction="0.9 0.01 0.001", group="3", mass="0", rgba="0.5 0.5 0.1 0.4")
                seg_parent, prev_o = b, o
            ET.SubElement(equality, "weld", name=f"leaf_weld_{tid}", body1=f"leaf_{tid}", body2=f"petiole_body_{tid}",
                          relpose="0 0 0 1 0 0 0", solref=f4(T["weld_solref"]))
            self.qpos_extra += [0.0, 0.0, 0.0] + [float(v) for v in f4(S, 7).split()] + [float(v) for v in f4(ql, 9).split()] + [0.0] * 4

    def add_plugin(self, root, sensor):
        c = self.cfg["cut"]
        ext = ET.SubElement(ET.SubElement(root, "extension"), "plugin", plugin="greenhouse.leaf_cut")
        inst = ET.SubElement(ext, "instance", name="leaf_cut")
        for k, v in (("cut_force", c["cut_force"]), ("hold_steps", c["hold_steps"]), ("left_jaw", "left_blade_link"),
                     ("right_jaw", "right_blade_link"), ("weld_prefix", "leaf_weld_"), ("petiole_prefix", "petiole_"),
                     ("record", self.record), ("record_rate", c["record_rate"]), ("mjcf", self.out)):
            ET.SubElement(inst, "config", key=k, value=str(v))
        ET.SubElement(sensor, "plugin", name="leaf_cut", instance="leaf_cut")

    # -------------------------------------------------------------- cameras
    def _cameras(self, world):
        def cam(name, pos, look, fovy=50):
            pos = np.asarray(pos, float); f = unit(np.asarray(look, float) - pos)
            x = unit(np.cross(f, [0, 0, 1.0])); y = np.cross(x, f)
            ET.SubElement(world, "camera", name=name, pos=f4(pos), xyaxes=f4([*x, *y]), fovy=str(fovy))
            self.cameras[name] = dict(pos=[round(float(v), 3) for v in pos], look_at=[round(float(v), 3) for v in look], fovy=fovy)
        self.cameras = {}
        xe = self.lines["left"][-1]
        cam("aisle_overview", [-1.6, 0.0, 2.3], [2.6, 0.0, 0.25], 55)
        cam("aisle_high_three_quarter", [-0.8, -2.6, 2.6], [2.4, 0.2, 0.3], 55)
        cam("aisle_end", [xe + 1.2, 0.15, 1.5], [1.5, 0.0, 0.4], 50)
        for a in self.areas:
            xs = a["stop_pose"]["x"]
            cam(f"area{a['index']}_three_quarter", [xs + 1.35, -0.25, 1.25], [xs + 0.1, 0.05, 0.5], 50)
            cam(f"area{a['index']}_side", [xs + 0.15, -1.45, 1.05], [xs + 0.15, 0.25, 0.5], 50)
            for side in ("left", "right"):
                tids = a["sides"][side]; C = np.mean([next(t for t in self.targets if t["id"] == i)["r"]["C"] for i in tids], 0)
                sg = 1 if side == "left" else -1
                cam(f"area{a['index']}_{side}_close", [C[0] + 0.40, sg * 0.12, C[2] + 0.14], [C[0], C[1], C[2]], 45)
        ET.SubElement(world, "camera", name="follow_robot", mode="targetbody", target="base_link", pos="-1.2 -1.3 1.6", fovy="50")
        self.cameras["follow_robot"] = dict(pos=[-1.2, -1.3, 1.6], mode="targetbody", target="base_link", fovy=50,
                                            note="fixed position, always looks at the robot")

    # -------------------------------------------------------------- manifest
    def manifest(self):
        T = self.cfg["target"]; ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
        rnd = lambda v, n=5: [round(float(x), n) for x in np.ravel(v)]
        tg = []
        for t in self.targets:
            r, s = t["r"], t["spec"]
            tg.append(dict(
                id=t["id"], area=t["area"], side=t["side"], plant=f"plant_{'L' if t['side'] == 'left' else 'R'}{s['plant']:02d}",
                leaf_body=f"leaf_{t['id']}", leaf_free_joint=f"leaf_{t['id']}_free", weld_eq=f"leaf_weld_{t['id']}",
                petiole_geom=f"petiole_{t['id']}", petiole_body=f"petiole_body_{t['id']}",
                stem_xy_world=rnd(s["stem"]), petiole_base_world=rnd(r["S"]), petiole_dir_world=rnd(r["d"]),
                petiole_rise_deg=round(math.degrees(s["rise"]), 2), petiole_azimuth_deg=round(math.degrees(r["psi"]), 2),
                petiole_dev_from_perpendicular_deg=round(r["dev_deg"], 2), petiole_radius=T["petiole_radius"],
                cut_distance_from_stem=T["cut_distance"], cut_point_world=rnd(r["C"]), precut_point_world=rnd(r["pre"]),
                approach_dir_world=rnd(r["sol"]["approach"]), jaw_plane_normal_world=rnd(r["sol"]["normal"]),
                petiole_jaw_plane_crossing_deg=round(r["cross_deg"], 1), wrist_pitch_rad=round(math.radians(T["pitch_deg"]), 6),
                ik_at_stop=dict(joints=ARM, cut=rnd(r["sol"]["q"]), precut=rnd(r["sol_pre"]["q"]), branch=int(r["sol"]["branch"]),
                                sin_phi=round(float(r["sol"]["sin_phi"]), 3), sin_phi_precut=round(float(r["sol_pre"]["sin_phi"]), 3)),
                stop_error_check=dict(T["stop_error_check"], **{k: round(float(v), 4) for k, v in r["worst"].items()}, passed=bool(r["ok_robust"])),
                leaf_length=round(s["L"], 3), leaf_mass_kg=T["mass"],
                **({"photo_class": self.target_photo[t["id"]]["photo_class"],
                    "leaflets": sorted(self.target_photo[t["id"]]["leaflets"], key=lambda d: d["index"])} if self.pc is not None else {})))
        areas = []
        for a in self.areas:
            a2 = dict(a); a2["sides"] = {k: [x for x in tg if x["id"] in v] for k, v in a["sides"].items()}
            a2["suggested_order"] = sorted(a["sides"]["left"] + a["sides"]["right"], key=lambda i: -next(x for x in tg if x["id"] == i)["cut_point_world"][2])
            areas.append(a2)
        return dict(
            version=1, world="tomato_aisle", config=self.cfg_path, mjcf=self.out,
            frame="world: aisle centre line y = 0, driving +x, z up from the aisle floor; LEFT = +y, RIGHT = -y",
            start_pose=dict(x=0.0, y=0.0, yaw=0.0, note="base_footprint; the base pose of every keyframe"),
            stop_pose_frame="base_footprint (x, y, yaw); base_link is 0.2231 m above it",
            tcp="URDF tcp (tcp_joint origin in wrist_link 0.145275 -0.058872 0.00071): cut_point_world is where the TCP goes",
            approach="approach_dir_world = wrist_link +x at the IK solution (jaw direction); precut = cut - approach_offset * approach",
            approach_offset=T["approach_offset"], cut_force_N_per_jaw=self.cfg["cut"]["cut_force"], cut_hold_steps=self.cfg["cut"]["hold_steps"],
            detach_signal="leaf_<id> free body drops (FreeJointStatePublisherPlugin) and greenhouse.leaf_cut prints/records the event",
            suggested_order_rule="top-down within an area (the jaws come from above; a cut stalk has no collision left)",
            areas=areas, cameras=self.cameras,
            **({"perception": dict(
                note="photo leaflets (PlantVillage, meshes/leaf_photos). Per target: photo_class and leaflets[] = true leaflet bases "
                     "(base_design_world: design pose of the undeformed leaf in the world frame; base_local + segment_body: position in the "
                     "leaf body, for the run-time truth from qpos). healthy_leaves / distractors: background photo leaves with their leaflet "
                     "bases (world) and cut points; distractors are diseased-looking and unreachable from every stop pose (analytic IK).",
                camera=dict(name="d405_color", resolution=[640, 360], fovy_deg=58, site="camera_color_optical_frame"),
                photo_leaves=dict(width_scale=self.pc["width_scale"], length_scale=self.pc["length_scale"], grid_target=self.pc["grid_target"],
                                  grid_background=self.pc["grid_background"], grid_small=self.pc["grid_small"], zone_dx=self.pc["zone_dx"]),
                healthy_leaves=[l for l in self.photo_leaves if l["role"] == "healthy"],
                distractors=[l for l in self.photo_leaves if l["role"] == "distractor"])} if self.pc is not None else {}),
            layout=dict(aisle_width=self.cfg["layout"]["aisle_width"], stem_line_y=self.y_line, bed_height=self.bed_top,
                        plants_left_x=[round(x, 3) for x in self.lines["left"]], plants_right_x=[round(x, 3) for x in self.lines["right"]]))
