#!/usr/bin/env python3
"""Realistic, cluttered variant of the tomato aisle (generate_mjcf.py --world tomato_aisle --scene real --scene-seed N).

Built ON TOP of tomato_aisle.py, which stays unchanged: same beds, rows, stop poses, reach design, cutter plugin and manifest format.
Differences (config/tomato_aisle_real.yaml): leaning wavy stems of uneven thickness; leaf stalks that arch up and over, bend sideways, are thicker at
the joint and not round; more leaves, side shoots, stubs of old leaves, wound twine, clips, drip lines, dry leaves on the beds, more rows behind and
plastic walls; leaves that hang in front of some target stalks; light that changes with the seed.

Soft and touchable for the robot (real: soft:): every leaf with a part inside the space the arm can sweep. Two spring hinges per leaf, sized like a
tapering beam; the weight is balanced in the drawn shape. These bodies come after the robot in the model, so the robot's joint numbers stay.
Only drawn, not touchable: stems, fruit, twine, stubs, leaves out of reach. The petiole capsule of each target leaf is a short straight piece
fitted to the bent stalk around the cut point; the manifest gives the largest gap between the two (petiole_fit_gap_mm).

Extra ground truth in the manifest, for automatic training labels and for grading: petiole_curve_world of every target, and under "plants" the stem
centre lines and the stalk centre lines of every background leaf, stub and truss. numpy only, deterministic per seed."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import yaml

from tomato_aisle import Mesh, Rx, Ry, Rz, TomatoAisle, compound_leaf, f4, leaflet, photo_leaflet, quat, unit

SHOULDER_X = 0.144                                             # m: shoulder axis ahead of the base origin (URDF)
CURVE_S = np.round(np.arange(0.0, 0.1201, 0.005), 4)          # m along the stalk: samples written to the manifest


# ====================================================================================================== curves and tubes
def spline(x, y, xq):
    """Natural cubic spline through (x, y[, dims]) at xq."""
    x, y = np.asarray(x, float), np.asarray(y, float); n = len(x); h = np.diff(x); A = np.eye(n); r = np.zeros_like(y)
    for i in range(1, n - 1):
        A[i, i - 1:i + 2] = h[i - 1], 2 * (h[i - 1] + h[i]), h[i]; r[i] = 6 * ((y[i + 1] - y[i]) / h[i] - (y[i] - y[i - 1]) / h[i - 1])
    M = np.linalg.solve(A, r); xq = np.asarray(xq, float); k = np.clip(np.searchsorted(x, xq) - 1, 0, n - 2); d = xq - x[k]; hk = h[k]
    if y.ndim > 1: d, hk = d[:, None], hk[:, None]
    return y[k] + d * ((y[k + 1] - y[k]) / hk - hk * (2 * M[k] + M[k + 1]) / 6) + d ** 2 * M[k] / 2 + d ** 3 * (M[k + 1] - M[k]) / (6 * hk)


def align(a, b):
    """Smallest rotation that turns direction a into direction b."""
    a, b = unit(a), unit(b); v = np.cross(a, b); c = float(a @ b)
    K = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + K + K @ K / (1 + c)


def stalk_curve(rng, L, rise, s_c, bend, side, droop, n=81):
    """Centre line of a bent leaf stalk in the leaf frame (origin on the stem axis, x = outwards, z = up): arches by `bend` and turns sideways by
    `side` over the first 10 cm, then droops. The straight line joint -> point at distance s_c has the direction (cos rise, 0, sin rise)."""
    s = np.linspace(0, L, n); k1 = np.clip(s / 0.10, 0, 1); k2 = np.clip((s - 0.10) / max(L - 0.10, 1e-6), 0, 1)
    wob = lambda: math.radians(rng.uniform(1, 4)) * (np.sin(2 * math.pi * s / rng.uniform(0.045, 0.09) + (p0 := rng.uniform(0, 6.3))) - math.sin(p0))
    phi = -bend * k1 ** 1.2 - droop * k2 ** 1.3 + wob(); psi = side * k1 - 0.4 * side * k2 + wob()
    T = np.stack([np.cos(phi) * np.cos(psi), np.cos(phi) * np.sin(psi), np.sin(phi)], 1); ds = np.diff(s)
    P = np.vstack([np.zeros(3), np.cumsum(0.5 * (T[1:] + T[:-1]) * ds[:, None], 0)])
    r = np.linalg.norm(P, axis=1); i = int(np.searchsorted(r, s_c)); u = (s_c - r[i - 1]) / (r[i] - r[i - 1]); c = P[i - 1] + u * (P[i] - P[i - 1])
    P = P @ align(c, [math.cos(rise), 0, math.sin(rise)]).T
    return s, P, float(s[i - 1] + u * (s[i] - s[i - 1]))


def sampler(s, P):
    """sv -> (point, pitch) on the curve."""
    T = np.gradient(P, s, axis=0); ph = np.arcsin(np.clip(T[:, 2] / np.linalg.norm(T, axis=1), -1, 1))
    return lambda sv: (np.array([np.interp(sv, s, P[:, k]) for k in range(3)]), float(np.interp(sv, s, ph)))


def smooth_noise(rng, s, cell):
    k = max(4, int(s[-1] / cell) + 2); return spline(np.linspace(0, s[-1], k), rng.normal(0, 1, k), s)


def tube(P, r, n_ang=10, flat=1.0, groove=0.0):
    """Tube mesh along P with radius r (array): flattened in height and with a groove on top (not round, like a real stalk)."""
    T = np.gradient(P, axis=0); T /= np.linalg.norm(T, axis=1, keepdims=True); ang = np.linspace(0, 2 * math.pi, n_ang + 1)
    ref = np.array([0, 0, 1.0]) if abs(T[:, 2]).mean() < 0.8 else np.array([0, 1.0, 0])
    e1 = np.cross(ref, T); e1 /= np.linalg.norm(e1, axis=1, keepdims=True); e2 = np.cross(T, e1)
    k = 1 - groove * np.exp(-((np.angle(np.exp(1j * (ang - math.pi / 2)))) / 0.45) ** 2)
    G = P[:, None, :] + r[:, None, None] * ((k * np.cos(ang))[None, :, None] * e1[:, None, :] + flat * (k * np.sin(ang))[None, :, None] * e2[:, None, :])
    N = np.cross(np.gradient(G, axis=0), np.gradient(G, axis=1)); out = float(np.sum(N * (G - P[:, None, :])))
    m = Mesh(); m.grid(G, np.stack(np.meshgrid(np.linspace(0, 1, len(P)), np.linspace(0, 1, n_ang + 1), indexing="ij"), -1), double=False, flip=out < 0)
    return m


def merge(meshes):
    m = Mesh()
    for a in meshes:
        b = len(m.v); m.v += list(a.v); m.n += list(a.n); m.t += list(a.t); m.f += [(i + b, j + b, k + b) for i, j, k in a.f]
    return m


def mesh_area(m):
    v, f = np.array(m.v), np.array(m.f); return 0.5 * float(np.linalg.norm(np.cross(v[f[:, 1]] - v[f[:, 0]], v[f[:, 2]] - v[f[:, 0]]), axis=1).sum())


def plate(v, o):
    """Thin ellipsoid over a leaflet: (centre, rotation, half sizes) relative to o. 90 % of the outline, 3 mm thick."""
    v = np.array(v) - o; c = v.mean(0); R = np.linalg.svd(v - c, full_matrices=False)[2]; R[2] = np.cross(R[0], R[1]); q = (v - c) @ R.T; lo, hi = q.min(0), q.max(0)
    return c + R.T @ ((lo + hi) / 2 * [1, 1, 0]), R.T, [0.45 * float(hi[0] - lo[0]), 0.45 * float(hi[1] - lo[1]), 0.0015]


def field_specs(rng, L, at, F, first=None):
    """Leaflets of a field tomato leaf along the stalk (sampler `at`): the FIRST pair close to the main stem (student's plant: 19.4 mm from the stem
    surface), then larger pairs, small leaflets in between, one tip leaflet. Every main leaflet sits on its own short stalk (petiolule)."""
    out = []; first = F["stem_r"] + rng.uniform(*F["first_branch_m"]) if first is None else first; last = 0.93 * L; n = int(rng.integers(F["pairs"][0], F["pairs"][1] + 1))
    pos = [first] + list(np.linspace(first + 0.22 * (last - first), last, n)); size = lambda i: (0.55 if i == 0 else 0.75 + 0.35 * math.sin(math.pi * i / (n + 1))) * F["leaflet"] * L
    def add(sa, side, ln, kind, beta, plen):
        b, ph = at(min(sa, L * 0.999)); p2, _ = at(min(sa + 0.004, L * 0.999)); t = unit(p2 - b + np.array([1e-9, 0, 0])); y = np.cross([0, 0, 1.0], t); y = y / max(np.linalg.norm(y), 1e-9)
        tip = b + plen * unit(math.cos(beta) * t + math.sin(beta) * side * y) if plen else b
        sp = dict(p=tip, phi=ph, side=side, length=ln, beta=beta, droop=math.radians(rng.uniform(10, 35)), cup=rng.uniform(0.08, 0.3), curl=rng.uniform(0.05, 0.22),
                  twist=rng.uniform(-0.5, 0.5), rows=11 if kind != "small" else 7, sa=float(sa), kind=kind)
        if plen: sp["base"] = b
        out.append(sp)
    for i, sa in enumerate(pos):
        for side in (1, -1): add(sa + rng.uniform(-0.004, 0.004), side, size(i) * rng.uniform(0.85, 1.12), "main", math.radians(rng.uniform(55, 80) - 3 * i), rng.uniform(*F["petiolule_m"]))
    for a_, b_ in zip(pos[1:-1], pos[2:]):
        for side in (1, -1):
            if rng.random() < F["small_share"]: add((a_ + b_) / 2, side, 0.10 * L * rng.uniform(0.7, 1.2), "small", math.radians(rng.uniform(60, 85)), 0.0)
    add(0.985 * L, 1, 1.05 * F["leaflet"] * L * rng.uniform(0.9, 1.1), "tip", 0.0, 0.0)
    return out


def crinkle(m, rng, amp):
    """Crinkled leaf blade: smooth bumps along the normal (field leaves are not flat)."""
    if amp <= 0: return m
    V, N = np.array(m.v), np.array(m.n); k = rng.uniform(250, 450, (3, 3)); ph = rng.uniform(0, 6.3, 3)
    d = amp * sum(np.sin(V @ k[i] + ph[i]) for i in range(3)) / 3; m.v = list(V + N * d[:, None]); return m


def bend_deg(s, P, s1=0.10):
    """Angle between the direction at the joint (first 1 cm) and at s1."""
    at = lambda v: np.array([np.interp(v, s, P[:, k]) for k in range(3)])
    a, b = unit(at(0.015) - at(0.0)), unit(at(s1) - at(s1 - 0.015)); return math.degrees(math.acos(float(np.clip(a @ b, -1, 1))))


# ====================================================================================================== the scene
class RealAisle(TomatoAisle):
    def __init__(self, cfg_path, real_path, urdf_path, footprint_to_base, out_path, record="", seed=1, leaf_E=None):
        cfg = yaml.safe_load(open(cfg_path)); diff = yaml.safe_load(open(real_path))
        for k, v in diff.items(): cfg[k] = {**cfg[k], **v} if isinstance(cfg.get(k), dict) else v
        cfg["seed"] = int(seed); merged = os.path.splitext(os.path.abspath(out_path))[0] + ".aisle_config.yaml"
        yaml.safe_dump(cfg, open(merged, "w"), sort_keys=False)
        self.seed, self.R = int(seed), cfg["real"]; self.rr = np.random.default_rng([self.seed, 77]); self.lib, self.sick_lib = [], {}
        self.rec_stems, self.rec_stalks, self.target_curve, self.n_hidden = [], [], {}, {}; self.k_cut = {}; self.soft, self.soft_leaves = dict(self.R.get("soft") or {}), []; self.soft.update({"E_MPa": leaf_E} if leaf_E else {})
        super().__init__(merged, urdf_path, footprint_to_base, out_path, record)

    def _plan_targets(self):
        """Same design as the clean scene; a random draw without a common stop pose is drawn again."""
        for k in range(200):
            self.targets, self.areas = [], []; self.cfg["seed"] = self.seed * 1000 + k
            try: super()._plan_targets(); break
            except RuntimeError: continue
        else: raise RuntimeError("tomato_aisle_real: no reachable set of targets")
        self.cfg["seed"] = self.seed

    # -------------------------------------------------------------- leaves
    def _leaf(self, rng, L, rise, s_c, classes, grid, name, n_photos=2, radius=None, first=None):
        """One compound leaf with a bent stalk: dict(curve, blades [(mesh name, photo)], rachis mesh, leaflets, pts)."""
        Q = self.R["petiole"]; U = lambda k: rng.uniform(*Q[k]); rc = 0.85 * U("radius") if radius is None else radius
        s, P, s_cut = stalk_curve(rng, L, rise, s_c, math.radians(U("bend_deg")), math.radians(U("side_bend_deg")), math.radians(rng.uniform(40, 75)))
        r = rc * (1 - 0.6 * np.clip((s - s_c) / (L - s_c), 0, 1)) * (1 + Q["flare"] * np.exp(-s / Q["flare_length"])) * (1 + Q["ripple"] * smooth_noise(rng, s, 0.02).clip(-2, 2))
        at = sampler(s, P)
        if self.R.get("field"): specs = field_specs(rng, L, at, self.R["field"], first)
        else:
            specs = []; compound_leaf(rng, L, rise, 1.0, specs=specs)
            for sp in specs: sp["p"], sp["phi"] = at(min(sp["sa"], L * 0.999))
        names = [n for c in classes for n in self.photo.by_class[c]]; ph = [names[int(i)] for i in rng.choice(len(names), n_photos, replace=False)]
        return dict(s=s, P=P, r=r, rc=rc, flat=float(U("flat")), s_cut=s_cut, L=L, specs=specs, photos=[ph[i % n_photos] for i in range(len(specs))], at=at, grid=grid, name=name)

    def _library_leaf(self, rng, L, classes, name, n_photos=2):
        e = self._leaf(rng, L, math.radians(rng.uniform(5, 50)), 0.050, classes, 20, name, n_photos); pc = self.pc; by = {}
        for sp, ph in zip(e["specs"], e["photos"]):
            m = photo_leaflet(self.photo, ph, 10 if sp["kind"] == "small" else e["grid"], sp, (self.R.get("field") or {}).get("width_scale", pc["width_scale"]) * rng.uniform(0.9, 1.15), rng.uniform(0.95, 1.2))
            by.setdefault(ph, []).append(crinkle(m, rng, (self.R.get("field") or {}).get("crinkle_mm", 0.0) * 1e-3))
        e["blades"] = []
        e["by"] = by
        for i, (ph, ms) in enumerate(by.items()):
            self.photo.declare(self.asset, ph); m = merge(ms); e["blades"].append((m.asset(self.asset, f"{name}_b{i}"), f"ph_{ph}")); e.setdefault("pts", []).extend(m.v[::9])
        e["rachis"] = merge([tube(e["P"][::2], e["r"][::2], 8, e["flat"], 0.2)] + [tube(np.array([sp["base"], sp["p"]]), np.full(2, 0.55 * e["r"][-1] + 0.0006), 6) for sp in e["specs"] if "base" in sp]).asset(self.asset, name + "_r"); e["pts"] = np.array(e["pts"]); return e

    def add_assets(self, asset):
        super().add_assets(asset); rng = np.random.default_rng([self.seed, 78]); lo, hi = self.R["leaf_lengths"]
        for n, rgba in (("stalk_green", "0.45 0.56 0.24 1"), ("stem_real", "0.42 0.50 0.25 1"), ("cut_end", "0.52 0.40 0.22 1"), ("clip", "0.92 0.94 0.92 0.85"),
                        ("drip", "0.05 0.05 0.05 1"), ("plastic_wall", "0.84 0.88 0.86 1"), ("grass", "0.42 0.55 0.22 1")):
            ET.SubElement(asset, "material", name=n, rgba=rgba, specular="0.15", shininess="0.25", **({"emission": "0.55"} if n == "plastic_wall" else {}))
        n = self.R["library_leaves"]
        for i, L in enumerate(np.linspace(lo, hi, n)): self.lib.append(self._library_leaf(rng, float(L), ["healthy"], f"real_leaf_{i:02d}"))
        for c in self.pc["target_classes"]: self.sick_lib[c] = [self._library_leaf(rng, float(rng.uniform(0.17, 0.23)), [c], f"real_sick_{c}_{i}") for i in range(2)]

    def _place(self, body, e, pos, Rm, rgba=None, mat="stalk_green"):
        V = dict(contype="0", conaffinity="0", group="1", pos=f4(pos), quat=f4(quat(Rm)))
        for mesh, pm in e["blades"]: ET.SubElement(body, "geom", type="mesh", mesh=mesh, material=pm, **({"rgba": f4(rgba)} if rgba is not None else {}), **V)
        if mat: ET.SubElement(body, "geom", type="mesh", mesh=e["rachis"], material=mat, **V)

    def _tint(self, rng):
        a = self.R["tint"]; g = 1 - rng.uniform(0, 1.6 * a); return [0.98 * g * (1 - rng.uniform(0, a)), g, 0.66 * g * (1 - rng.uniform(0, a)), 1]        # the photos are bluish (grey paper, shade): warmer green

    def _record(self, role, plant, P, r=None, **kw):
        self.rec_stalks.append(dict(role=role, plant=plant, curve_world=[[round(float(v), 4) for v in p] for p in P], **({"radius": round(float(r), 5)} if r is not None else {}), **kw))

    # -------------------------------------------------------------- plants
    def _photo_mode(self, tag, x, is_target_plant):
        m = super()._photo_mode(tag, x, is_target_plant); return dict(quota=(m or {}).get("quota", 0))

    def _plant(self, world, name, xy, sgn, targets, far=False, photo=None):
        C, P, lay, rng, z0 = self.R, self.cfg["plant"], self.cfg["layout"], self.rr, self.bed_top
        self._plant_y = float(xy[1]); body = ET.SubElement(world, "body", name=name, pos=f4([xy[0], xy[1], z0])); V = dict(contype="0", conaffinity="0", group="1"); H = rng.uniform(*P["height"])
        tz = sorted(t["r"]["S"][2] - z0 for t in targets); lean, wave = C["stem"]["lean"], C["stem"]["wave"]
        # stem centre line: random bends, exactly on the designed axis where a target stalk starts
        free = [h for h in np.arange(0.0, H + 0.05, 0.10) if all(abs(h - z) > 0.06 for z in tz)]; d = rng.uniform(-lean, lean, 2); piv = float(np.mean(tz)) if tz else H / 2
        kn = sorted([(h, *(d * (h - piv) / H * 1.4 + rng.uniform(-wave, wave, 2))) for h in free] + [(z, 0.0, 0.0) for z in tz]); kn = np.array(kn)
        hs = np.linspace(0, H, 34 if far else 80); axis = np.c_[spline(kn[:, 0], kn[:, 1:], hs), hs]; off = lambda h: np.array([np.interp(h, hs, axis[:, 0]), np.interp(h, hs, axis[:, 1]), h])
        nodes = []; h = P["first_node"]
        while h < H - 0.03: nodes.append(h); h += rng.uniform(*P["node_spacing"])
        nodes = [h for h in nodes if all(abs(h - z) > 0.022 for z in tz)]; r0, r1 = P["stem_radius"]; f_r = rng.uniform(0.85, 1.15)
        rad = (r0 + (r1 - r0) * hs / H) * f_r * (1 + C["stem"]["ripple"] * smooth_noise(rng, hs, 0.05).clip(-2, 2)) * (1 + 0.28 * sum(np.exp(-((hs - n) / 0.006) ** 2) for n in nodes + list(tz)))
        tube(axis, rad, 7 if far else 12, rng.uniform(0.88, 1.0)).asset(self.asset, f"stem_{name}")
        ET.SubElement(body, "geom", type="mesh", mesh=f"stem_{name}", material="stem_real", rgba=f4([0.42 * rng.uniform(0.85, 1.2), 0.50 * rng.uniform(0.85, 1.15), 0.25 * rng.uniform(0.8, 1.2), 1]), **V)
        o_w = np.array([xy[0], xy[1], z0]); rad_at = lambda h: float(np.interp(h, hs, rad))
        if not far: self.rec_stems.append(dict(plant=name, curve_world=[[round(float(v), 4) for v in p] for p in (axis + o_w)[::4]], radius=[round(float(v), 5) for v in rad[::4]]))
        # leaves
        az = rng.uniform(0, 6.3); free_nodes = []
        for hh in nodes:
            az += math.radians(P["phyllotaxis_deg"] + rng.uniform(-20, 20)); f = hh / H
            Lw = rng.uniform(0.20, 0.30) if f < 0.5 else rng.uniform(0.12, 0.24); cand = sorted(self.lib, key=lambda e: abs(e["L"] - Lw))[:4]; e = cand[int(rng.integers(4))]
            clear = lambda a_: any(abs(hh - (t["r"]["S"][2] - z0)) < 0.05 and abs((a_ - t["r"]["psi"] + math.pi) % (2 * math.pi) - math.pi) < math.radians(40) for t in targets)
            if not self._put_leaf(body, name, o_w, off(hh), az, math.radians(rng.uniform(-18, 18)), e, far, photo, sgn, avoid=clear): free_nodes.append(hh)
        # leaves that hang in front of a target stalk
        for t in targets:
            ti = [x["id"] for x in self.targets].index(t["id"]); want = C["hiding"][(ti + self.seed) % len(C["hiding"])]; got = 0
            for _ in range(60):
                if got >= want: break
                a_ = t["r"]["psi"] + math.radians(rng.choice([-1, 1]) * rng.uniform(6, 26)); hh = t["r"]["S"][2] - z0 + rng.uniform(0.035, 0.085); e = self.lib[int(rng.integers(len(self.lib) * 2 // 3))]
                got += bool(self._put_leaf(body, name, o_w, off(hh), a_, math.radians(rng.uniform(-25, 25)), e, far, None, sgn, turn=0))
            self.n_hidden[t["id"]] = got
        # side shoots: a short stem with two small leaves, in a leaf joint
        for hh in rng.choice(nodes, min(len(nodes), int(rng.integers(C["suckers_per_plant"][0], C["suckers_per_plant"][1] + 1))), replace=False):
            a_ = rng.uniform(0, 6.3); u = np.array([math.cos(a_) * 0.6, math.sin(a_) * 0.6, 0.8]); l = rng.uniform(0.025, 0.06); p0 = off(hh); p1 = p0 + l * u
            if not far and abs(xy[1] + p1[1]) < C["clearance_y"] + 0.1: continue
            ET.SubElement(body, "geom", type="capsule", fromto=f4([*p0, *p1]), size="0.002", material="stalk_green", **V)
            for k in range(2): self._put_leaf(body, name, o_w, p1, a_ + (k - 0.5) * 1.8, 0.0, self.lib[int(rng.integers(3))], far, None, sgn, role="shoot", tilt=0.5, hinge=p0)
        # stubs of leaves cut earlier
        for hh in (free_nodes + list(rng.uniform(0.03, 0.6 * H, 4)))[: int(rng.integers(C["stubs_per_plant"][0], C["stubs_per_plant"][1] + 1))]:
            if any(abs(hh - z) < 0.02 for z in tz): continue
            a_ = rng.uniform(0, 6.3); p0 = off(hh); p1 = p0 + rng.uniform(0.012, 0.030) * np.array([math.cos(a_), math.sin(a_), 0.25]); u = unit(p1 - p0)
            ET.SubElement(body, "geom", type="capsule", fromto=f4([*p0, *p1]), size="0.0026", material="stalk_green", **V)
            ET.SubElement(body, "geom", type="sphere", pos=f4(p1 + 0.0012 * u), size="0.0026", material="cut_end", **V)
            if not far: self._record("stub", name, [p0 + o_w, p1 + o_w], 0.0026)
        self._trusses(body, name, o_w, off, H, sgn, far, rng)
        if not far and self.R.get("grass_per_plant"): self._grass(body, name, rng)
        # twine: wound loosely around the stem, then straight to the crop wire; clips
        hw = np.arange(0.02, 0.85 * H, 0.03 if not far else 0.09); turns = rng.uniform(1.2, 2.6); a0 = rng.uniform(0, 6.3)
        pts = [off(h) + (rad_at(h) + 0.0018) * np.array([math.cos(a0 + turns * 2 * math.pi * h / H), math.sin(a0 + turns * 2 * math.pi * h / H), 0]) for h in hw] + [np.array([0.0, 0.0, lay["wire_height"] - z0])]
        for p0, p1 in zip(pts[:-1], pts[1:]): ET.SubElement(body, "geom", type="capsule", fromto=f4([*p0, *p1]), size="0.0011", material="twine", **V)
        for hh in rng.uniform(0.10, 0.9 * H, int(rng.integers(C["clips_per_plant"][0], C["clips_per_plant"][1] + 1))):
            if all(abs(hh - z) > 0.03 for z in tz): ET.SubElement(body, "geom", type="cylinder", pos=f4(off(hh)), size=f4([rad_at(hh) + 0.003, 0.004]), material="clip", **V)

    def _put_leaf(self, body, plant, o_w, p, az, roll, e, far, photo, sgn, turn=24, role="healthy", tilt=0.0, avoid=None, hinge=None):
        """Hang library leaf e at p (plant frame); turned away from the aisle until it keeps the robot's path free. False = no room."""
        rng = self.rr; C_y = self.R["clearance_y"]
        for k in range(turn + 1):
            Rm = Rz(az) @ Ry(-tilt) @ Rx(roll); pts = e["pts"] @ Rm.T + p + o_w
            if (far or np.min(np.abs(pts[:, 1])) >= C_y) and not (avoid and avoid(az)): break
            az += math.radians(15) * (1 if ((az + sgn * math.pi / 2) % (2 * math.pi)) < math.pi else -1) if not (avoid and avoid(az)) else math.radians(47)
        else: return False
        tint = self._tint(rng); wp = lambda v: Rm @ v + p + o_w; cut = wp(e["at"](0.050)[0])
        if photo and photo.get("quota", 0) > 0 and self.pc["distractors"]["z_range"][0] <= (p + o_w)[2] <= self.pc["distractors"]["z_range"][1]:
            cl = self.pc["target_classes"]; n = sum(l["role"] == "distractor" for l in self.photo_leaves); e2 = self.sick_lib[cl[n % 3]][n // 3 % 2]; c2 = wp(e2["at"](0.050)[0])
            if not self._reachable(c2) and (far or np.min(np.abs((e2["pts"] @ Rm.T + p + o_w)[:, 1])) >= C_y): photo["quota"] -= 1; e, cut, role, tint = e2, c2, "distractor", None
        pw = e["pts"] @ Rm.T + p + o_w
        if not far and self._touchable(pw): self.soft_leaves.append(dict(e=e, pos=p + o_w, R=Rm, tint=tint, plant=plant, role=role, hinge=None if hinge is None else hinge + o_w))
        else: self._place(body, e, p, Rm, tint)
        if role in ("healthy", "distractor") and not (far and role == "healthy"):
            n = sum(l["role"] == role for l in self.photo_leaves)
            self.photo_leaves.append(dict(
                id=f"{role}_{n + 1:03d}", role=role, plant=plant, leaf_type=e["name"], photo_kind="h0" if role == "healthy" else self.photo.photos[e["photos"][0]]["cls"],
                stem_xy_world=[round(float(v), 5) for v in (p + o_w)[:2]], node_z_world=round(float((p + o_w)[2]), 5), azimuth_deg=round(math.degrees(az) % 360, 2),
                cut_point_world=[round(float(v), 5) for v in cut], reachable_from_a_stop=bool(self._reachable(cut)),
                leaflets=[dict(photo=ph, photo_class=self.photo.photos[ph]["cls"], kind=sp["kind"], base_world=[round(float(v), 5) for v in wp(sp["p"])]) for sp, ph in zip(e["specs"], e["photos"])]))
            Fd = self.R.get("field") or {}; kp = {}
            if Fd:                                        # keypoints for automatic labels: joint on the stem axis, stalk edge at the stem surface, first side branch
                sa1 = min(sp["sa"] for sp in e["specs"] if sp["kind"] == "main"); w3 = lambda v: [round(float(x), 5) for x in wp(e["at"](v)[0])]
                kp = dict(joint_world=w3(0.0), edge_world=w3(Fd["stem_r"]), first_branch_world=w3(sa1), cut_world=w3((Fd["stem_r"] + sa1) / 2))
            self._record(role, plant, [wp(e["at"](v)[0]) for v in CURVE_S], e["rc"], **kp)
        return True

    # -------------------------------------------------------------- soft leaves
    def _touchable(self, pts):
        S = self.soft
        if not S.get("enabled"): return False
        z = (pts[:, 2] > S["z_range"][0]) & (pts[:, 2] < S["z_range"][1])
        return any(bool(np.any(z & (np.hypot(pts[:, 0] - a["stop_pose"]["x"] - SHOULDER_X, pts[:, 1]) < S["reach"]) & (np.abs(pts[:, 0] - a["stop_pose"]["x"] - SHOULDER_X) < S.get("x_window", 9.0)))) for a in self.areas)

    def _contact_attr(self, blade=False):
        """Stalk: normal soft contact. Leaf blade: folds, so the plate sinks in and carries almost no force (RULES amendment 2)."""
        return dict(contype="0", conaffinity="1", condim="3", friction=f4([self.soft["friction"], 0.005, 0.0001]), solref="0.02 1", solimp="0.02 0.1 0.02" if blade else "0.5 0.95 0.003", priority="1", group="3", mass="0", rgba="0.2 0.6 0.9 0.4")

    def _soft_parts(self, e):
        """Library leaf e cut in two at the second hinge: per part the drawn meshes, the contact shapes and the mass (shared by all copies of the leaf)."""
        if "soft" in e: return e["soft"]
        s, L, at, r, flat = e["s"], e["L"], e["at"], e["r"], e["flat"]; s2 = self.soft["split"] * L; parts = []
        left = {ph: list(ms) for ph, ms in e["by"].items()}; leaflets = [(sp, ph, left[ph].pop(0)) for sp, ph in zip(e["specs"], e["photos"])]
        for k, (lo, hi) in enumerate(((0.0, s2), (s2, L + 1e-9))):
            o = at(lo)[0] if k else np.zeros(3); mine = [(sp, ph, m) for sp, ph, m in leaflets if lo <= min(sp["sa"], L) < hi]; by = {}; blades = []
            for sp, ph, m in mine: by.setdefault(ph, []).append(m)
            for i, (ph, ms) in enumerate(by.items()): blades.append((merge(ms).shift(o).asset(self.asset, f"{e['name']}_p{k}_b{i}"), f"ph_{ph}"))
            j = np.where((s >= lo - 0.003) & (s <= min(hi, L) + 0.003))[0]; rach = tube(e["P"][j], r[j], 8, flat, 0.2).shift(o)
            area = sum(mesh_area(m) / 2 for _, _, m in mine); ds = np.diff(s[j]); mass = self.soft["area_mass"] * area + float(np.sum(math.pi * flat * r[j][1:] ** 2 * ds)) * 1000.0
            pts = np.array([v for _, _, m in mine for v in m.v] + list(e["P"][j])) - o; var = pts.var(0) + 1e-6
            q = np.linspace(max(lo, 0.012), min(hi, L), 3); caps = [(at(a)[0] - o, at(b)[0] - o, float(np.interp((a + b) / 2, s, r))) for a, b in zip(q[:-1], q[1:])]
            T = unit(at(lo + 0.01)[0] - at(lo)[0]); ay = unit(np.cross([0, 0, 1.0], T)); az = unit(np.cross(T, ay))
            parts.append(dict(o=o, blades=blades, rachis=rach.asset(self.asset, f"{e['name']}_p{k}_r"), mass=mass, com=pts.mean(0), var=var, caps=caps, plates=[plate(m.v, o) for sp, _, m in mine if sp["kind"] != "small"], axes=(ay, az)))
        e["soft"] = parts; return parts

    def _springs(self, e):
        """[(k up/down, k sideways)] of the two hinges: a force at 90 % of the length moves that point as far as the tapering beam does."""
        s, L, r, f = e["s"], e["L"], e["r"], e["flat"]; x, s2, a = 0.9 * L, self.soft["split"] * L, 0.30 * L; E = self.soft["E_MPa"] * 1e6; q = np.linspace(0, x, 400); rq = np.interp(q, s, r); out = []
        for lo, hi, sh in ((0.0, a, 0.0), (a, x, s2)):
            m = (q >= lo) & (q <= hi); out.append(tuple((x - sh) ** 2 / float(np.trapz((x - q[m]) ** 2 / (E * math.pi / 4 * rq[m] ** 4 * fl), q[m])) for fl in (f ** 3, f)))
        return out

    def _add_soft(self, world):
        C, CB = self._contact_attr(), self._contact_attr(blade=True); V = dict(contype="0", conaffinity="0", group="1", mass="0"); z_ = self.soft["damping_ratio"]; self.rec_soft = []
        for n, lf in enumerate(self.soft_leaves):
            e = lf["e"]; parts, ks = self._soft_parts(e), self._springs(e); col = {"rgba": f4(lf["tint"])} if lf["tint"] is not None else {}; parent, prev, names, joints = world, np.zeros(3), [], []
            sh = lf.get("hinge") is not None; hz = lf["R"].T @ (lf["pos"] - lf["hinge"]) if sh else np.zeros(3)          # side-shoot leaf: first hinge at the shoot's base (amendment 6)
            for k, p in enumerate(parts):
                g0 = hz if k == 0 else np.zeros(3); pos = (lf["hinge"] if sh else lf["pos"]) if k == 0 else p["o"] - prev + (hz if k == 1 else 0)
                nm = f"soft_{n:03d}" + ("" if k == 0 else "_tip"); b = ET.SubElement(parent, "body", name=nm, gravcomp="1", pos=f4(pos, 6), **({"quat": f4(quat(lf["R"]), 9)} if k == 0 else {}))
                v, ms = p["var"], p["mass"]; ET.SubElement(b, "inertial", pos=f4(p["com"] + g0, 6), mass=f4(ms, 7), diaginertia=f4([ms * (v[1] + v[2]), ms * (v[0] + v[2]), ms * (v[0] + v[1])], 12))
                beyond = [(q["mass"], q["com"] + q["o"] - p["o"] + g0, q["var"]) for q in parts[k:]]; J = sum(m * (float(c @ c) + float(np.sum(vv))) for m, c, vv in beyond)
                for ax, kk, t in zip(p["axes"], ks[k], ("pitch", "yaw")):
                    ET.SubElement(b, "joint", name=f"{nm}_{t}", type="hinge", axis=f4(ax, 6), stiffness=f4(kk, 7), damping=f4(2 * z_ * math.sqrt(kk * J), 8), armature="1e-6", limited="false"); joints.append(f"{nm}_{t}")
                for mesh, pm in p["blades"]: ET.SubElement(b, "geom", type="mesh", mesh=mesh, material=pm, pos=f4(g0, 6), **col, **V)
                ET.SubElement(b, "geom", type="mesh", mesh=p["rachis"], material="stalk_green", pos=f4(g0, 6), **V)
                for a_, b_, rr in p["caps"]: ET.SubElement(b, "geom", type="capsule", fromto=f4([*(a_ + g0), *(b_ + g0)], 6), size=f4(rr, 6), **C)
                if k == 0 and sh: ET.SubElement(b, "geom", type="capsule", fromto=f4([0, 0, 0, *hz], 6), size="0.002", **C)          # the shoot bends with its leaf
                if self.soft.get("blades_touch"): [ET.SubElement(b, "geom", type="ellipsoid", pos=f4(c, 6), quat=f4(quat(R_), 6), size=f4(h, 6), **CB) for c, R_, h in [(c + g0, R_, h) for c, R_, h in p["plates"]]]   # amendment 5: off
                parent, prev = b, p["o"]; names.append(nm)
            self.qpos_extra += [0.0] * 4
            self.rec_soft.append(dict(bodies=names, joints=joints, plant=lf["plant"], role=lf["role"], leaf_type=e["name"], length=round(e["L"], 4), mass_g=round(1e3 * sum(p["mass"] for p in parts), 2), stiffness_Nm_per_rad=[[round(v, 5) for v in q] for q in ks],
                                      tip_body=names[-1], push_point_local=[round(float(v), 5) for v in e["at"](0.9 * e["L"])[0] - parts[1]["o"]], hinge_at_shoot_base=sh))

        # (limit 1e-6: the default 1e-4 froze slow leaves at the end of a swing, 3 mm from their place)
        # an untouched leaf sleeps (no computing time) until the robot touches it; the robot and the sick leaves never sleep
        opt = self._root.find("option"); opt.set("sleep_tolerance", "1e-6"); fl = opt.find("flag"); fl = ET.SubElement(opt, "flag") if fl is None else fl; fl.set("sleep", "enable")
        for b in world.findall("body"):
            if b.find("joint") is not None or b.find("freejoint") is not None: b.set("sleep", "allowed" if b.get("name", "").startswith("soft_") else "never")

    def _grass(self, body, name, rng):
        """Grass and weed blades from the bed around the plant (visual only), kept out of the robot's path."""
        ms = []
        for _ in range(int(rng.integers(*self.R["grass_per_plant"]))):
            p0 = np.array([rng.uniform(-0.25, 0.25), rng.uniform(-0.25, 0.25), 0.0]); h = rng.uniform(0.06, 0.32); w = rng.uniform(0.003, 0.009); a_ = rng.uniform(0, 6.3); lean = rng.uniform(0.2, 1.1)
            d = np.array([math.cos(a_), math.sin(a_), 0.0]); t = np.linspace(0, 1, 6)[:, None]; C = p0 + t * h * (np.array([0, 0, 1.0]) * (1 - 0.5 * lean * t) + d * lean * t)
            if np.min(np.abs(C[:, 1] + self._plant_y)) < self.R["clearance_y"] + 0.02: continue
            s_ = np.cross(d, [0, 0, 1.0]); G = np.stack([C - s_ * w * (1 - t) / 2, C, C + s_ * w * (1 - t) / 2], 1); m = Mesh(); m.grid(G); ms.append(m)
        if ms: ET.SubElement(body, "geom", type="mesh", mesh=merge(ms).asset(self.asset, f"grass_{name}"), material="grass", contype="0", conaffinity="0", group="1")

    def _trusses(self, body, name, o_w, off, H, sgn, far, rng):
        P = self.cfg["plant"]; V = dict(contype="0", conaffinity="0", group="1"); ripe = ["tomato_red", "tomato_orange", "tomato_breaker", "tomato_mature_green", "tomato_green"]
        for k, hh in enumerate(sorted(rng.uniform(0.14, H - 0.14, int(rng.integers(P["trusses"][0], P["trusses"][1] + 1))))):
            for _ in range(20):
                a_ = rng.uniform(0, 6.3)
                if far or abs(o_w[1] + 0.11 * math.sin(a_)) > self.R["clearance_y"] + 0.11: break
            else: continue
            d = np.array([math.cos(a_), math.sin(a_), 0.0]); l = rng.uniform(0.07, 0.11); t_ = np.linspace(0, 1, 7); C = off(hh) + np.outer(l * t_, d) + np.outer(0.35 * l * t_ - 0.9 * l * t_ ** 2, [0, 0, 1.0])
            for p0, p1 in zip(C[:-1], C[1:]): ET.SubElement(body, "geom", type="capsule", fromto=f4([*p0, *p1]), size="0.0021", material="stalk_green", **V)
            if not far: self._record("truss", name, C + o_w, 0.0021)
            nf = int(rng.integers(P["fruits_per_truss"][0], P["fruits_per_truss"][1] + 1))
            for j in range(nf):
                u = 0.35 + 0.65 * (j + 0.5) / nf; pa = np.array([np.interp(u, t_, C[:, i]) for i in range(3)]); r = rng.uniform(*P["fruit_radius"]) * (1.05 - 0.2 * u)
                c = pa + np.cross(d, [0, 0, 1.0]) * (0.020 if j % 2 else -0.020) + np.array([0, 0, -0.016 - r * 0.85]); m = ripe[min(4, max(0, int(k * 1.4 + u * 1.5 + rng.uniform(-0.6, 0.9))))]
                ET.SubElement(body, "geom", type="capsule", fromto=f4([*pa, *(c + [0, 0, 0.85 * r])]), size="0.0012", material="stalk_green", **V)
                ET.SubElement(body, "geom", type="ellipsoid", pos=f4(c), size=f4([r, r, 0.85 * r]), quat=f4(quat(Rz(rng.uniform(0, 6.3)) @ Rx(rng.uniform(-0.3, 0.3)))), material=m, **V)
                ET.SubElement(body, "geom", type="mesh", mesh="calyx", pos=f4(c + [0, 0, 0.85 * r - 0.0015]), quat=f4(quat(Rz(rng.uniform(0, 6.3)))), material="calyx", **V)

    # -------------------------------------------------------------- surroundings
    def add_static(self, root, world, light=None):
        super().add_static(root, world, light); self._root = root; rng = np.random.default_rng([self.seed, 79]); lay, Lt = self.cfg["layout"], self.R["light"]; V = dict(contype="0", conaffinity="0", group="1")
        s, a, w = rng.uniform(*Lt["sun"]), rng.uniform(*Lt["ambient"]), rng.uniform(*Lt["warmth"]); col = lambda v: f4([v * (1 + w), v, v * (1 - w)])
        sun = next(g for g in world.findall("light") if g.get("name") == "sun"); az = rng.uniform(0, 6.3); el = rng.uniform(0.35, 0.9)
        sun.set("dir", f4([el * math.cos(az), el * math.sin(az), -1])); sun.set("pos", "3 0 4"); sun.set("diffuse", col(s)); sun.set("castshadow", "true" if Lt["shadows"] else "false")
        vis = root.find("visual"); vis.find("map").set("shadowclip", "0.45"); vis.find("quality").set("shadowsize", "8192"); head = vis.find("headlight"); head.set("ambient", col(a)); head.set("diffuse", col(0.5 * a))
        self.light = dict(sun=round(float(s), 3), ambient=round(float(a), 3), warmth=round(float(w), 3))
        x0, x1 = self.lines["left"][0] - 0.5, self.lines["left"][-1] + 0.5
        for sgn in (1, -1):
            ET.SubElement(world, "geom", type="box", size=f4([(x1 - x0) / 2 + 1.5, 0.01, 1.3]), pos=f4([(x0 + x1) / 2, sgn * 2.6, 1.3]), material="plastic_wall", **V)
            for dy in (-0.07, 0.6):                                                                   # drip lines on the beds
                y = sgn * (self.y_line + dy); xs = np.linspace(x0, x1, 12); ys = y + rng.uniform(-0.012, 0.012, 12)
                for i in range(11): ET.SubElement(world, "geom", type="capsule", fromto=f4([xs[i], ys[i], self.bed_top + 0.012, xs[i + 1], ys[i + 1], self.bed_top + 0.012]), size="0.008", material="drip", **V)
            for _ in range(int(self.R["litter_per_m"] * (x1 - x0))):                                   # dry leaves on the beds
                e = self.lib[int(rng.integers(len(self.lib)))]; g = rng.uniform(0.5, 0.9); p = [rng.uniform(x0, x1), sgn * rng.uniform(0.42, 1.2), self.bed_top + rng.uniform(0.015, 0.03)]
                mesh, pm = e["blades"][0]; Rm = Rz(rng.uniform(0, 6.3)) @ Ry(rng.uniform(0.2, 0.7)) @ Rx(rng.uniform(-0.3, 0.3))
                ET.SubElement(world, "geom", type="mesh", mesh=mesh, material=pm, rgba=f4([g, 0.72 * g, 0.42 * g, 1]), pos=f4(p), quat=f4(quat(Rm)), **V)
            if sgn == 1:                                                                               # one dense hedge piece, repeated as the rows further back
                ms = []
                for _ in range(130):
                    m0 = self.leaf_meshes[int(rng.integers(len(self.leaf_meshes)))]; Rm = Rz(rng.uniform(0, 6.3)); o = np.array([rng.uniform(-0.6, 0.6), rng.uniform(-0.12, 0.12), rng.uniform(0.05, 1.5)]); b = Mesh()
                    for sp in m0["specs"]:
                        if sp["kind"] == "small": continue
                        G, Tc = leaflet(sp["p"], sp["phi"], sp["side"], sp["length"] * 1.5, sp["beta"], sp["droop"], sp["cup"], sp["curl"], sp["twist"], 5); b.grid(G @ Rm.T + o, Tc)
                    ms.append(b)
                for k in range(3):                                                             # its stems
                    h = np.linspace(0, 1.7, 12); ms.append(tube(np.c_[-0.42 + 0.42 * k + 0.02 * np.sin(5 * h + k), 0.02 * np.cos(4 * h + k), h], np.full(12, 0.006), 6))
                merge(ms).asset(self.asset, "hedge")
            for x in np.arange(x0, x1 + 0.6, 1.15):
                ET.SubElement(world, "geom", type="mesh", mesh="hedge", material="leaf_dark", pos=f4([x, sgn * 1.85, self.bed_top]), quat=f4(quat(Rz(rng.choice([0, math.pi])))), **V)

    # -------------------------------------------------------------- target leaves
    def add_targets(self, world, equality):
        """As TomatoAisle.add_targets (same bodies, joints, weld and contact settings) with the bent, uneven stalk."""
        T, Q = self.cfg["target"], self.R["petiole"]; rng = np.random.default_rng([self.seed, 80]); kh, dh = T["hinge_stiffness"], T["hinge_damping"]
        for ti, t in enumerate(self.targets):
            r, s = t["r"], t["spec"]; tid, L, S, Rl, rise, sc = t["id"], s["L"], t["r"]["S"], Rz(t["r"]["psi"]), s["rise"], T["cut_distance"]; ql = quat(Rl)
            cls = self.pc["target_classes"][(ti + self.seed) % 3]; CR = self.R.get("cut_rule") or {}; Fd = self.R.get("field") or {}
            if CR.get("enabled"):                         # cut between the main stem and the first side branch (student, 2026-12-17): the gap decides the cut point
                g = rng.uniform(*Fd["first_branch_m"]); sa1 = Fd["stem_r"] + g; s_mid = Fd["stem_r"] + g / 2
            else: g = sa1 = s_mid = None
            e = self._leaf(rng, L, rise, sc, [cls], self.pc["grid_target"], tid, n_photos=4, radius=rng.uniform(*Q["radius"]), first=sa1)
            for ph in dict.fromkeys(e["photos"]): self.photo.declare(self.asset, ph)
            self.target_photo[tid] = dict(photo_class=cls, leaflets=[]); at, s_all = e["at"], e["s"]
            # touchable piece: straight capsule fitted to the bent stalk around the cut
            lo_, hi_ = (Fd["stem_r"] + CR["margin_m"], sa1 - CR["margin_m"]) if sa1 else Q["touch"]; hl = (hi_ - lo_) / 2; m = np.linspace(lo_, hi_, 21); X = np.array([at(v)[0] for v in m]); c0 = X.mean(0); u = unit(np.linalg.svd(X - c0)[2][0]); u = u if u[0] > 0 else -u
            gap = float(np.linalg.norm((X - c0) - np.outer((X - c0) @ u, u), axis=1).max()); rc = e["rc"] * math.sqrt(e["flat"]); s_cut = s_mid if s_mid else e["s_cut"]; cp = at(s_cut)[0]
            pb = ET.SubElement(world, "body", name=f"petiole_body_{tid}", pos=f4(S, 7), quat=f4(ql, 9)); ET.SubElement(pb, "inertial", pos=f4(cp), mass=f4(T["petiole_mass"]), diaginertia="1e-7 1e-7 1e-7")
            kp = {a: (T["petiole_stiffness"], {}) for a in "xyz"}
            if self.soft.get("enabled"):                 # sideways and up/down: the beam between stem and cut; the spring's rest position carries the weight
                q = np.linspace(0, s_cut, 200); I = math.pi / 4 * np.interp(q, s_all, e["r"]) ** 4; b_ = float(np.trapz((s_cut - q) ** 2 / (self.soft["E_MPa"] * 1e6 * I), q)); ky, kz = e["flat"] / b_, e["flat"] ** 3 / b_
                kp.update(y=(ky, {}), z=(kz, dict(springref=f4((T["mass"] + T["petiole_mass"]) * 9.81 / kz, 6)))); self.k_cut[tid] = [round(ky, 1), round(kz, 1)]
            for ax, nm in (("1 0 0", "x"), ("0 1 0", "y"), ("0 0 1", "z")):
                ET.SubElement(pb, "joint", name=f"petiole_{tid}_{nm}", type="slide", axis=ax, stiffness=f4(kp[nm][0]), damping=f4(T["petiole_damping"]), armature=f4(T["mass"] if sa1 else 0.001), limited="false", **kp[nm][1])          # amendment 8: the leaf moves with the stalk near the stem
            ET.SubElement(pb, "geom", name=f"petiole_{tid}", type="capsule", fromto=f4([*(c0 - hl * u), *(c0 + hl * u)], 7), size=f4(rc), contype="0", conaffinity="1", condim="3",
                          friction="0.8 0.005 0.0001", solref=f4(T["petiole_contact_solref"]), solimp=f4(T["petiole_contact_solimp"]), priority="1", group="3", rgba="0.9 0.2 0.2 0.5")
            cw = np.array([at(v)[0] for v in CURVE_S]) @ Rl.T + S
            self.target_curve[tid] = dict(petiole_curve_world=[[round(float(v), 5) for v in p] for p in cw], petiole_radius=round(rc, 5), petiole_fit_gap_mm=round(1e3 * gap, 2),
                                          petiole_bend_deg=round(bend_deg(s_all, e["P"]), 1), leaves_in_front=self.n_hidden.get(tid, 0))
            if sa1:
                wp = lambda v: [round(float(x), 5) for x in at(v)[0] @ Rl.T + S]; fb = [sp for sp in e["specs"] if abs(sp["sa"] - sa1) < 0.006 and sp["kind"] == "main"]
                self.target_curve[tid].update(cut_rule="between the main stem and the first side branch (student, 2026-12-17)", cut_point_world=wp(s_mid), stem_surface_world=wp(Fd["stem_r"]),
                                              first_branch_world=wp(sa1), gap_mm=round(1e3 * g, 2), cut_from_stem_surface_mm=round(1e3 * g / 2, 2),
                                              first_branch_leaflet_bases_world=[[round(float(x), 5) for x in sp["p"] @ Rl.T + S] for sp in fb])
            bounds = [0.0, 0.43 * L, 0.69 * L, L + 1e-9]; seg_parent, prev_o, parts = world, np.zeros(3), []
            for k in range(3):
                lo, hi = bounds[k], bounds[k + 1]; o = at(lo)[0] if k else np.zeros(3)
                Fd = self.R.get("field") or {}
                pm = [(crinkle(photo_leaflet(self.photo, ph, self.pc["grid_target"] if sp["kind"] != "small" else 16, sp, Fd.get("width_scale", self.pc["width_scale"]), self.pc["length_scale"]), rng, Fd.get("crinkle_mm", 0.0) * 1e-3), ph, i, sp)
                      for i, (sp, ph) in enumerate(zip(e["specs"], e["photos"])) if lo <= min(sp["sa"], L) < hi]
                j = np.where((s_all >= lo - 0.003) & (s_all <= min(hi, L) + 0.003))[0]
                stalks = [tube(np.array([sp["base"], sp["p"]]), np.full(2, 0.55 * e["r"][-1] + 0.0006), 6) for _, _, _, sp in pm if "base" in sp]
                parts.append((o, pm, merge([tube(e["P"][j], e["r"][j], 12, e["flat"], 0.22)] + stalks), lo, hi))
            nv = [sum(len(m_[0].v) for m_ in p_[1]) + len(p_[2].v) for p_ in parts]; tot = sum(nv)
            for k, (o, pm, rach, lo, hi) in enumerate(parts):
                name = f"leaf_{tid}" if k == 0 else f"leaf_{tid}_s{k + 1}"
                b = ET.SubElement(world, "body", name=name, pos=f4(S, 7), quat=f4(ql, 9)) if k == 0 else ET.SubElement(seg_parent, "body", name=name, pos=f4(o - prev_o, 7))
                pts = np.array([v for m_ in pm for v in m_[0].v] + list(rach.v)) - o; ms = T["mass"] * nv[k] / tot; com, var = pts.mean(0), pts.var(0) + 1e-6
                ET.SubElement(b, "inertial", pos=f4(com, 6), mass=f4(ms), diaginertia=f4([ms * (var[1] + var[2]), ms * (var[0] + var[2]), ms * (var[0] + var[1])]))
                if k == 0: ET.SubElement(b, "freejoint", name=f"leaf_{tid}_free")
                else:
                    for ax, nm in (("0 1 0", "pitch"), ("0 0 1", "yaw")):
                        ET.SubElement(b, "joint", name=f"leaf_{tid}_{nm}{k + 1}", type="hinge", axis=ax, stiffness=f4(kh[k - 1]), damping=f4(dh[k - 1]), armature="1e-6", limited="false")
                G = dict(contype="0", conaffinity="0", group="1", mass="0"); L_ = dict(contype="2", conaffinity="0", condim="3", friction="0.9 0.01 0.001", group="3", mass="0", rgba="0.5 0.5 0.1 0.4")
                for m_, ph, i, sp in pm:
                    ET.SubElement(b, "geom", type="mesh", mesh=m_.shift(o).asset(self.asset, f"{name}_lf{i}"), material=f"ph_{ph}", **G)
                    self.target_photo[tid]["leaflets"].append(dict(index=i, photo=ph, photo_class=cls, kind=sp["kind"], segment_body=name, base_local=[round(float(v), 5) for v in sp["p"] - o],
                                                                   base_design_world=[round(float(v), 5) for v in S + Rl @ sp["p"]]))
                    ET.SubElement(b, "geom", type="sphere", pos=f4(np.mean(np.array(m_.v), 0) - o), size="0.006", **L_)
                    if self.soft.get("enabled") and self.soft.get("blades_touch") and sp["kind"] != "small":
                        c_, R_, h_ = plate(m_.v, o); ET.SubElement(b, "geom", type="ellipsoid", pos=f4(c_, 6), quat=f4(quat(R_), 6), size=f4(h_, 6), **self._contact_attr(blade=True))
                ET.SubElement(b, "geom", type="mesh", mesh=rach.shift(o).asset(self.asset, f"{name}_rachis"), material="stalk_green", **G)
                ET.SubElement(b, "geom", type="capsule", fromto=f4([*(at(lo)[0] - o), *(at(min(hi, L))[0] - o)]), size="0.004", **L_)
                if self.soft.get("enabled") and k: ET.SubElement(b, "geom", type="capsule", fromto=f4([*(at(lo)[0] - o), *(at(min(hi, L))[0] - o)], 6), size=f4(float(np.interp((lo + min(hi, L)) / 2, s_all, e["r"])), 6), **self._contact_attr())
                seg_parent, prev_o = b, o
            ET.SubElement(equality, "weld", name=f"leaf_weld_{tid}", body1=f"leaf_{tid}", body2=f"petiole_body_{tid}", relpose="0 0 0 1 0 0 0", solref=f4(T["weld_solref"]))
            self.qpos_extra += [0.0, 0.0, 0.0] + [float(v) for v in f4(S, 7).split()] + [float(v) for v in f4(ql, 9).split()] + [0.0] * 4

        if self.soft.get("enabled"): self._add_soft(world)

    # -------------------------------------------------------------- manifest
    def manifest(self):
        m = super().manifest(); m.update(scene="real", scene_seed=self.seed, light=self.light)
        for a in m["areas"]:
            for side in ("left", "right"):
                for t in a["sides"][side]:
                    if "cut_rule" in self.target_curve[t["id"]]: t["design_cut_point_world"] = t["cut_point_world"]
                    t.update(self.target_curve[t["id"]])
                    if "cut_rule" in t: t["precut_point_world"] = [round(float(c - m["approach_offset"] * a_), 5) for c, a_ in zip(t["cut_point_world"], t["approach_dir_world"])]
        m["plants"] = dict(note="centre lines in the world frame: stems; stalks every 5 mm from the joint (healthy / distractor leaves), stubs, trusses", stems=self.rec_stems, stalks=self.rec_stalks)
        if self.soft.get("enabled"): m["soft_leaves"] = dict(E_MPa=self.soft["E_MPa"], note="leaves in the arm's reach: two spring hinges, touch only the robot", target_stalk_N_per_m=self.k_cut, leaves=self.rec_soft)
        return m
