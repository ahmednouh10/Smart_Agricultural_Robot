#!/usr/bin/env python3
"""Two kinematic figures of the robot, styled after the student's examples (Kinematic diagram.jpg / .png):
  (1) robot_kinematics_photo   : orthographic side render of the CAD (MuJoCo) with numbered joint motions, the base and
                                 tool frames and dimension lines;
  (2) robot_kinematic_diagram  : isometric schematic (joint cylinders, DH-style frames, rotation arrows, links, shear).
Every position, axis and dimension is read from the MuJoCo model generated from the URDF (no hand-typed geometry).

  # model with the CAD meshes (system Python, ROS sourced):
  python3 ros2_ws/src/greenhouse_robot_mujoco/scripts/generate_mjcf.py --track A --visual --out /tmp/kin/robotA.xml
  # figures (MuJoCo venv; renders on Mesa/AMD):
  ~/venvs/mujoco4/bin/python docs/kinematic_figures/make_kinematic_figures.py /tmp/kin/robotA.xml"""
import math, os, sys
os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/50_mesa.json")
import numpy as np, mujoco
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, Polygon

OUT = os.path.dirname(os.path.abspath(__file__))
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
RED, BLUE, ORANGE, INK = "#d7261e", "#1f4fd6", "#f28c1b", "#202020"
plt.rcParams.update({"font.family": "DejaVu Sans", "font.size": 11})


def model(path, q, extra_cam=None):
    sp = mujoco.MjSpec.from_file(path)
    if extra_cam:
        c = sp.worldbody.add_camera(); c.name = "side"; c.proj = mujoco.mjtProjection.mjPROJ_ORTHOGRAPHIC
        c.fovy, c.pos = extra_cam["fovy"], extra_cam["pos"]
        c.alt.type = mujoco.mjtOrientation.mjORIENTATION_XYAXES; c.alt.xyaxes = extra_cam["xyaxes"]
    m = sp.compile(); d = mujoco.MjData(m); mujoco.mj_resetDataKeyframe(m, d, 0)
    for j, v in zip(ARM, q): d.qpos[m.jnt_qposadr[m.joint(j).id]] = v
    mujoco.mj_forward(m, d)
    return m, d


def geo(m, d):
    """Joint anchors/axes, TCP pose and a few base points (world, metres)."""
    J = {j: (d.xanchor[m.joint(j).id].copy(), d.xaxis[m.joint(j).id].copy()) for j in ARM}
    s = m.site("tcp").id
    tcp = (d.site_xpos[s].copy(), d.site_xmat[s].reshape(3, 3).copy())
    fp = d.site_xpos[m.site("base_footprint").id].copy()
    wheels = {b: d.xpos[m.body(b).id].copy() for b in ("rear_right_wheel_link", "front_right_wheel_link",
                                                        "rear_left_wheel_link", "front_left_wheel_link")}
    return J, tcp, fp, wheels


def platform(m, d):
    """Base platform = the base_link collision box with the largest footprint: centre and half sizes (world)."""
    b = m.body("base_link").id
    g = max((g for g in range(m.ngeom) if m.geom_bodyid[g] == b and m.geom_type[g] == mujoco.mjtGeom.mjGEOM_BOX),
            key=lambda g: m.geom_size[g][0] * m.geom_size[g][1])
    return d.geom_xpos[g].copy(), m.geom_size[g].copy()


def lift_range(m):
    return m.jnt_range[m.joint("lift_joint").id].copy()


# ===================================================================================== (1) annotated side render
def photo(path):
    q = (0.20, 0.0, 0.0, 0.0)
    cam = dict(fovy=2.2, pos=[0.20, -4.0, 0.70], xyaxes=[1, 0, 0, 0, 0, 1])     # looking +y at the robot's right side
    m, d = model(path, q, cam)
    W = H = 2400; m.vis.global_.offwidth, m.vis.global_.offheight = W, H
    m.vis.headlight.ambient[:] = 0.30; m.vis.headlight.diffuse[:] = 0.55; m.vis.headlight.specular[:] = 0.1
    m.light_castshadow[:] = 0
    r = mujoco.Renderer(m, H, W); r.update_scene(d, camera="side"); rgb = r.render().astype(float)
    r.enable_segmentation_rendering(); r.update_scene(d, camera="side"); seg = r.render(); r.disable_segmentation_rendering()
    gid = np.where(seg[..., 1] == int(mujoco.mjtObj.mjOBJ_GEOM), seg[..., 0], -1)
    gid[gid == m.geom("floor").id] = -1
    mask = gid >= 0
    # grey CAD-photo look: luminance, contrast stretch over the robot, dark outlines at part boundaries
    lum = rgb @ np.array([0.299, 0.587, 0.114]); lo, hi = np.percentile(lum[mask], [2, 99.5])
    g = np.clip((lum - lo) / max(hi - lo, 1) * 170 + 70, 0, 255)
    edge = np.zeros_like(mask)
    edge[:-1] |= gid[:-1] != gid[1:]; edge[:, :-1] |= gid[:, :-1] != gid[:, 1:]
    g = np.where(edge & (np.roll(mask, 1, 0) | mask), 45, g); img = np.where(mask, g, 255).astype(np.uint8)
    # world extent of the orthographic image (x right, z up)
    half = cam["fovy"] / 2; cx, cz = cam["pos"][0], cam["pos"][2]
    ext = [cx - half, cx + half, cz - half, cz + half]
    J, tcp, fp, wh = geo(m, d)
    rows, cols = np.where(mask); px = lambda c: ext[0] + c / W * (ext[1] - ext[0]); pz = lambda rr: ext[3] - rr / H * (ext[3] - ext[2])
    rx0, rx1, rz0, rz1 = px(cols.min()), px(cols.max()), pz(rows.max()), pz(rows.min())

    fig, ax = plt.subplots(figsize=(11, 9.2))
    ax.imshow(img, cmap="gray", vmin=0, vmax=255, extent=ext, interpolation="lanczos")
    ax.set_xlim(rx0 - 0.30, rx1 + 0.26); ax.set_ylim(rz0 - 0.16, rz1 + 0.12); ax.set_aspect("equal"); ax.axis("off")
    mm = lambda v: f"{1e3 * v:.1f} mm".replace(".0 mm", " mm")

    def dim(p0, p1, off, text, horiz=True, tpos=0.5, tside=1):
        """Dimension line between two world points, offset `off` perpendicular, with extension lines."""
        (x0, z0), (x1, z1) = p0, p1
        if horiz:
            zl = z0 + off if off is not None else z0
            ax.plot([x0, x0], [z0, zl + 0.012 * np.sign(off or 1)], lw=0.6, color=INK)
            ax.plot([x1, x1], [z1, zl + 0.012 * np.sign(off or 1)], lw=0.6, color=INK)
            ax.add_patch(FancyArrowPatch((x0, zl), (x1, zl), arrowstyle="<|-|>", mutation_scale=9, lw=0.8, color=INK))
            ax.text(x0 + tpos * (x1 - x0), zl + 0.018 * tside, text, ha="center", va="bottom" if tside > 0 else "top", fontsize=10.5, bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.0))
        else:
            xl = x0 + off
            ax.plot([x0, xl + 0.012 * np.sign(off)], [z0, z0], lw=0.6, color=INK)
            ax.plot([x1, xl + 0.012 * np.sign(off)], [z1, z1], lw=0.6, color=INK)
            ax.add_patch(FancyArrowPatch((xl, z0), (xl, z1), arrowstyle="<|-|>", mutation_scale=9, lw=0.8, color=INK))
            ax.text(xl + 0.015 * tside, z0 + tpos * (z1 - z0), text, ha="left" if tside > 0 else "right", va="center", fontsize=10.5, bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.0))

    def yaw_arrow(p, n, rx=0.055, rz=0.016):
        """Red rotation arrow about a vertical axis (seen edge-on: an ellipse), number label."""
        t = np.linspace(np.radians(200), np.radians(-130), 60)
        x, z = p[0] + rx * np.cos(t), p[1] + rz * np.sin(t)
        ax.plot(x[:-3], z[:-3], color=RED, lw=4.5, solid_capstyle="round")
        ax.add_patch(FancyArrowPatch((x[-4], z[-4]), (x[-1], z[-1]), arrowstyle="-|>", mutation_scale=22, color=RED, lw=0))
        ax.plot([p[0], p[0]], [p[1] - 0.05, p[1] + 0.05], color=RED, lw=1.0, ls=(0, (6, 3)))
        ax.text(p[0] + rx + 0.012, p[1] + 0.02, str(n), color=INK, fontsize=15, fontweight="bold")

    def pitch_arrow(p, n, rr=0.045):
        t = np.linspace(np.radians(110), np.radians(-200), 70)
        x, z = p[0] + rr * np.cos(t), p[1] + rr * np.sin(t)
        ax.plot(x[:-3], z[:-3], color=RED, lw=4.5, solid_capstyle="round")
        ax.add_patch(FancyArrowPatch((x[-4], z[-4]), (x[-1], z[-1]), arrowstyle="-|>", mutation_scale=22, color=RED, lw=0))
        ax.plot(p[0], p[1], "o", color=RED, ms=4)
        ax.text(p[0] - 0.012, p[1] + rr + 0.012, str(n), color=INK, fontsize=15, fontweight="bold", ha="right")

    (aL, _), (aS, _), (aE, _), (aW, _) = (J[j] for j in ARM)
    q1 = q[0]; lr = lift_range(m)
    # 1: lift (prismatic) - red double arrow beside the column
    xa = aL[0] - 0.075
    ax.add_patch(FancyArrowPatch((xa, aL[2] - 0.11), (xa, aL[2] + 0.11), arrowstyle="<|-|>", mutation_scale=24, lw=4.5, color=RED))
    ax.text(xa + 0.02, aL[2] + 0.10, "1", fontsize=15, fontweight="bold", ha="left")
    ax.text(xa - 0.02, aL[2], r"$d$", fontsize=13, ha="right", va="center", color=RED)
    yaw_arrow((aS[0], aS[2] + 0.075), 2); ax.text(aS[0] - 0.07, aS[2] + 0.075, r"$\theta_2$", color=RED, fontsize=13, ha="right", va="center")
    yaw_arrow((aE[0], aE[2] + 0.06), 3); ax.text(aE[0] - 0.07, aE[2] + 0.06, r"$\theta_3$", color=RED, fontsize=13, ha="right", va="center")
    pitch_arrow((aW[0], aW[2]), 4); ax.text(aW[0] + 0.05, aW[2] - 0.05, r"$\theta_4$", color=RED, fontsize=13, ha="left", va="top")

    # frames: base {0} at base_footprint (black, as the example), tool {T} at the TCP (blue)
    L = 0.12; bl = d.xpos[m.body("base_link").id]
    ax.add_patch(FancyArrowPatch((bl[0], bl[2]), (bl[0], bl[2] + L), arrowstyle="-|>", mutation_scale=16, lw=2.4, color=INK))
    ax.add_patch(FancyArrowPatch((bl[0], bl[2]), (bl[0] + L, bl[2]), arrowstyle="-|>", mutation_scale=16, lw=2.4, color=INK))
    ax.text(bl[0] - 0.012, bl[2] + L, r"$\mathbf{Z_B}$", ha="right", va="top", fontsize=14, bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.5))
    ax.text(bl[0] + L + 0.01, bl[2], r"$\mathbf{X_B}$", va="center", fontsize=14, bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.5))
    p, R = tcp; zt, xt = R[:, 2], R[:, 0]
    for v, lab in ((zt, r"$\mathbf{Z_T}$"), (xt, r"$\mathbf{X_T}$")):
        e = (p[0] + 0.10 * v[0], p[2] + 0.10 * v[2])
        ax.add_patch(FancyArrowPatch((p[0], p[2]), e, arrowstyle="-|>", mutation_scale=16, lw=2.4, color=BLUE))
        ax.text(e[0] + 0.012 * np.sign(v[0] + 1e-9) * (abs(v[0]) > 0.5), e[1] - 0.012 * (abs(v[2]) > 0.5), lab, color=BLUE, fontsize=14,
                ha="left" if abs(v[0]) > 0.5 else "center", va="center" if abs(v[0]) > 0.5 else "top")
    ax.text(p[0] + 0.012, p[2] - 0.02, "TCP", fontsize=10, color=BLUE, va="top")

    # dimensions (projected on the side plane; values from the model)
    top = max(aS[2], aE[2]) + 0.17
    dim((aL[0], aL[2]), (aS[0], aS[2]), top + 0.06 - aL[2], mm(aS[0] - aL[0]), tside=1)
    dim((aS[0], aS[2]), (aE[0], aE[2]), top - aS[2], mm(aE[0] - aS[0]))
    dim((aE[0], aE[2]), (aW[0], aW[2]), top - aE[2], mm(aW[0] - aE[0]))
    dim((aW[0], aW[2]), (p[0], p[2]), top - aW[2], mm(p[0] - aW[0]))
    dim((aE[0], aE[2]), (aW[0], aW[2]), (aW[0] - 0.045) - aE[0], "", horiz=False, tside=-1)
    ax.plot([aW[0] - 0.045, aW[0] - 0.075], [aW[2] - 0.004, aW[2] - 0.055], lw=0.6, color=INK)
    ax.text(aW[0] - 0.078, aW[2] - 0.058, mm(aE[2] - aW[2]), ha="right", va="top", fontsize=10.5, bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.0))
    # heights: ground -> shoulder axis at d1 = 0, and the lift stroke
    zS0 = aS[2] - q1; xg = rx0 - 0.17
    dim((fp[0], fp[2]), (aS[0], zS0), xg - fp[0], mm(zS0 - fp[2]) + "\n" + r"($d=0$)", horiz=False, tside=-1)
    xs = aL[0] - 0.16
    ax.add_patch(FancyArrowPatch((xs, zS0 + lr[0]), (xs, zS0 + lr[1]), arrowstyle="<|-|>", mutation_scale=9, lw=0.8, color=INK))
    for zz in (zS0 + lr[0], zS0 + lr[1]): ax.plot([xs - 0.02, aS[0]], [zz, zz], lw=0.6, color=INK, ls=(0, (4, 3)))
    ax.text(xs - 0.015, zS0 + lr[1] - 0.03, r"$d$" + f" = {1e3 * lr[0]:.0f}–{1e3 * lr[1]:.0f} mm", ha="right", va="top", fontsize=10.5)
    # wheelbase and wheel radius
    rr_, fr_ = wh["rear_right_wheel_link"], wh["front_right_wheel_link"]; rw = rr_[2] - fp[2]
    dim((rr_[0], rr_[2]), (fr_[0], fr_[2]), (fp[2] - 0.07) - rr_[2], mm(fr_[0] - rr_[0]) + " (wheelbase)", tside=-1)
    ang = math.radians(-35); tip = (fr_[0] + rw * math.cos(ang), fr_[2] + rw * math.sin(ang))
    ax.plot([fr_[0], tip[0]], [fr_[2], tip[1]], lw=0.8, color=INK)
    ax.plot([tip[0], tip[0] + 0.07], [tip[1], tip[1] - 0.05], lw=0.6, color=INK)
    ax.text(tip[0] + 0.075, tip[1] - 0.05, "r = " + mm(rw), fontsize=10.5, va="center")
    for e in ("png", "pdf"): fig.savefig(os.path.join(OUT, f"robot_kinematics_photo.{e}"), dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


# ===================================================================================== (2) isometric schematic
def schematic(path):
    q = (0.22, math.radians(50), math.radians(-30), 0.0)
    m, d = model(path, q)
    J, tcp, fp, wh = geo(m, d)
    az, el = math.radians(-50), math.radians(24)                     # view from front-right, above
    Rz = np.array([[math.cos(az), -math.sin(az), 0], [math.sin(az), math.cos(az), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, math.cos(el), -math.sin(el)], [0, math.sin(el), math.cos(el)]])
    V = Rx @ Rz                                                       # world -> view; screen = (x_v, z_v)
    P = lambda p: (V @ np.asarray(p, float))[[0, 2]]
    depth = lambda p: (V @ np.asarray(p, float))[1]
    fig, ax = plt.subplots(figsize=(10.5, 9.5)); ax.set_aspect("equal"); ax.axis("off")

    def line(a, b, **k): A, B = P(a), P(b); ax.plot([A[0], B[0]], [A[1], B[1]], **k)

    def basis(n):
        n = n / np.linalg.norm(n); t = np.cross(n, [0, 0, 1] if abs(n[2]) < 0.9 else [1, 0, 0]); t /= np.linalg.norm(t)
        return n, t, np.cross(n, t)

    def cylinder(c, n, r, h, z=3):
        n, u, v = basis(n); th = np.linspace(0, 2 * np.pi, 72)
        ends = [np.array([c + s * h * n + r * (math.cos(a) * u + math.sin(a) * v) for a in th]) for s in (-1, 1)]
        pts = np.array([P(p) for e in ends for p in e])
        from scipy.spatial import ConvexHull
        hull = pts[ConvexHull(pts).vertices]
        ax.add_patch(Polygon(hull, closed=True, fc="white", ec=INK, lw=1.3, zorder=z))
        near = max((0, 1), key=lambda i: -depth(c + (2 * i - 1) * h * n))  # end facing the viewer
        e = np.array([P(p) for p in ends[near]]); ax.plot(e[:, 0], e[:, 1], color=INK, lw=1.3, zorder=z + 0.1)
        far = np.array([P(p) for p in ends[1 - near]]); ax.plot(far[:, 0], far[:, 1], color=INK, lw=0.6, ls=(0, (3, 2)), zorder=z + 0.05)

    def box(c, hx, hy, hz, z=2, fc="white", lw=1.3):
        cs = np.array([[sx, sy, sz] for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)]) * [hx, hy, hz] + c
        from scipy.spatial import ConvexHull
        pts = np.array([P(p) for p in cs]); hull = pts[ConvexHull(pts).vertices]
        ax.add_patch(Polygon(hull, closed=True, fc=fc, ec=INK, lw=lw, zorder=z))
        for i in range(8):
            for k in range(i + 1, 8):
                if np.sum(np.abs(cs[i] - cs[k]) > 1e-9) == 1: line(cs[i], cs[k], color=INK, lw=0.7, zorder=z + 0.1)

    def frame(o, R, name, L=0.07, z=8, labels=("x", "y", "z"), axes=(0, 1, 2)):
        for k in axes:
            A, B = P(o), P(o + L * R[:, k])
            ax.add_patch(FancyArrowPatch(tuple(A), tuple(B), arrowstyle="-|>", mutation_scale=11, lw=1.3, color=BLUE, zorder=z))
            ax.text(*(B + 0.02 * (B - A) / (np.linalg.norm(B - A) + 1e-9)), f"${labels[k]}_{{{name}}}$", color=BLUE, fontsize=10,
                    ha="center", va="center", zorder=z)

    def rot_arrow(c, n, r, label, z=9, start=200, sweep=-290, top=False):
        n, u, v = basis(n); th = np.radians(np.linspace(start, start + sweep, 80))
        pts = np.array([P(c + r * (math.cos(a) * u + math.sin(a) * v)) for a in th])
        ax.plot(pts[:-4, 0], pts[:-4, 1], color=ORANGE, lw=4, solid_capstyle="round", zorder=z)
        ax.add_patch(FancyArrowPatch(tuple(pts[-5]), tuple(pts[-1]), arrowstyle="-|>", mutation_scale=20, color=ORANGE, lw=0, zorder=z))
        e = pts[np.argmax(pts[:, 1])] + (0.0, 0.035) if top else pts[0] + (-0.025, 0.01)
        ax.text(e[0], e[1], label, color=ORANGE, fontsize=14, ha="center" if top else "right", va="center", zorder=z,
                            fontweight="bold", bbox=dict(fc="white", ec="none", alpha=0.8, pad=0.5))

    def dh_frames():
        """Modified-DH frames {0}..{4} at the current pose (construction of scripts/dh_parameters.py)."""
        lines = [J[j] for j in ARM]; zs = [n / np.linalg.norm(n) for _, n in lines]
        hu = lambda v: (lambda w: w / np.linalg.norm(w))(np.array([v[0], v[1], 0.0]))
        (p3, u), (p4, v) = lines[2], lines[3]; w0 = p3 - p4; b = u @ v; dd, ee = u @ w0, v @ w0; den = 1 - b * b
        f3 = p3 + ((b * ee - dd) / den) * u; f4 = p4 + ((ee - b * dd) / den) * v; hs = f3[2]
        O = [np.array([lines[i][0][0], lines[i][0][1], hs]) for i in range(2)] + [f3, f4]
        X = [hu(lines[1][0] - lines[0][0]), hu(lines[2][0] - lines[1][0]), (f4 - f3) / np.linalg.norm(f4 - f3)]
        c4, s4 = math.cos(q[3]), math.sin(q[3]); x4 = c4 * X[2] + s4 * np.cross(zs[3], X[2])      # x_4 = Rot(z_4, theta_4) x_3
        X.append(x4)
        Fr = [(O[i], np.column_stack([X[i], np.cross(zs[i], X[i]), zs[i]])) for i in range(4)]
        bl = d.xpos[m.body("base_link").id]
        return [(np.array([lines[0][0][0], lines[0][0][1], bl[2]]), Fr[0][1])] + Fr

    def dh_frame(o, zax, nxt):
        """z = joint axis, x = direction to the next joint (normal part), y = z x x."""
        zax = zax / np.linalg.norm(zax); x = nxt - o; x = x - x.dot(zax) * zax
        x = x / np.linalg.norm(x) if np.linalg.norm(x) > 1e-6 else basis(zax)[1]
        return np.column_stack([x, np.cross(zax, x), zax])

    (aL, nL), (aS, nS), (aE, nE), (aW, nW) = (J[j] for j in ARM); p, Rt = tcp
    lr = lift_range(m); g = fp.copy(); g[2] = 0.0
    # mobile base (chassis box + wheels) and frame {0}
    wpos = np.array(list(wh.values())); rw = wpos[0, 2]; cx = wpos[:, 0].mean()
    hx, hy = (wpos[:, 0].max() - wpos[:, 0].min()) / 2 + 0.06, (wpos[:, 1].max() - wpos[:, 1].min()) / 2 - 0.035
    pc, ps = platform(m, d); zp = pc[2] + ps[2]                      # platform box of the URDF collision model
    box(np.array([pc[0], pc[1], zp - 0.025]), ps[0], ps[1], 0.025, z=1)
    for w in wpos: cylinder(w, np.array([0, 1, 0]), rw, 0.022, z=0.5 if w[1] > 0 else 2.5)
    DH = dh_frames()
    # lift rail (dashed axis) + carriage (prismatic joint 1)
    rail0 = np.array([aL[0], aL[1], zp]); rail1 = aL + (lr[1] - q[0] + 0.10) * nL
    line(rail0, rail1, color=INK, lw=2.2, zorder=3)
    box(aL + 0.02 * nL, 0.035, 0.035, 0.05, z=4)
    a0 = aL + np.array([-0.07, 0, -0.09]); a1 = aL + np.array([-0.07, 0, 0.09])
    ax.add_patch(FancyArrowPatch(tuple(P(a0)), tuple(P(a1)), arrowstyle="<|-|>", mutation_scale=20, lw=4, color=ORANGE, zorder=9))
    t = P(aL + np.array([-0.07, 0, 0.0])); ax.text(t[0] - 0.02, t[1], r"$d$", color=ORANGE, fontsize=14, ha="right", va="center", fontweight="bold")
    frame(*DH[0], "0", L=0.10, axes=(0, 2)); frame(*DH[1], "1", L=0.06, axes=(0, 2))
    # links (projected straight lines, with the vertical offsets as bends)
    kw = dict(color=INK, lw=2.6, zorder=3.5)
    line(aL + 0.02 * nL, aS, **kw); line(aS, aE + (aS[2] - aE[2]) * np.array([0, 0, 1]), **kw)
    line(aE + (aS[2] - aE[2]) * np.array([0, 0, 1]), aE, **kw)
    bend = aW + (aE[2] - aW[2]) * np.array([0, 0, 1])
    line(aE, bend, **kw); line(bend, aW, **kw)
    cylinder(aS + 0.0 * nS, nS, 0.035, 0.045, z=5); cylinder(aE, nE, 0.032, 0.04, z=5); cylinder(aW, nW, 0.03, 0.045, z=6)
    rot_arrow(aS - 0.005 * nS, nS, 0.062, r"$\theta_2$"); rot_arrow(aE - 0.005 * nE, nE, 0.058, r"$\theta_3$")
    rot_arrow(aW - 0.005 * nW, -nW, 0.052, r"$\theta_4$", start=60, sweep=-290, top=True)
    frame(*DH[2], "2", L=0.06, axes=(0, 2)); frame(*DH[3], "3", L=0.06, axes=(0, 2)); frame(*DH[4], "4", L=0.06, axes=(0, 2))
    for o, _ in DH[1:4]:                                              # DH origins sit on the axes at the pitch-axis height
        ax.plot(*P(o), "o", color=BLUE, ms=3.5, zorder=8)
    # tool (shear) and frame {T}
    zt, xt = Rt[:, 2], Rt[:, 0]
    back = p - 0.06 * zt; line(aW, back, **kw)
    for s in (-1, 1):
        j0 = back + s * 0.025 * xt; line(back, j0, color=INK, lw=2.6, zorder=6); line(j0, j0 + 0.06 * zt, color=INK, lw=2.6, zorder=6)
    frame(p + 0.005 * zt, Rt, "T", L=0.075)
    # dimension labels along the links (true 3D lengths from the model)
    def lab(a, b, text, side=1, dist=0.05):
        A, B = P(a), P(b); t = (B - A) / (np.linalg.norm(B - A) + 1e-9); nrm = side * np.array([-t[1], t[0]])
        c = (A + B) / 2 + dist * nrm; ax.text(c[0], c[1], text, fontsize=10.5, ha="center", va="center", color=INK,
                                             bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.2), zorder=10)
    h = lambda a, b: np.linalg.norm((b - a)[:2])
    for k in (1, 2, 3):                                               # DH link lengths along the common normals
        o, o2 = DH[k][0], DH[k + 1][0]; A_, B_ = P(o), P(o2)
        ax.plot([A_[0], B_[0]], [A_[1], B_[1]], color=BLUE, lw=1.0, ls=(0, (4, 3)), zorder=7)
        off, ha = {1: ((-0.085, -0.035), "right"), 2: ((0.0, -0.05), "center"), 3: ((0.0, -0.075), "center")}[k]
        c = (A_ + B_) / 2 + np.array(off)                             # screen offsets chosen for clearance
        ax.text(c[0], c[1], f"$a_{k}$ = {1e3 * np.linalg.norm(o2 - o):.1f} mm", fontsize=10.5, ha=ha, va="center",
                color=INK, bbox=dict(fc="white", ec="none", alpha=0.85, pad=1.2), zorder=10)
    zS0 = aS[2] - q[0]
    t = P(aL + np.array([-0.07, 0, -0.10])); ax.text(t[0] - 0.02, t[1] - 0.01,
        f"$d$ = {1e3 * lr[0]:.0f}–{1e3 * lr[1]:.0f} mm\nshoulder axis {1e3 * zS0:.0f} mm\nabove ground at $d=0$",
        fontsize=10, ha="right", va="top", color=INK, zorder=10)
    ax.autoscale_view(); x0, x1 = ax.get_xlim(); y0, y1 = ax.get_ylim(); ax.set_xlim(x0 - 0.05, x1 + 0.05); ax.set_ylim(y0 - 0.05, y1 + 0.05)
    for e in ("png", "pdf"): fig.savefig(os.path.join(OUT, f"robot_kinematic_diagram.{e}"), dpi=200, bbox_inches="tight", pad_inches=0.05)
    plt.close(fig)


if __name__ == "__main__":
    photo(sys.argv[1]); schematic(sys.argv[1]); print("written to", OUT)
