#!/usr/bin/env python3
"""Modified (Craig) Denavit-Hartenberg parameters of the arm, derived from the URDF joint axes (no hand-typed numbers).

Frames {i} (i = 1..4): z_i along joint i's axis (URDF axis sign), x_i along the common normal from z_i to z_{i+1},
origin where that normal meets z_i; x_4 = x_3 at theta_4 = 0. The first three axes are vertical, so the origins of
{1}..{3} are placed at the height of the pitch axis (d_2 = d_3 = 0); the lift variable carries all the height.
{0}: on the lift axis at the base_link plane, x_0 = x_1 (theta_1 = 0). Constant base and tool transforms close the
chain: T_BT(q) = T_B0 * prod_i  Rx(alpha_{i-1}) Tx(a_{i-1}) Rz(theta_i) Tz(d_i) * T_4T.
Check: against the URDF chain (arm_kinematics.T_urdf) over random joint vectors.

  python3 docs/thesis_sections/scripts/dh_parameters.py   (ROS sourced: xacro)
  -> tables/tab_dh.tex, tables/dh_macros.tex"""
import math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import arm_kinematics as K                                        # URDF chain and joint origins (same source as 3.2)

H, Rz, I3 = K.H, K.Rz, np.eye(3)
# joint frames at q = 0 in {B} (base_link) and their axis lines (point, unit direction)
T1 = H(I3, K.p_lift); T2 = T1 @ H(I3, K.p_sh); T3 = T2 @ H(I3, K.p_el); T4 = T3 @ H(K.R_w, K.p_w)
lines = [(T[:3, 3], T[:3, :3] @ ax) for T, ax in ((T1, [0, 0, 1]), (T2, [0, 0, 1]), (T3, [0, 0, 1]), (T4, [0, 1, 0]))]
z = [l[1] / np.linalg.norm(l[1]) for l in lines]
assert all(abs(abs(zi[2]) - 1) < 1e-12 for zi in z[:3]), "expected vertical lift, shoulder and elbow axes"
PITCH_TILT = math.asin(abs(z[3][2]))                                           # CAD wrist roll: pitch axis tilt


def horiz_unit(v):
    v = np.array([v[0], v[1], 0.0]); return v / np.linalg.norm(v)


# common normal between the (vertical) elbow axis, line 3, and the pitch axis, line 4 (general skew lines)
p3, p4, u, v = lines[2][0], lines[3][0], z[2], z[3]
w0 = p3 - p4; b = u @ v; dd, ee = u @ w0, v @ w0; den = 1 - b * b
foot3 = p3 + ((b * ee - dd) / den) * u; foot4 = p4 + ((ee - b * dd) / den) * v
h_star = foot3[2]                                                              # height of the common normal (q = 0)
O = [np.array([lines[i][0][0], lines[i][0][1], h_star]) for i in range(2)] + [foot3, foot4]
X = [horiz_unit(lines[1][0] - lines[0][0]), horiz_unit(lines[2][0] - lines[1][0])]
x3 = foot4 - foot3; X.append(x3 / np.linalg.norm(x3))
X.append(X[2].copy())                                                          # x_4 = x_3 at theta_4 = 0
assert abs(np.dot(X[2], z[3])) < 1e-12
F = [H(np.column_stack([X[i], np.cross(z[i], X[i]), z[i]]), O[i]) for i in range(4)]
o0 = np.array([lines[0][0][0], lines[0][0][1], 0.0])
F0 = H(F[0][:3, :3], o0)                                                       # {0}: x_0 = x_1, on the lift axis
frames = [F0] + F


def Rx(a): c, s_ = math.cos(a), math.sin(a); return np.array([[1, 0, 0], [0, c, -s_], [0, s_, c]])


def A(alpha, a, theta, d):
    return H(Rx(alpha), [0, 0, 0]) @ H(I3, [a, 0, 0]) @ H(Rz(theta), [0, 0, 0]) @ H(I3, [0, 0, d])


dh = []
for i in range(1, 5):
    Fa, Fb = frames[i - 1], frames[i]; xa, za = Fa[:3, 0], Fa[:3, 2]; xb, zb = Fb[:3, 0], Fb[:3, 2]
    alpha = math.atan2(np.dot(np.cross(za, zb), xa), np.dot(za, zb))
    dp = Fb[:3, 3] - Fa[:3, 3]; a = np.dot(dp, xa); d = np.dot(dp, zb)
    theta = math.atan2(np.dot(np.cross(xa, xb), zb), np.dot(xa, xb))
    assert np.allclose(np.linalg.inv(Fa) @ Fb, A(alpha, a, theta, d), atol=1e-12), f"DH row {i} does not rebuild the frame"
    dh.append(dict(alpha=alpha, a=a, theta0=theta, d0=d))
T_B0 = F0; T_4T = np.linalg.inv(F[3]) @ K.T_urdf([0, 0, 0, 0])


def T_dh(q):
    d, q1, q2, q4 = q; var = [("d", d), ("t", q1), ("t", q2), ("t", q4)]; T = T_B0.copy()
    for r, (kind, v) in zip(dh, var):
        T = T @ A(r["alpha"], r["a"], r["theta0"] + (v if kind == "t" else 0), r["d0"] + (v if kind == "d" else 0))
    return T @ T_4T


rng = np.random.default_rng(1); err = 0.0
for _ in range(K.KIN_SAMPLES if hasattr(K, "KIN_SAMPLES") else 2000):
    q = [rng.uniform(lo, hi) for lo, hi in zip(K.LO, K.HI)]
    err = max(err, float(np.abs(T_dh(q) - K.T_urdf(q)).max()))
assert err < 1e-9, err

deg = lambda r: math.degrees(r); mm = lambda m: 1e3 * m
fmt = lambda v, n=1: "0" if abs(v) < 0.5 * 10 ** -n else f"{v:.{n}f}"
sci = lambda v: (lambda m, e: f"{m}\\times10^{{{int(e)}}}")(*f"{v:.1e}".split("e"))
tex_ang = lambda var, off: (var if abs(off) < 1e-9 else f"{var} {'+' if off > 0 else '-'} {fmt(abs(deg(off)), 2)}^\\circ")
rows = [
    ("1", fmt(deg(dh[0]["alpha"]), 0), fmt(mm(dh[0]["a"])), f"$d+{fmt(mm(dh[0]['d0']))}$", f"${fmt(deg(dh[0]['theta0']), 0)}^\\circ$ (fixed)"),
    ("2", fmt(deg(dh[1]["alpha"]), 0), fmt(mm(dh[1]["a"])), fmt(mm(dh[1]["d0"])), f"${tex_ang('q_1', dh[1]['theta0'])}$"),
    ("3", fmt(deg(dh[2]["alpha"]), 0), fmt(mm(dh[2]["a"])), fmt(mm(dh[2]["d0"])), f"${tex_ang('q_2', dh[2]['theta0'])}$"),
    ("4", fmt(deg(dh[3]["alpha"]), 0), fmt(mm(dh[3]["a"])), fmt(mm(dh[3]["d0"])), f"${tex_ang('q_4', dh[3]['theta0'])}$"),
]
TAB = K.TAB
with open(os.path.join(TAB, "tab_dh.tex"), "w") as f:
    f.write("% GENERATED by scripts/dh_parameters.py from the URDF; do not edit.\n\\begin{tabular}{ccrrl}\n\\toprule\n"
            "$i$ & $\\alpha_{i-1}$ [$^\\circ$] & $a_{i-1}$ [mm] & $d_i$ [mm] & $\\theta_i$\\\\\n\\midrule\n")
    for r in rows: f.write(" & ".join(c if c.startswith("$") else f"${c}$" for c in r) + "\\\\\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
pT, RT = T_4T[:3, 3], T_4T[:3, :3]; pB = T_B0[:3, 3]; phi0 = math.atan2(T_B0[1, 0], T_B0[0, 0])
mac = {"DhTilt": sci(PITCH_TILT), "DhBx": fmt(mm(pB[0])), "DhBy": fmt(mm(pB[1])), "DhBphi": fmt(deg(phi0), 2), "DhHstar": fmt(mm(dh[0]["d0"])),
       "DhTx": fmt(mm(pT[0])), "DhTy": fmt(mm(pT[1])), "DhTz": fmt(mm(pT[2])), "DhErr": sci(err),
       "DhTfour": " \\\\ ".join(" & ".join([str(int(round(v))) if abs(v - round(v)) < 1e-4 else f"{v:.4f}" for v in RT[r]] + [fmt(mm(pT[r]))]).replace("-0 ", "0 ")
                            for r in range(3)) + " \\\\ 0 & 0 & 0 & 1",
       "DhRT": " \\\\ ".join(" & ".join(str(int(round(v))) if abs(v - round(v)) < 1e-4 else f"{v:.4f}" for v in row) for row in RT) .replace("-0 ", "0 ")}
with open(os.path.join(TAB, "dh_macros.tex"), "w") as f:
    f.write("% GENERATED by scripts/dh_parameters.py; do not edit.\n")
    for k, v in mac.items(): f.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")
for r in rows: print(r)
print(mac); print("max |T_DH - T_URDF| =", err)
