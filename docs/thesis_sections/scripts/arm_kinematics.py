#!/usr/bin/env python3
"""Kinematic parameters of the 4-DOF arm for thesis Section 3.2, computed from the URDF (no hand-typed numbers).

Reads the expanded URDF (xacro), derives the product-of-exponentials (PoE) screw axes and the closed-form constants used
by the analytic IK plugin (greenhouse_arm_ik_plugin/src/analytic_arm_ik.cpp), verifies
  (1) closed-form FK == URDF chain composition, (2) PoE FK == URDF chain, (3) IK(FK(q)) == q, (4) det J = a b sin(phi),
and writes tables/kin_macros.tex, tables/tab_arm_joints.tex, tables/tab_poe.tex and kin_check.json.

    source /opt/ros/humble/setup.bash && source ros2_ws/install/setup.bash && python3 docs/thesis_sections/scripts/arm_kinematics.py
"""
import json
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
from scipy.linalg import expm

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
REPO = os.path.dirname(os.path.dirname(ROOT))
XACRO = os.path.join(REPO, "ros2_ws/src/greenhouse_robot_description/urdf/greenhouse_robot.urdf.xacro")
TAB = os.path.join(ROOT, "tables")


def urdf():
    x = subprocess.run(["xacro", XACRO, "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout
    return ET.fromstring(x)


def vec(s):
    return np.array([float(v) for v in (s or "0 0 0").split()])


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def Rz(t):
    return rpy_to_R(0, 0, t)


def Ry(t):
    return rpy_to_R(0, t, 0)


def H(R, p):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p
    return T


def skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def se3(S):
    M = np.zeros((4, 4)); M[:3, :3] = skew(S[:3]); M[:3, 3] = S[3:]
    return M


r = urdf()
J = {j.get("name"): j for j in r.findall("joint")}
NAMES = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]


def origin(name):
    o = J[name].find("origin")
    return vec(o.get("xyz")), vec(o.get("rpy"))


def limits(name):
    l = J[name].find("limit")
    return float(l.get("lower")), float(l.get("upper")), float(l.get("effort")), float(l.get("velocity"))


p_lift, _ = origin("lift_joint")
p_sh, _ = origin("shoulder_joint")
p_el, _ = origin("elbow_joint")
p_w, rpy_w = origin("wrist_pitch_joint")
p_t, rpy_t = origin("tcp_joint")
p_cam, _ = origin("camera_joint")
z_fp, _ = origin("base_footprint_joint")
R_w = rpy_to_R(*rpy_w)
R_t = rpy_to_R(*rpy_t)
gamma = rpy_w[2]
Z_GROUND = z_fp[2]                     # base_link height above ground


def T_urdf(q):
    """Chain composition exactly as the URDF / robot_state_publisher: base_link -> tcp."""
    d, q1, q2, q4 = q
    T = H(np.eye(3), p_lift) @ H(np.eye(3), [0, 0, d])
    T = T @ H(np.eye(3), p_sh) @ H(Rz(q1), [0, 0, 0])
    T = T @ H(np.eye(3), p_el) @ H(Rz(q2), [0, 0, 0])
    T = T @ H(R_w, p_w) @ H(Ry(q4), [0, 0, 0])
    return T @ H(R_t, p_t)


# ---------------------------------------------------------------- closed-form constants (as analytic_arm_ik.cpp)
s_xy = (p_lift + p_sh)[:2]
z0 = p_lift[2] + p_sh[2] + p_el[2]
a = math.hypot(p_el[0], p_el[1])
alpha = math.atan2(p_el[1], p_el[0])


def v_of(theta):
    return p_w + R_w @ Ry(theta) @ p_t


def b_beta_h(theta):
    v = v_of(theta)
    return math.hypot(v[0], v[1]), math.atan2(v[1], v[0]), v[2]


def fk_closed(q):
    d, q1, q2, q4 = q
    b, beta, h = b_beta_h(q4)
    x = s_xy[0] + a * math.cos(q1 + alpha) + b * math.cos(q1 + q2 + beta)
    y = s_xy[1] + a * math.sin(q1 + alpha) + b * math.sin(q1 + q2 + beta)
    return np.array([x, y, z0 + d + h]), q4, q1 + q2 + gamma


LO = [limits(n)[0] for n in NAMES]; HI = [limits(n)[1] for n in NAMES]


def wrap(x):
    return math.remainder(x, 2 * math.pi)


def ik(p, theta):
    b, beta, h = b_beta_h(theta)
    d = p[2] - z0 - h
    rx, ry = p[0] - s_xy[0], p[1] - s_xy[1]
    c = (rx * rx + ry * ry - a * a - b * b) / (2 * a * b)
    if abs(c) > 1: return []
    out = []
    for br in (1, -1):
        phi = br * math.acos(max(-1, min(1, c)))
        q1 = math.atan2(ry, rx) - math.atan2(b * math.sin(phi), a + b * math.cos(phi)) - alpha
        q2 = phi - beta + alpha
        q = [d, wrap(q1), wrap(q2), theta]
        if all(LO[k] - 1e-9 <= q[k] <= HI[k] + 1e-9 for k in range(4)): out.append(q)
    return out


# ---------------------------------------------------------------- PoE (space frame = base_link, Lynch & Park Ch. 4)
q_s = p_lift + p_sh                     # point on the shoulder axis at q = 0
q_e = q_s + p_el                        # point on the elbow axis
q_wr = q_e + p_w                        # point on the wrist pitch axis
w4 = R_w @ np.array([0, 1, 0])
S = [np.r_[0, 0, 0, 0, 0, 1.0],
     np.r_[0, 0, 1.0, -np.cross([0, 0, 1.0], q_s)],
     np.r_[0, 0, 1.0, -np.cross([0, 0, 1.0], q_e)],
     np.r_[w4, -np.cross(w4, q_wr)]]
M = T_urdf([0, 0, 0, 0])


def T_poe(q):
    T = np.eye(4)
    for Si, qi in zip(S, q): T = T @ expm(se3(Si) * qi)
    return T @ M


# ---------------------------------------------------------------- Jacobian of the task (x, y, z, theta) wrt (d, q1, q2, q4)
def jac(q, eps=1e-7):
    def f(qq):
        p, th, _ = fk_closed(qq); return np.r_[p, th]
    Jn = np.zeros((4, 4))
    for k in range(4):
        dq = np.zeros(4); dq[k] = eps
        Jn[:, k] = (f(np.array(q) + dq) - f(np.array(q) - dq)) / (2 * eps)
    return Jn


# ---------------------------------------------------------------- verification
rng = np.random.default_rng(1)
err_fk = err_poe = err_ik = err_det = err_th = err_psi = 0.0
N = 2000
for _ in range(N):
    q = np.array([rng.uniform(LO[k], HI[k]) for k in range(4)])
    T = T_urdf(q)
    p, th, psi = fk_closed(q)
    err_fk = max(err_fk, np.linalg.norm(T[:3, 3] - p))
    az = T[:3, 2]                                        # TCP z-axis = approach (blade direction)
    err_th = max(err_th, abs(math.atan2(-az[2], math.hypot(az[0], az[1])) - th))
    if abs(th) < 1.4:                                   # heading undefined as the approach turns vertical
        err_psi = max(err_psi, abs(wrap(math.atan2(az[1], az[0]) - psi)))
    err_poe = max(err_poe, np.abs(T_poe(q) - T).max())
    sols = ik(T[:3, 3], th)
    err_ik = max(err_ik, min(np.abs(np.array(s) - q).max() for s in sols) if sols else 1.0)
    b, beta, _ = b_beta_h(q[3])
    phi = q[2] + beta - alpha
    err_det = max(err_det, abs(np.linalg.det(jac(q)) - a * b * math.sin(phi)))

b0, beta0, h0 = b_beta_h(0.0)
hp, hm = b_beta_h(math.pi / 4)[2], b_beta_h(-math.pi / 4)[2]
lift_hi = HI[0]
phi_lim = [HI[2] + beta0 - alpha, LO[2] + beta0 - alpha]            # elbow angle phi at the elbow joint limits
reach_min_lim = min(math.sqrt(a * a + b0 * b0 + 2 * a * b0 * math.cos(p)) for p in phi_lim)
res = dict(reach_min_limits=reach_min_lim, sin_phi_home=math.sin(beta0 - alpha), 
    a=a, alpha=alpha, b0=b0, beta0=beta0, h0=h0, gamma=gamma, s_xy=s_xy.tolist(), z0=z0, z_ground=Z_GROUND,
    reach_max=a + b0, reach_min=abs(a - b0), reach_best=math.hypot(a, b0), q2_stretched=-beta0 + alpha,
    tcp_ground_min=Z_GROUND + z0 + h0, tcp_ground_max=Z_GROUND + z0 + lift_hi + h0,
    tcp_ground_min_45=Z_GROUND + z0 + min(hp, hm), tcp_ground_max_45=Z_GROUND + z0 + lift_hi + max(hp, hm),
    wrist_to_tcp=float(np.linalg.norm(p_t)), q_s=q_s.tolist(), q_e=q_e.tolist(), q_wr=q_wr.tolist(), w4=w4.tolist(),
    M=M.tolist(), S=[s.tolist() for s in S], p_t=p_t.tolist(), p_w=p_w.tolist(), p_el=p_el.tolist(), p_cam=p_cam.tolist(),
    limits={n: limits(n) for n in NAMES},
    check=dict(samples=N, fk_closed_vs_urdf_m=err_fk, pitch_rad=err_th, heading_rad=err_psi, poe_vs_urdf=err_poe,
               ik_roundtrip=err_ik, det_vs_ab_sinphi=err_det))
json.dump(res, open(os.path.join(HERE, "kin_check.json"), "w"), indent=2)
print(json.dumps(res["check"], indent=2))

# ---------------------------------------------------------------- LaTeX outputs
mm = lambda x: f"{1000 * x:.1f}"


def sci(x):                      # LaTeX math: 2.7\times10^{-16}
    m, e = f"{x:.1e}".split("e")
    return rf"{m}\times10^{{{int(e)}}}"


m3 = lambda x: f"{x:.3f}"
macros = {
    "KinA": mm(a), "KinBzero": mm(b0), "KinBetaZeroDeg": f"{math.degrees(beta0):.2f}",
    "KinGammaDeg": f"{math.degrees(gamma):.2f}", "KinGamma": f"{gamma:.4f}", "KinZzero": mm(z0), "KinHzero": mm(h0),
    "KinSx": mm(s_xy[0]), "KinSy": mm(s_xy[1]), "KinZground": mm(Z_GROUND),
    "KinReachMax": m3(a + b0), "KinReachMin": m3(abs(a - b0)), "KinReachBest": m3(math.hypot(a, b0)),
    "KinQtwoStretched": f"{-beta0 + alpha:.3f}", "KinReachMinLim": m3(reach_min_lim),
    "KinSinPhiHome": f"{abs(math.sin(beta0 - alpha)):.2f}",
    "KinTcpMin": m3(res["tcp_ground_min"]), "KinTcpMax": m3(res["tcp_ground_max"]),
    "KinTcpMinFortyFive": m3(res["tcp_ground_min_45"]), "KinTcpMaxFortyFive": m3(res["tcp_ground_max_45"]),
    "KinPtx": mm(p_t[0]), "KinPty": mm(p_t[1]), "KinPtz": mm(p_t[2]),
    "KinPwx": mm(p_w[0]), "KinPwz": mm(p_w[2]), "KinPelz": mm(p_el[2]),
    "KinLiftMax": m3(lift_hi),
    "KinErrFk": sci(err_fk), "KinErrPoe": sci(err_poe), "KinErrIk": sci(err_ik), "KinErrDet": sci(err_det),
    "KinSamples": str(N), "KinMx": mm(M[0][3]), "KinMy": mm(M[1][3]), "KinMz": mm(M[2][3]),
}
with open(os.path.join(TAB, "kin_macros.tex"), "w") as f:
    f.write("% GENERATED by scripts/arm_kinematics.py from the URDF; do not edit.\n")
    for k, v in macros.items():
        f.write(f"\\newcommand{{\\{k}}}{{{v}}}\n")

deg = math.degrees
rows = [
    ("1", r"lift (prismatic)", r"$d$", r"$+\hat{z}_B$", f"0 to {lift_hi:.2f} m", f"{limits('lift_joint')[3]:.2f} m/s"),
    ("2", r"shoulder (revolute)", r"$q_1$", r"$+\hat{z}_B$", rf"$\pm{deg(HI[1]):.0f}^\circ$", f"{limits('shoulder_joint')[3]:.1f} rad/s"),
    ("3", r"elbow (revolute)", r"$q_2$", r"$+\hat{z}_B$", rf"$\pm{deg(HI[2]):.0f}^\circ$", f"{limits('elbow_joint')[3]:.1f} rad/s"),
    ("4", r"wrist pitch (revolute)", r"$q_4$", r"$\hat{\omega}_4\perp\hat{z}_B$", rf"$\pm{deg(HI[3]):.0f}^\circ$", f"{limits('wrist_pitch_joint')[3]:.1f} rad/s"),
]
with open(os.path.join(TAB, "tab_arm_joints.tex"), "w") as f:
    f.write("% GENERATED by scripts/arm_kinematics.py from the URDF; do not edit.\n")
    f.write("\\begin{tabular}{llllll}\n\\toprule\n$i$ & Joint & Variable & Axis at $q=0$ & Range & Speed limit\\\\\n\\midrule\n")
    for rr in rows: f.write(" & ".join(rr) + r"\\" + "\n")
    f.write("\\bottomrule\n\\end{tabular}\n")


def fmt(x):
    return "0" if abs(x) < 5e-5 else f"${x:.4f}$"


with open(os.path.join(TAB, "tab_poe.tex"), "w") as f:
    f.write("% GENERATED by scripts/arm_kinematics.py from the URDF; do not edit.\n")
    f.write("\\begin{tabular}{lrrrrrr}\n\\toprule\n"
            "Axis & $\\omega_x$ & $\\omega_y$ & $\\omega_z$ & $v_x$ [m] & $v_y$ [m] & $v_z$ [m]\\\\\n\\midrule\n")
    for i, (Si, lab) in enumerate(zip(S, ["$\\mathcal{S}_1$ (lift)", "$\\mathcal{S}_2$ (shoulder)", "$\\mathcal{S}_3$ (elbow)",
                                          "$\\mathcal{S}_4$ (wrist pitch)"])):
        f.write(lab + " & " + " & ".join(fmt(x) for x in Si) + r"\\" + "\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
with open(os.path.join(TAB, "tab_arm_offsets.tex"), "w") as f:
    f.write("% GENERATED by scripts/arm_kinematics.py from the URDF; do not edit.\n")
    f.write("\\begin{tabular}{lllrrrl}\n\\toprule\n"
            "Joint / frame & Parent $\\rightarrow$ child & Symbol & $x$ [mm] & $y$ [mm] & $z$ [mm] & Rotation\\\\\n\\midrule\n")
    rows = [("lift", "base\\_link $\\rightarrow$ lift\\_link", r"$\mathbf{p}_1$", p_lift, "--"),
            ("shoulder", "lift\\_link $\\rightarrow$ arm\\_link1", r"$\mathbf{p}_2$", p_sh, "--"),
            ("elbow", "arm\\_link1 $\\rightarrow$ arm\\_link2", r"$\mathbf{p}_3$", p_el, "--"),
            ("wrist pitch", "arm\\_link2 $\\rightarrow$ wrist\\_link", r"$\mathbf{p}_w$", p_w,
             rf"$\Rot(\hat z,\gamma)$, $\gamma={math.degrees(gamma):.2f}^\circ$"),
            ("TCP", "wrist\\_link $\\rightarrow$ tcp", r"$\mathbf{p}_t$", p_t, r"$\Rot(\hat y,90^\circ)$"),
            ("camera", "wrist\\_link $\\rightarrow$ camera\\_link", r"$\mathbf{p}_c$", p_cam, "--")]
    for name, pc, sym, p, rot in rows:
        f.write(f"{name} & {pc} & {sym} & ${1000 * p[0]:.1f}$ & ${1000 * p[1]:.1f}$ & ${1000 * p[2]:.1f}$ & {rot}\\\\\n")
    f.write("\\bottomrule\n\\end{tabular}\n")
print("M =\n", np.round(M, 4))
