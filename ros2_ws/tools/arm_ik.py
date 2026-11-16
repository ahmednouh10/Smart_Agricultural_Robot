#!/usr/bin/env python3
"""Analytic inverse kinematics of the greenhouse arm (lift + shoulder yaw + elbow yaw + wrist pitch).

Task coordinates (base_link frame): TCP position (x, y, z) and the tool pitch theta (= wrist_pitch_joint, + = nose down).
Tool yaw is NOT free: psi = q1 + q2 + delta (delta = fixed yaw of the wrist mounting, from the URDF).

Closed form (Modern Robotics Ch. 6 style, decoupled):
  1. q4 = theta.  The TCP offset from the elbow axis, v(theta) = p_W + R_W Ry(theta) p_T, is then a fixed vector in the
     arm_link2 frame (p_W, R_W: wrist joint origin; p_T: TCP origin; all read from the URDF).
  2. z decouples (all yaw axes are vertical):  d = z - (z_lift + z_sh + z_el + v_z).
  3. (x, y) is a planar 2R problem with link vectors u = elbow origin (length a) and v_xy (length b):
       cos(phi) = (|r|^2 - a^2 - b^2) / (2 a b),  phi = +/- acos(.)     (two branches: elbow left / right)
       q1 = atan2(r) - atan2(b sin phi, a + b cos phi) - alpha,   q2 = phi - beta + alpha
     where alpha = atan2(u), beta = atan2(v_xy). Singular when sin(phi) = 0 (arm straight or folded).
No geometry number is typed here: everything is parsed from the xacro output, so the IK follows the URDF.
"""
import math, os, subprocess, xml.etree.ElementTree as ET
import numpy as np

ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")


def _v(s, n=3): return np.array([float(x) for x in (s or " ".join(["0"] * n)).split()])


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def load_urdf_root(urdf=None):
    if urdf:
        return ET.parse(urdf).getroot()
    desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
    x = subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                        "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout
    return ET.fromstring(x)


class ArmIK:
    def __init__(self, urdf=None):
        J = {j.get("name"): j for j in load_urdf_root(urdf).findall("joint")}
        o = lambda n, k: _v(J[n].find("origin").get(k))
        ax = lambda n: _v(J[n].find("axis").get("xyz"))
        # the closed form assumes these axis directions and zero mounting rotations (true for the CAD export); fail loudly if not
        for n in ARM[:3]:
            assert np.allclose(ax(n), [0, 0, 1]), f"{n}: axis must be +z"
            assert np.allclose(o(n, "rpy"), 0, atol=1e-9), f"{n}: origin rpy must be 0"
        assert np.allclose(ax("wrist_pitch_joint"), [0, 1, 0]), "wrist pitch axis must be +y"
        self.p_lift, self.p_sh, self.p_el = o("lift_joint", "xyz"), o("shoulder_joint", "xyz"), o("elbow_joint", "xyz")
        self.p_w, self.R_w = o("wrist_pitch_joint", "xyz"), _rpy(*o("wrist_pitch_joint", "rpy"))
        tcp = J["tcp_joint"]; assert tcp.find("parent").get("link") == "wrist_link"
        self.p_t, self.R_t = o("tcp_joint", "xyz"), _rpy(*o("tcp_joint", "rpy"))
        self.delta = float(o("wrist_pitch_joint", "rpy")[2])                     # fixed tool-yaw offset
        lim = lambda n: (float(J[n].find("limit").get("lower")), float(J[n].find("limit").get("upper")))
        self.limits = np.array([lim(n) for n in ARM])
        self.a = float(np.hypot(*self.p_el[:2])); self.alpha = math.atan2(self.p_el[1], self.p_el[0])
        self.shoulder_xy = (self.p_lift + self.p_sh)[:2]
        self.z0 = float(self.p_lift[2] + self.p_sh[2] + self.p_el[2])

    # ---- forward kinematics (same geometry; used for the round trip and by the Stage A scripts)
    def fk(self, q):
        """TCP pose in base_link: (position, rotation matrix)."""
        d, q1, q2, q4 = q
        Rz = lambda t: np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
        R1, R2 = Rz(q1), Rz(q1) @ Rz(q2)
        p = self.p_lift + np.array([0, 0, d]) + self.p_sh + R1 @ self.p_el + R2 @ (self.p_w + self.R_w @ _ry(q4) @ self.p_t)
        return p, R2 @ self.R_w @ _ry(q4) @ self.R_t

    def _v(self, theta):
        return self.p_w + self.R_w @ _ry(theta) @ self.p_t

    # ---- inverse kinematics
    def solve(self, xyz, theta, check_limits=True):
        """All solutions [d, q1, q2, q4] for TCP position xyz (base_link) and tool pitch theta.
        Returns a list of dicts: q, branch (+1/-1 = sign of phi), sin_phi (distance from the singularity), within_limits."""
        x, y, z = map(float, xyz)
        v = self._v(theta); b = float(np.hypot(v[0], v[1])); beta = math.atan2(v[1], v[0])
        d = z - (self.z0 + v[2])
        r = np.array([x, y]) - self.shoulder_xy; rr = float(r @ r)
        c = (rr - self.a ** 2 - b ** 2) / (2 * self.a * b)
        if abs(c) > 1.0 + 1e-12:
            return []
        c = max(-1.0, min(1.0, c)); out = []
        for br in (+1, -1):
            phi = br * math.acos(c)
            q1 = math.atan2(r[1], r[0]) - math.atan2(b * math.sin(phi), self.a + b * math.cos(phi)) - self.alpha
            q2 = phi - beta + self.alpha
            q = np.array([d, _wrap(q1), _wrap(q2), float(theta)])
            ok = bool(np.all(q >= self.limits[:, 0] - 1e-9) and np.all(q <= self.limits[:, 1] + 1e-9))
            out.append(dict(q=q, branch=br, sin_phi=math.sin(phi), within_limits=ok))
            if c in (-1.0, 1.0):
                break                                                    # one solution at the singularity
        return [s for s in out if s["within_limits"]] if check_limits else out

    def best(self, xyz, theta, seed=None, branch=None, min_sin_phi=0.0):
        """One solution: the requested branch, else the one closest to the seed; rejects |sin phi| < min_sin_phi."""
        sols = [s for s in self.solve(xyz, theta) if abs(s["sin_phi"]) >= min_sin_phi and (branch is None or s["branch"] == branch)]
        if not sols:
            return None
        if seed is not None:
            sols.sort(key=lambda s: float(np.abs(s["q"] - np.asarray(seed)).sum()))
        return sols[0]

    def tool_yaw(self, q):
        return q[1] + q[2] + self.delta


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


if __name__ == "__main__":
    ik = ArmIK()
    print("a =", ik.a, " shoulder_xy =", ik.shoulder_xy, " delta =", ik.delta, "\nlimits =", ik.limits)
    q = np.array([0.2, 0.3, 1.0, 0.4]); p, _ = ik.fk(q)
    for s in ik.solve(p, q[3]):
        print(s["branch"], np.round(s["q"], 6), "sin_phi", round(s["sin_phi"], 4))
