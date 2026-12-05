"""Closed-form kinematics of the 4-DOF arm (lift, shoulder yaw, elbow yaw, wrist pitch), parsed from a URDF string.

This is a faithful port of ros2_ws/tools/arm_ik.py (class ArmIK) and of the FK/Jacobian helpers of tools/singularity/manip.py
(task, J4). It keeps the same arithmetic so that the parity test against the offline M3d-cal tool can demand an exact match.
The only difference: the model is built from a URDF string (parameter robot_description of a running system, or xacro output in
a test) instead of a subprocess call, and the static tool frames (tcp, tool0, ...) are exposed for the tool transform.

No geometry number is typed in this file: everything comes from the URDF.
"""
import math
import xml.etree.ElementTree as ET

import numpy as np

ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")


def _v(s, n=3):
    return np.array([float(x) for x in (s or " ".join(["0"] * n)).split()])


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _ry(t):
    c, s = math.cos(t), math.sin(t)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class ArmKinematics:
    """Analytic IK / FK of the arm from the URDF. Task coordinates: TCP position in base_link and the tool pitch theta
    (= wrist_pitch_joint). See tools/arm_ik.py for the derivation."""

    def __init__(self, urdf_xml):
        root = ET.fromstring(urdf_xml)
        J = {j.get("name"): j for j in root.findall("joint")}
        self.joints = J
        o = lambda n, k: _v(J[n].find("origin").get(k))
        ax = lambda n: _v(J[n].find("axis").get("xyz"))
        for n in ARM[:3]:
            assert np.allclose(ax(n), [0, 0, 1]), f"{n}: axis must be +z"
            assert np.allclose(o(n, "rpy"), 0, atol=1e-9), f"{n}: origin rpy must be 0"
        assert np.allclose(ax("wrist_pitch_joint"), [0, 1, 0]), "wrist pitch axis must be +y"
        self.p_lift, self.p_sh, self.p_el = o("lift_joint", "xyz"), o("shoulder_joint", "xyz"), o("elbow_joint", "xyz")
        self.p_w, self.R_w = o("wrist_pitch_joint", "xyz"), rpy_matrix(*o("wrist_pitch_joint", "rpy"))
        tcp = J["tcp_joint"]
        assert tcp.find("parent").get("link") == "wrist_link"
        self.p_t, self.R_t = o("tcp_joint", "xyz"), rpy_matrix(*o("tcp_joint", "rpy"))
        self.delta = float(o("wrist_pitch_joint", "rpy")[2])
        lim = lambda n: (float(J[n].find("limit").get("lower")), float(J[n].find("limit").get("upper")))
        self.limits = np.array([lim(n) for n in ARM])
        self.a = float(np.hypot(*self.p_el[:2]))
        self.alpha = math.atan2(self.p_el[1], self.p_el[0])
        self.shoulder_xy = (self.p_lift + self.p_sh)[:2]
        self.z0 = float(self.p_lift[2] + self.p_sh[2] + self.p_el[2])
        # base_footprint -> base_link (the action works in base_footprint, the arm model in base_link)
        self.bf_bl = _v(J["base_footprint_joint"].find("origin").get("xyz"))

    # ---- static tool frames (children of wrist_link), used by the tool transform
    def static_frame_in_wrist(self, joint_name):
        """(position, rotation) of the child of a fixed joint whose parent is wrist_link, in the wrist_link frame."""
        j = self.joints[joint_name]
        assert j.find("parent").get("link") == "wrist_link", f"{joint_name}: parent is not wrist_link"
        assert j.get("type") == "fixed", f"{joint_name}: not a fixed joint"
        return _v(j.find("origin").get("xyz")), rpy_matrix(*_v(j.find("origin").get("rpy")))

    # ---- forward kinematics
    def fk(self, q):
        """TCP pose in base_link: (position, rotation matrix)."""
        d, q1, q2, q4 = q
        Rz = lambda t: np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
        R1, R2 = Rz(q1), Rz(q1) @ Rz(q2)
        p = self.p_lift + np.array([0, 0, d]) + self.p_sh + R1 @ self.p_el + R2 @ (self.p_w + self.R_w @ _ry(q4) @ self.p_t)
        return p, R2 @ self.R_w @ _ry(q4) @ self.R_t

    def wrist_pose(self, q):
        """Wrist link (= pitch-axis flange, frame of tool0) pose in base_link."""
        d, q1, q2, q4 = q
        Rz = lambda t: np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
        R1, R2 = Rz(q1), Rz(q1) @ Rz(q2)
        p = self.p_lift + np.array([0, 0, d]) + self.p_sh + R1 @ self.p_el + R2 @ self.p_w
        return p, R2 @ self.R_w @ _ry(q4)

    def _v(self, theta):
        return self.p_w + self.R_w @ _ry(theta) @ self.p_t

    # ---- inverse kinematics
    def solve(self, xyz, theta, check_limits=True):
        x, y, z = map(float, xyz)
        v = self._v(theta)
        b = float(np.hypot(v[0], v[1]))
        beta = math.atan2(v[1], v[0])
        d = z - (self.z0 + v[2])
        r = np.array([x, y]) - self.shoulder_xy
        rr = float(r @ r)
        c = (rr - self.a ** 2 - b ** 2) / (2 * self.a * b)
        if abs(c) > 1.0 + 1e-12:
            return []
        c = max(-1.0, min(1.0, c))
        out = []
        for br in (+1, -1):
            phi = br * math.acos(c)
            q1 = math.atan2(r[1], r[0]) - math.atan2(b * math.sin(phi), self.a + b * math.cos(phi)) - self.alpha
            q2 = phi - beta + self.alpha
            q = np.array([d, _wrap(q1), _wrap(q2), float(theta)])
            ok = bool(np.all(q >= self.limits[:, 0] - 1e-9) and np.all(q <= self.limits[:, 1] + 1e-9))
            out.append(dict(q=q, branch=br, sin_phi=math.sin(phi), within_limits=ok))
            if c in (-1.0, 1.0):
                break
        return [s for s in out if s["within_limits"]] if check_limits else out

    def best(self, xyz, theta, seed=None, branch=None, min_sin_phi=0.0):
        sols = [s for s in self.solve(xyz, theta) if abs(s["sin_phi"]) >= min_sin_phi and (branch is None or s["branch"] == branch)]
        if not sols:
            return None
        if seed is not None:
            sols.sort(key=lambda s: float(np.abs(s["q"] - np.asarray(seed)).sum()))
        return sols[0]

    def tcp_rotation(self, psi, theta):
        """TCP rotation in base_link for tool yaw psi (= q1 + q2 + delta) and pitch theta, exactly as fk() builds it."""
        a = psi - self.delta
        Rz = np.array([[math.cos(a), -math.sin(a), 0], [math.sin(a), math.cos(a), 0], [0, 0, 1]])
        return Rz @ self.R_w @ _ry(theta) @ self.R_t

    def tool_yaw(self, q):
        return q[1] + q[2] + self.delta

    def sin_phi_of(self, q):
        s = [x for x in self.solve(self.fk(q)[0], q[3], check_limits=False) if np.allclose(x["q"], q, atol=1e-6)]
        return s[0]["sin_phi"] if s else float("nan")

    # ---- task space helpers (port of tools/singularity/manip.py)
    def task(self, q):
        p, R = self.fk(q)
        a = R[:, 2]
        return np.array([*p, math.atan2(-a[2], math.hypot(a[0], a[1]))])

    def J4(self, q, h=1e-7):
        """d(x, y, z, theta)/d(d, q1, q2, q4) by central differences of the exact FK."""
        J = np.zeros((4, 4))
        for k in range(4):
            e = np.zeros(4)
            e[k] = h
            J[:, k] = (self.task(q + e) - self.task(q - e)) / (2 * h)
        return J

    def tcp_bf(self, q):
        """TCP position (base_footprint) and approach unit vector (TCP z axis)."""
        p, R = self.fk(q)
        return p + self.bf_bl, R[:, 2]
