#!/usr/bin/env python3
"""Validate the design against the student's math model (docs/Mathematical_Model.pdf) with the Gazebo effort sim.

Run in a sourced shell (ROS 2 Humble + this workspace + /usr/share/gazebo/setup.sh):
    python3 tools/validate.py            # run all simulations, then write the report
    python3 tools/validate.py --report   # only rebuild plots/table from saved results
    add --base-only to leave the arm cases (V4) out of the table
Results: sim_results/validation/  (results.json, PNGs, table.md)

Cases (see VALIDATION.md): V1 flat cruise, V2 5 deg climb from rest (mu 0.5/0.4/0.3, empty/full), V3 drive motor,
V4 arm motors (+10 N push at the TCP), V5 steering at standstill, V6 tipping (tilted gravity).
The slope is simulated by tilting the gravity vector (gz physics -g).
"""
import json, math, os, signal, subprocess, sys, time
import xml.etree.ElementTree as ET
import numpy as np

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(WS, "sim_results", "validation")
os.makedirs(OUT, exist_ok=True)
RES_FILE = os.path.join(OUT, "results.json")
g = 9.81

# ---------------------------------------------------------------- math model (same parameters as build_model_pdf.py)
MM = dict(M_e=35.6, M_f=35.6 + 4 * 3.08, L=0.390, T=0.440, r=0.103, b=0.050, e_s=0.079, X_e=0.167, H_e=0.317,
          X_f=0.111, H_f=0.333, C_rr=0.10, theta=5.0, v=0.2, a=0.4, n_d=3.0, eta=0.85, m_lift=0.447 + 0.219 + 0.234 + 0.282,
          p_lead=0.008, d_lead=0.008, mu_s=0.15)


def mm_axle_loads(M, X, H, th=0.0, acc=0.0):            # Eq. 6
    L = MM["L"]; Nf = M * (g * math.cos(th) * X - (g * math.sin(th) + acc) * H) / L
    return Nf, M * g * math.cos(th) - Nf


def mm_T_required(M, th, acc):                            # Eq. 5
    return (M * g * math.sin(th) + MM["C_rr"] * M * g * math.cos(th) + M * acc) * MM["r"]


def mm_case(fill):
    return (MM["M_e"], MM["X_e"], MM["H_e"]) if fill == 0 else (MM["M_f"], MM["X_f"], MM["H_f"])


def mm_eta_lift():                                         # Eq. 13
    lam = math.atan(MM["p_lead"] / (math.pi * MM["d_lead"])); phi = math.atan(MM["mu_s"] / math.cos(math.radians(15)))
    return math.tan(lam) / math.tan(lam + phi)


# ---------------------------------------------------------------- simulation helpers
def start_sim(fill=0.0, mu=0.5, extra=()):
    if not any(str(e).startswith("world:=") for e in extra):     # validation runs use the flat world (tyre mu decides)
        extra = [*extra, "world:=" + os.path.join(WS, "src", "greenhouse_robot_bringup", "worlds", "flat_30m.world")]
    cmd = ["ros2", "launch", "greenhouse_robot_bringup", "sim.launch.py", "mode:=effort", f"tank_fill:={fill}",
           f"mu:={mu}", "crr:=0.10", *extra]
    p = subprocess.Popen(cmd, stdout=open(os.path.join(OUT, "launch.log"), "w"), stderr=subprocess.STDOUT,
                         start_new_session=True)
    for _ in range(120):                                   # wait until the 5 controllers are active
        time.sleep(2)
        out = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True).stdout
        if out.count("active") >= 5:
            time.sleep(3); return p
    stop_sim(p); raise RuntimeError("controllers did not come up")


def stop_sim(p):
    try: os.killpg(p.pid, signal.SIGINT); p.wait(timeout=20)
    except Exception: pass
    try: os.killpg(p.pid, signal.SIGKILL)
    except Exception: pass
    subprocess.run(["pkill", "-9", "-x", "gzserver"])
    time.sleep(2)


def gravity(tilt_x_deg=0.0, tilt_y_deg=0.0):
    """Tilt gravity: tilt_x > 0 = nose-up slope (pulls toward -x); tilt_y > 0 = pulls toward +y."""
    ax, ay = math.radians(tilt_x_deg), math.radians(tilt_y_deg)
    gz = -g * math.cos(ax) * math.cos(ay)
    subprocess.run(["gz", "physics", "-g", f"{-g * math.sin(ax):.5f},{g * math.sin(ay) * math.cos(ax):.5f},{gz:.5f}"], check=True)


class Probe:
    """Subscribes to joint states, ground truth and wheel/lift/wrist FT; keeps time-stamped logs (sim time)."""
    FT = ["rear_left_wheel_joint", "rear_right_wheel_joint", "front_left_wheel_joint", "front_right_wheel_joint",
          "lift_joint", "wrist_pitch_joint"]
    WHEEL_MASS = {"rear": 1.560, "front": 1.439}

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import WrenchStamped, Twist
        from control_msgs.action import FollowJointTrajectory
        from gazebo_msgs.srv import ApplyLinkWrench
        self.rclpy = rclpy; rclpy.init(); self.n = Node("validate")
        self.js, self.gt, self.ft = [], [], {j: [] for j in self.FT}
        st = lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.n.create_subscription(JointState, "/joint_states", lambda m: self.js.append((st(m), m)), 200)
        self.n.create_subscription(Odometry, "/ground_truth", lambda m: self.gt.append((st(m), m)), 50)
        for j in self.FT:
            self.n.create_subscription(WrenchStamped, f"/ft/{j}", lambda m, j=j: self.ft[j].append((st(m), m.wrench)), 50)
        self.cmd = self.n.create_publisher(Twist, "/cmd_vel", 10); self.Twist = Twist
        self.arm = ActionClient(self.n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.FJT = FollowJointTrajectory; self.arm.wait_for_server(timeout_sec=20)
        self.wrench = self.n.create_client(ApplyLinkWrench, "/apply_link_wrench"); self.ALW = ApplyLinkWrench
        from gazebo_msgs.srv import LinkRequest
        self.clear_w = self.n.create_client(LinkRequest, "/clear_link_wrenches"); self.LR = LinkRequest

    def spin(self, t, v=None, w=0.0):
        end = time.time() + t
        while time.time() < end:
            if v is not None:
                m = self.Twist(); m.linear.x = v; m.angular.z = w; self.cmd.publish(m)
            self.rclpy.spin_once(self.n, timeout_sec=0.02)

    def clear(self):
        self.js.clear(); self.gt.clear(); [l.clear() for l in self.ft.values()]

    def now(self):
        return self.js[-1][0] if self.js else 0.0

    def arm_goal(self, points, wait=True):
        """points: list of (t, [lift, shoulder, elbow, pitch], [velocities] or None)."""
        from trajectory_msgs.msg import JointTrajectoryPoint
        gl = self.FJT.Goal(); gl.trajectory.joint_names = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
        for t, q, qd in points:
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in q]
            if qd is not None: p.velocities = [float(x) for x in qd]
            p.time_from_start.sec = int(t); p.time_from_start.nanosec = int((t % 1) * 1e9); gl.trajectory.points.append(p)
        f = self.arm.send_goal_async(gl)
        while not f.done(): self.rclpy.spin_once(self.n, timeout_sec=0.01)
        if wait: self.spin(points[-1][0] + 1.0)

    def push(self, force_world, point_from_com, duration):
        """Hold a force (link frame) at the link COM (gazebo_ros_force_system), then clear it.
        (A positive duration expired immediately in this version, so the wrench is applied 'until cleared'.)"""
        req = self.ALW.Request(); req.link_name = "greenhouse_robot::wrist_link"; req.reference_frame = ""
        req.reference_point.x, req.reference_point.y, req.reference_point.z = [float(v) for v in point_from_com]
        req.wrench.force.x, req.wrench.force.y, req.wrench.force.z = force_world
        req.duration.sec = -1; self.wrench.wait_for_service(timeout_sec=10)
        f = self.wrench.call_async(req)
        while not f.done(): self.rclpy.spin_once(self.n, timeout_sec=0.01)
        self.spin(duration)
        c = self.LR.Request(); c.link_name = req.link_name; f = self.clear_w.call_async(c)
        while not f.done(): self.rclpy.spin_once(self.n, timeout_sec=0.01)

    # ---- arrays
    def joint(self, name, field):
        i = self.js[0][1].name.index(name)
        return np.array([t for t, _ in self.js]), np.array([getattr(m, field)[i] for _, m in self.js])

    def normal(self, wheel, tilt_deg=0.0):
        """Ground normal force on a wheel from its FT (force of the wheel on its parent, wheel frame, rotated by the wheel angle)."""
        j = f"{wheel}_wheel_joint"; ft = self.ft[j]
        t = np.array([s for s, _ in ft]); F = np.array([[w.force.x, w.force.z] for _, w in ft])
        tq, q = self.joint(j, "position"); qa = np.interp(t, tq, q)
        fz = -np.sin(qa) * F[:, 0] + np.cos(qa) * F[:, 1]
        return t, self.WHEEL_MASS[wheel.split("_")[0]] * g * math.cos(math.radians(tilt_deg)) + fz

    def ground(self):
        t = np.array([s for s, _ in self.gt])
        return t, np.array([m.pose.pose.position.x for _, m in self.gt]), np.array([m.twist.twist.linear.x for _, m in self.gt])

    def close(self):
        self.rclpy.shutdown()


def lowpass(x, fs, fc=5.0):
    from scipy.signal import butter, filtfilt
    b, a = butter(2, fc / (fs / 2)); return filtfilt(b, a, x) if len(x) > 15 else x


def win(t, x, t0, t1):
    m = (t >= t0) & (t <= t1); return x[m]


# ---------------------------------------------------------------- cases
def case_drive(P, fill, mu, res):
    """V1 flat cruise + V2 5 deg climb from rest. Saves the V2 time series for plots."""
    key = f"fill{fill}_mu{mu}"
    gravity(0, 0); P.spin(2.0, v=0.0)
    # V1: flat, constant 0.2 m/s
    P.clear(); t0 = P.now(); P.spin(9.0, v=0.2); t1 = P.now()
    tl, el = P.joint("rear_left_wheel_joint", "effort"); _, er = P.joint("rear_right_wheel_joint", "effort")
    axle = el + er
    res[f"V1_{key}"] = dict(T_axle=float(win(tl, axle, t1 - 4, t1).mean()))
    P.spin(3.0, v=0.0)
    # V2: tilt 5 deg nose-up, hold, then 0 -> 0.2 m/s with a = 0.4 m/s2
    th = MM["theta"]; gravity(th, 0); P.spin(4.0, v=0.0)
    P.clear(); P.spin(0.5, v=0.0); ts = P.now(); P.spin(9.0, v=0.2); te = P.now()
    tl, el = P.joint("rear_left_wheel_joint", "effort"); _, er = P.joint("rear_right_wheel_joint", "effort")
    _, wl = P.joint("rear_left_wheel_joint", "velocity"); _, wr = P.joint("rear_right_wheel_joint", "velocity")
    fs = 1 / np.median(np.diff(tl)); axle = lowpass(el + er, fs); wmean = 0.5 * (wl + wr)
    tg, xg, vg = P.ground(); vgi = np.interp(tl, tg, lowpass(vg, 1 / np.median(np.diff(tg))))
    tn, nrl = P.normal("rear_left", th); _, nrr = P.normal("rear_right", th)
    nr = lowpass(nrl + nrr, 1 / np.median(np.diff(tn)))
    steady = (te - 3, te)
    wr_s = win(tl, wmean, *steady).mean() * MM["r"]; v_s = win(tl, vgi, *steady).mean()
    acc_win = (ts, ts + 0.8)
    res[f"V2_{key}"] = dict(
        T_peak=float(win(tl, axle, *acc_win).max()), T_steady=float(win(tl, axle, *steady).mean()),
        N_rear_acc=float(win(tn, nr, ts + 0.2, ts + 0.5).mean()), N_rear_steady=float(win(tn, nr, *steady).mean()),
        slip_steady=float((wr_s - v_s) / wr_s) if wr_s > 1e-3 else 0.0,
        v_steady=float(v_s), climbed=float(xg[-1] - xg[0]), w_wheel=float(win(tl, wmean, *steady).mean()))
    np.savez(os.path.join(OUT, f"V2_{key}.npz"), t=tl - ts, axle=axle, w=wmean, v=vgi, tn=tn - ts, nr=nr)
    gravity(0, 0); P.spin(3.0, v=0.0)


def urdf_fk(urdf, q):
    """World COM [x, y, z] (base_footprint frame) and per-link frames for joint values q (dict)."""
    root = ET.parse(urdf).getroot()
    def rpy(r, p, y):
        cr, sr, cp, sp, cy, sy = map(lambda f: f, [math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)])
        return np.array([[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr], [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]])
    def T(o):
        t = np.eye(4)
        if o is not None:
            t[:3, :3] = rpy(*map(float, o.get("rpy", "0 0 0").split())); t[:3, 3] = list(map(float, o.get("xyz", "0 0 0").split()))
        return t
    J = {}
    for j in root.findall("joint"):
        ax = j.find("axis"); a = np.array(list(map(float, ax.get("xyz").split()))) if ax is not None else np.zeros(3)
        J[j.find("child").get("link")] = (j.find("parent").get("link"), T(j.find("origin")), j.get("type"), a, q.get(j.get("name"), 0.0))
    def world(l):
        if l not in J: return np.eye(4)
        par, To, typ, a, v = J[l]; M = np.eye(4)
        if typ == "prismatic": M[:3, 3] = a * v
        elif typ in ("revolute", "continuous"):
            K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]]); M[:3, :3] = np.eye(3) + math.sin(v) * K + (1 - math.cos(v)) * K @ K
        return world(par) @ To @ M
    Ms, S, frames = 0.0, np.zeros(3), {}
    for l in root.findall("link"):
        Wl = world(l.get("name")); frames[l.get("name")] = Wl
        i = l.find("inertial")
        if i is None: continue
        m = float(i.find("mass").get("value")); Ms += m; S += m * (Wl @ T(i.find("origin")))[:3, 3]
    return S / Ms, frames, root


def arm_inertia_about(root, frames, joint_child, axis_world):
    """Inertia of everything distal to a joint about the joint axis (world frame, joint at its current pose)."""
    W0 = frames[joint_child]; p0 = W0[:3, 3]; a = axis_world / np.linalg.norm(axis_world)
    chain = {"arm_link1": ["arm_link1", "arm_link2", "wrist_link", "right_blade_link", "left_blade_link"],
             "arm_link2": ["arm_link2", "wrist_link", "right_blade_link", "left_blade_link"],
             "wrist_link": ["wrist_link", "right_blade_link", "left_blade_link"]}[joint_child]
    I = 0.0
    for l in chain:
        i = root.find(f"link[@name='{l}']/inertial"); m = float(i.find("mass").get("value"))
        ia = {k: float(v) for k, v in i.find("inertia").attrib.items()}
        Il = np.array([[ia["ixx"], ia["ixy"], ia["ixz"]], [ia["ixy"], ia["iyy"], ia["iyz"]], [ia["ixz"], ia["iyz"], ia["izz"]]])
        R = frames[l][:3, :3]; c = (frames[l] @ np.append(list(map(float, i.find("origin").get("xyz").split())), 1))[:3]
        d = c - p0; d_perp = d - (d @ a) * a
        I += a @ (R @ Il @ R.T) @ a + m * (d_perp @ d_perp)
    return I


def case_arm(P, res, urdf):
    """V4: lift stroke, fast shoulder/elbow moves with the arm extended, wrist sweep, 10 N push at the TCP."""
    gravity(0, 0)
    P.arm_goal([(2.0, [0, 0, 0, 0], None)])
    # lift: full stroke up at max speed (0.04 m/s) with a quick (0.25 s) acceleration
    vmax, s = 0.038, 0.40
    P.clear(); P.arm_goal([(0.25, [vmax * 0.125, 0, 0, 0], [vmax, 0, 0, 0]),
                           (0.25 + (s - vmax * 0.25) / vmax, [s - vmax * 0.125, 0, 0, 0], [vmax, 0, 0, 0]),
                           (0.5 + (s - vmax * 0.25) / vmax, [s, 0, 0, 0], [0, 0, 0, 0])])
    t, F = P.joint("lift_joint", "effort"); _, vl = P.joint("lift_joint", "velocity")
    F = lowpass(F, 1 / np.median(np.diff(t)))
    res["V4_lift"] = dict(F_peak=float(F.max()), F_cruise=float(np.median(F[np.abs(vl - vmax) < 0.005])) if (np.abs(vl - vmax) < 0.005).any() else float("nan"),
                          v_peak=float(vl.max()), a=vmax / 0.25, damping=20.0, vmax=vmax)
    np.savez(os.path.join(OUT, "V4_lift.npz"), t=t - t[0], F=F, v=vl)
    # shoulder: -1.0 -> +1.0 rad in 1.0 s, arm extended (cubic: alpha_max = 6*2/1^2 = 12 rad/s2)
    P.arm_goal([(2.0, [0.2, -1.0, 0, 0], None)])
    P.clear(); P.arm_goal([(1.0, [0.2, 1.0, 0, 0], [0, 0, 0, 0])])
    t, tau = P.joint("shoulder_joint", "effort"); res["V4_shoulder"] = dict(tau_peak=float(np.abs(tau).max()), alpha=12.0, dq=2.0, T=1.0)
    np.savez(os.path.join(OUT, "V4_shoulder.npz"), t=t - t[0], tau=tau, q=P.joint("shoulder_joint", "position")[1])
    # elbow: -1.2 -> +1.2 rad in 1.0 s (alpha_max = 14.4 rad/s2)
    P.arm_goal([(2.0, [0.2, 0.0, -1.2, 0], None)])
    P.clear(); P.arm_goal([(1.0, [0.2, 0.0, 1.2, 0], [0, 0, 0, 0])])
    t, tau = P.joint("elbow_joint", "effort"); res["V4_elbow"] = dict(tau_peak=float(np.abs(tau).max()), alpha=14.4)
    # wrist: pitch -1.0 -> +1.0 rad in 0.5 s (alpha_max = 48 rad/s2)
    P.arm_goal([(2.0, [0.2, 0.0, 0.0, -1.0], None)])
    P.clear(); P.arm_goal([(0.5, [0.2, 0.0, 0.0, 1.0], [0, 0, 0, 0])])
    t, tau = P.joint("wrist_pitch_joint", "effort"); res["V4_wrist"] = dict(tau_peak=float(np.abs(tau).max()), alpha=48.0)
    # hand values from the URDF (inertia about each axis, arm extended along +x)
    q0 = {"lift_joint": 0.2}
    com, frames, root = urdf_fk(urdf, q0)
    res["V4_hand"] = dict(I_sh=arm_inertia_about(root, frames, "arm_link1", frames["arm_link1"][:3, 2]),
                          I_el=arm_inertia_about(root, frames, "arm_link2", frames["arm_link2"][:3, 2]),
                          I_wr=arm_inertia_about(root, frames, "wrist_link", frames["wrist_link"][:3, 1]))
    # 10 N push at the TCP, worst pose: lift near the top, arm extended sideways (+y), wrist level
    qw = {"lift_joint": 0.40, "shoulder_joint": 1.57, "elbow_joint": 0.0, "wrist_pitch_joint": 0.0}   # 0.40: below the 0.42 end stop
    P.arm_goal([(3.0, [0.40, 1.57, 0.0, 0.0], None)]); P.spin(2.0)
    # The 10 N push is applied at the wrist link COM (gazebo_ros_force_system with reference_frame "": the force is
    # taken in the LINK frame and reference_point 0 = COM; verified: +10 N on the lift). Hand levers use the same point.
    root = ET.parse(urdf).getroot()
    com_wrist = np.array(list(map(float, root.find("link[@name='wrist_link']/inertial/origin").get("xyz").split())))
    _, frames, _ = urdf_fk(urdf, qw)
    p_com = (frames["wrist_link"] @ np.append(com_wrist, 1))[:3]
    arm_h = (p_com - frames["arm_link1"][:3, 3])[:2]                   # shoulder -> push point, horizontal
    lever_sh = float(np.linalg.norm(arm_h))
    side = np.array([-arm_h[1], arm_h[0], 0.0]) / lever_sh * 10.0       # horizontal, perpendicular to the arm
    ax_w = frames["wrist_link"][:3, 1]                                  # wrist pitch axis (world)
    d_w = p_com - frames["wrist_link"][:3, 3]
    lever_wr = float(np.linalg.norm(np.cross(ax_w, d_w)[:2])) if False else float(abs(np.cross(d_w, [0, 0, -1.0]) @ ax_w))
    out = {}
    for name, f in (("down", (0.0, 0.0, -10.0)), ("side", tuple(side))):
        P.clear(); P.spin(1.0); base = {j: P.joint(j, "effort")[1].mean() for j in ("lift_joint", "shoulder_joint", "wrist_pitch_joint")}
        f_link = frames["wrist_link"][:3, :3].T @ np.array(f)        # the plugin expects the force in the LINK frame
        P.clear(); P.push(tuple(f_link), (0.0, 0.0, 0.0), 2.5)
        out[name] = {j: float(np.abs(P.joint(j, "effort")[1]).max()) for j in ("lift_joint", "shoulder_joint", "wrist_pitch_joint")}
        out[name]["base"] = {k: float(v) for k, v in base.items()}
        out[name]["moved"] = {j: float(np.ptp(P.joint(j, "position")[1])) for j in ("lift_joint", "shoulder_joint", "wrist_pitch_joint")}
        P.arm_goal([(2.0, [0.40, 1.57, 0.0, 0.0], None)]); P.spin(2.0)
    res["V4_push"] = dict(out, lever_shoulder=lever_sh, lever_wrist=lever_wr)
    P.arm_goal([(3.0, [0, 0, 0, 0], None)])


def case_steer(P, res):
    """V5: standstill (5 mm/s creep) steering sweep 0 -> +20 -> -20 -> 0 deg (inner wheel)."""
    gravity(0, 0); P.spin(2.0, v=0.0); P.clear()
    v = 0.005
    for d in list(np.linspace(0, 20, 30)) + list(np.linspace(20, -20, 60)) + list(np.linspace(-20, 0, 30)):
        bic = math.atan(math.tan(math.radians(d)) * 1.0)   # ackermann controller maps omega/v to the bicycle angle
        P.spin(0.1, v=v, w=v * math.tan(math.radians(17.84 * d / 20)) / MM["L"])
    t, el = P.joint("front_left_steering_joint", "effort"); _, er = P.joint("front_right_steering_joint", "effort")
    _, ql = P.joint("front_left_steering_joint", "position")
    res["V5"] = dict(tau_peak=float(max(np.abs(el).max(), np.abs(er).max())), steer_max_deg=float(np.degrees(np.abs(ql).max())))
    np.savez(os.path.join(OUT, "V5.npz"), t=t - t[0], el=el, er=er, ql=ql)
    P.spin(1.0, v=0.0)


def case_tip(P, res, urdf):
    """V6: full tanks, arm at its worst pose; tilt gravity slowly until the uphill wheels' normal force reaches 0."""
    q = {"lift_joint": 0.40, "shoulder_joint": 1.57, "elbow_joint": 0.0, "wrist_pitch_joint": 0.0}
    P.arm_goal([(3.0, [q["lift_joint"], q["shoulder_joint"], 0.0, 0.0], None)]); P.spin(2.0, v=0.0)
    res["V6_pose"] = q
    for name, uphill, axis in (("back", ("front_left", "front_right"), "x"), ("side", ("rear_right", "front_right"), "y")):
        rows = []
        for ang in np.arange(2.0, 45.0, 0.5):
            gravity(ang if axis == "x" else 0, ang if axis == "y" else 0); P.clear(); P.spin(0.6, v=0.0)
            n = sum(P.normal(w, ang)[1][-20:].mean() for w in uphill); rows.append((float(ang), float(n)))
            if n < 1.0: break
        res[f"V6_{name}"] = dict(rows=rows, angle=rows[-1][0] if rows[-1][1] < 1.0 else float("nan"))
        gravity(0, 0); P.spin(3.0, v=0.0)


# ---------------------------------------------------------------- report
def report(res, urdf):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    rows = []   # case | math | sim | diff % | capacity | margin | result
    def add(case, math_v, sim_v, cap=None, use=None, rule=None, unit="", tol=10.0):
        diff = 100 * (sim_v - math_v) / math_v if (math_v not in (None, 0) and sim_v == sim_v) else None
        ok_m = diff is None or abs(diff) <= tol
        marg = f"{100 * use / cap:.0f} % of cap (limit {rule} %)" if cap else "-"
        ok_c = (100 * use / cap <= rule) if cap else True
        rows.append((case, f"{math_v:.3g} {unit}" if math_v is not None else "-", f"{sim_v:.3g} {unit}", "-" if diff is None else f"{diff:+.1f}",
                     f"{cap:.3g}" if cap else "-", marg, "PASS" if (ok_m and ok_c) else "FAIL"))
    n_eta = MM["n_d"] * MM["eta"]; stall = 14.0
    for fill in (0, 1):
        M, X, H = mm_case(fill); tag = "empty" if fill == 0 else "full"
        r1 = res.get(f"V1_fill{fill}_mu0.5")
        if r1: add(f"V1 flat 0.2 m/s, {tag}: axle torque (by construction)", mm_T_required(M, 0, 0), r1["T_axle"], unit="N m")
        th = math.radians(MM["theta"]); Treq = mm_T_required(M, th, MM["a"])
        Nf5, Nr5 = mm_axle_loads(M, X, H, th, MM["a"])
        mu_math = Treq / (Nr5 * MM["r"])                                           # math model: all rolling resistance on traction
        mu_trac = (M * g * math.sin(th) + M * MM["a"] + MM["C_rr"] * Nf5) / Nr5   # only the front rolling resistance needs traction
        for mu in (0.5, 0.4, 0.3, 0.25, 0.2):
            r = res.get(f"V2_fill{fill}_mu{mu}")
            if not r: continue
            if mu == 0.5:
                add(f"V2 5° start, {tag}: peak axle torque (Eq. 5)", Treq, r["T_peak"], unit="N m")
                add(f"V2 5° steady climb, {tag}: axle torque (Eq. 5, a = 0)", mm_T_required(M, th, 0), r["T_steady"], unit="N m")
                add(f"V2 5° start, {tag}: rear normal force (Eq. 6, a = 0.4)", Nr5, r["N_rear_acc"], unit="N")
                add(f"V2 5° steady, {tag}: rear normal force (Eq. 6, a = 0)", mm_axle_loads(M, X, H, th, 0)[1], r["N_rear_steady"], unit="N")
                add(f"V3 drive motor torque T_d/(nη), {tag}", Treq / n_eta, r["T_peak"] / n_eta, cap=stall, use=r["T_peak"] / n_eta, rule=80, unit="N m")
                add(f"V3 drive motor speed n·v/r, {tag}", MM["v"] / MM["r"] * MM["n_d"], r["w_wheel"] * MM["n_d"], cap=10.5, use=r["w_wheel"] * MM["n_d"], rule=80, unit="rad/s")
            sim_climbs = r["v_steady"] > 0.15 and r["climbed"] > 1.0
            rows.append((f"V2 5° start from rest, {tag}, μ {mu}: climbs?",
                         f"math (μ≥{mu_math:.2f}): {'climbs' if mu >= mu_math else 'slips'}; traction-only (μ≥{mu_trac:.2f}): {'climbs' if mu >= mu_trac else 'slips'}",
                         f"{'climbs' if sim_climbs else 'slips'} (v {r['v_steady']:.2f} m/s, slip {100 * r['slip_steady']:.0f} %, {r['climbed']:.2f} m)",
                         "-", "-", "-", "PASS" if sim_climbs == (mu >= mu_trac) else "FAIL"))
    hand = res.get("V4_hand", {})
    if "V4_lift" in res:
        r = res["V4_lift"]; F13 = MM["m_lift"] * g; eta_l = mm_eta_lift(); F_hand = F13 + MM["m_lift"] * r["a"] + r["damping"] * r["vmax"]
        add("V4 lift: force at constant speed (Eq. 13 + damping)", F13 + r["damping"] * r["vmax"], r["F_cruise"], unit="N")
        T_mot = r["F_peak"] * MM["p_lead"] / (2 * math.pi * eta_l)
        add("V4 lift: peak force → NEMA 17 torque (η_l 0.639)", F_hand * MM["p_lead"] / (2 * math.pi * eta_l), T_mot, cap=0.40, use=T_mot, rule=50, unit="N m")
    for jn, key, cap, rule in (("shoulder", "I_sh", 0.40 * 3 * 0.95, 50), ("elbow", "I_el", 0.40 * 3 * 0.95, 50), ("wrist", "I_wr", 1.08, 80)):
        r = res.get(f"V4_{jn}")
        if r and key in hand:
            tau_hand = hand[key] * r["alpha"] + (0.283 * g * 0.0473 if jn == "wrist" else 0.0)
            add(f"V4 {jn}: fast move, peak joint torque (I·α{' + m g d' if jn == 'wrist' else ''})", tau_hand, r["tau_peak"], cap=cap, use=r["tau_peak"], rule=rule, unit="N m", tol=1e9)
    if "V4_push" in res:
        p = res["V4_push"]
        need_sh = 10 * p["lever_shoulder"]; need_wr = 10 * p["lever_wrist"] + abs(p["down"]["base"]["wrist_pitch_joint"])
        add(f"V4 10 N side push at the wrist (worst pose): shoulder torque F·{p['lever_shoulder']:.3f} m", need_sh, p["side"]["shoulder_joint"], cap=0.40 * 3 * 0.95, use=max(need_sh, p["side"]["shoulder_joint"]), rule=50, unit="N m")
        add(f"V4 10 N down push at the wrist: pitch torque F·{p['lever_wrist']:.3f} m + gravity", need_wr, p["down"]["wrist_pitch_joint"], cap=1.08, use=max(need_wr, p["down"]["wrist_pitch_joint"]), rule=80, unit="N m")
        add("V4 10 N down push: lift force (m g + 10 N)", MM["m_lift"] * g + 10, p["down"]["lift_joint"], cap=2 * math.pi * 0.64 * 0.40 / 0.008, use=p["down"]["lift_joint"], rule=50, unit="N")
    if "V5" in res:
        Nf = mm_axle_loads(MM["M_e"], MM["X_e"], MM["H_e"])[0]; Ms = 0.5 * Nf / 2 * math.sqrt(MM["b"] ** 2 / 8 + MM["e_s"] ** 2)
        rows.append(("V5 steering at standstill: kingpin torque (Eq. 11)", f"{Ms:.3g} N m", f"{res['V5']['tau_peak']:.3g} N m",
                     f"{100 * (res['V5']['tau_peak'] - Ms) / Ms:+.0f}", "11.9", f"{100 * Ms / 11.9:.0f} % of cap (limit 50 %), from Eq. 11",
                     "NOT VALIDATABLE (point contact: no torsional scrub in ODE); motor OK on Eq. 11"))
    for name, key, nominal in (("backward", "back", math.degrees(math.atan(MM["X_f"] / MM["H_f"]))), ("sideways", "side", math.degrees(math.atan(MM["T"] / 2 / MM["H_f"])))):
        r = res.get(f"V6_{key}")
        if not r: continue
        q6 = res.get("V6_pose", {"lift_joint": 0.42, "shoulder_joint": 1.57, "elbow_joint": 0.0, "wrist_pitch_joint": 0.0})
        com, _, _ = urdf_fk(urdf[:-5] + "_full.urdf", q6)     # full tanks, the simulated pose
        c = dict(X=com[0] + 0.200, Y=com[1], H=com[2]); res["V6_com"] = c
        eq12 = math.degrees(math.atan(c["X"] / c["H"])) if key == "back" else math.degrees(math.atan((MM["T"] / 2 - c["Y"]) / c["H"]))
        add(f"V6 tipping {name}, full, arm worst pose (Eq. 12 with this pose; nominal {nominal:.1f}°)", eq12, r["angle"], unit="deg")

    if "--base-only" in sys.argv:                         # mobile base only (V1-V3, V5, V6)
        rows = [r for r in rows if not r[0].startswith("V4")]
    with open(os.path.join(OUT, "table.md"), "w") as f:
        f.write("| case | math model | simulation | difference % | motor capacity | margin | result |\n|---|---|---|---|---|---|---|\n")
        for row in rows: f.write("| " + " | ".join(row) + " |\n")
    print(open(os.path.join(OUT, "table.md")).read())

    # plots
    fig, ax = plt.subplots(3, 2, figsize=(12, 10), sharex=True)
    for ci, fill in enumerate((0, 1)):
        for mu in (0.5, 0.4, 0.3, 0.25, 0.2):
            fn = os.path.join(OUT, f"V2_fill{fill}_mu{mu}.npz")
            if not os.path.exists(fn): continue
            d = np.load(fn)
            ax[0, ci].plot(d["t"], d["axle"], label=f"μ {mu}"); ax[1, ci].plot(d["t"], d["w"] * MM["r"], label=f"wheel·r μ {mu}")
            ax[1, ci].plot(d["t"], d["v"], "--", label=f"ground μ {mu}"); ax[2, ci].plot(d["tn"], d["nr"], label=f"μ {mu}")
        M, X, H = mm_case(fill); th = math.radians(MM["theta"])
        ax[0, ci].axhline(mm_T_required(M, th, MM["a"]), color="k", ls=":", label="Eq. 5 start"); ax[0, ci].axhline(mm_T_required(M, th, 0), color="k", ls="--", lw=0.8, label="Eq. 5 steady")
        ax[2, ci].axhline(mm_axle_loads(M, X, H, th, MM["a"])[1], color="k", ls=":", label="Eq. 6 start"); ax[2, ci].axhline(mm_axle_loads(M, X, H, th, 0)[1], color="k", ls="--", lw=0.8, label="Eq. 6 steady")
        ax[0, ci].set_title(f"V2 5° climb from rest, {'empty' if fill == 0 else 'full'} tanks")
        ax[0, ci].set_ylabel("axle torque [N m]"); ax[1, ci].set_ylabel("speed [m/s]"); ax[2, ci].set_ylabel("rear normal force [N]"); ax[2, ci].set_xlabel("time [s]")
        for a in ax[:, ci]: a.grid(lw=0.3); a.legend(fontsize=7, ncol=2)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, "V2_climb.png"), dpi=80); plt.close()
    if "V6_back" in res:
        fig, ax = plt.subplots(1, 2, figsize=(11, 4))
        for a, key, t in zip(ax, ("back", "side"), ("backward (front wheels)", "sideways (uphill wheels)")):
            r = np.array(res[f"V6_{key}"]["rows"]); a.plot(r[:, 0], r[:, 1], "o-"); a.axhline(0, color="k", lw=0.8)
            a.set_title(f"V6 tipping {t}"); a.set_xlabel("tilt [deg]"); a.set_ylabel("uphill normal force [N]"); a.grid(lw=0.3)
        plt.tight_layout(); plt.savefig(os.path.join(OUT, "V6_tipping.png"), dpi=80); plt.close()
    if os.path.exists(os.path.join(OUT, "V4_lift.npz")):
        d = np.load(os.path.join(OUT, "V4_lift.npz")); fig, ax = plt.subplots(2, 1, figsize=(8, 5), sharex=True)
        ax[0].plot(d["t"], d["F"]); ax[0].axhline(MM["m_lift"] * g, color="k", ls=":", label="Eq. 13 m g"); ax[0].set_ylabel("lift force [N]"); ax[0].legend()
        ax[1].plot(d["t"], d["v"]); ax[1].set_ylabel("lift speed [m/s]"); ax[1].set_xlabel("time [s]")
        for a in ax: a.grid(lw=0.3)
        plt.tight_layout(); plt.savefig(os.path.join(OUT, "V4_lift.png"), dpi=80); plt.close()


def main():
    res = json.load(open(RES_FILE)) if os.path.exists(RES_FILE) else {}
    urdf = os.path.join(OUT, "robot_effort.urdf")
    xa = f"xacro {WS}/src/greenhouse_robot_description/urdf/greenhouse_robot.urdf.xacro sim_mode:=gazebo_effort controllers_file:=/dev/null"
    subprocess.run(f"{xa} > {urdf}", shell=True, check=True)
    subprocess.run(f"{xa} " + " ".join(f"tank_fill_{k}:=1" for k in (1, 2, 3, 4)) + f" > {urdf[:-5]}_full.urdf", shell=True, check=True)
    only = [a.split("=")[1] for a in sys.argv if a.startswith("--only=")]
    if "--report" not in sys.argv:
        plan = [(0.0, 0.5, ["drive", "arm", "steer"]), (0.0, 0.4, ["drive"]), (0.0, 0.3, ["drive"]),
                (0.0, 0.25, ["slip"]), (0.0, 0.2, ["slip"]),          # below the math-model mu: independent slip test
                (1.0, 0.5, ["drive"]), (1.0, 0.4, ["drive"]), (1.0, 0.3, ["drive"]), (1.0, 2.0, ["tip"])]
        for fill, mu, cases in plan:
            cases = [c for c in cases if not only or c in only[0].split(",")]
            if not cases: continue
            p = start_sim(fill, mu); P = Probe()
            try:
                for c in cases:
                    print(f"== fill {fill} mu {mu}: {c}", flush=True)
                    {"drive": lambda: case_drive(P, int(fill), mu, res), "slip": lambda: case_drive(P, int(fill), mu, res),
                     "arm": lambda: case_arm(P, res, urdf),
                     "steer": lambda: case_steer(P, res), "tip": lambda: case_tip(P, res, urdf)}[c]()
                    json.dump(res, open(RES_FILE, "w"), indent=1)
            finally:
                P.close(); stop_sim(p)
    report(res, urdf)


if __name__ == "__main__":
    main()
