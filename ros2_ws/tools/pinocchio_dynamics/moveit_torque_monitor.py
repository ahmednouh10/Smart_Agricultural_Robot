#!/usr/bin/env python3
"""MoveIt 2 + Pinocchio torque view: live joint torque and motor load while MoveIt moves the arm, and an OK/OVER verdict
for every planned motion (design: docs/superpowers/specs/2026-11-29-moveit-pinocchio-torque-view-design.md).

  live     /arm_controller/controller_state  reference q, qd, qdd (what the controller executes) -> Pinocchio RNEA (MJCF)
  verdict  /display_planned_path             whole planned trajectory, resampled like the JTC (1 ms) -> peak motor loads
  out      /pinocchio/markers (MarkerArray), /pinocchio/joint_torques (JointState, effort = RNEA + damping),
           /pinocchio/motor_load (Float64MultiArray), session log CSV

Load case (title text): design = |RNEA + damping| + tool force at the worst lever + ASSUMED Coulomb (RULES A2);
tool_force 1.0 (launch default) = the 1 N approach design of the cut-cycle check, 2.0 = worst case,
tool_force:=0 -> motion + friction. 100 % = sizing allowance (50 % of holding / stall).
"""
import csv
import datetime
import math
import os
import sys
from collections import deque

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C                                                    # noqa: E402
from jtc_spline import points_from_msg, resample                      # noqa: E402
from torque_model import ArmTorqueModel                               # noqa: E402

LOG_COLUMNS = (["time", "n", "duration", "speed_pct", "tool_force", "peak_lift", "peak_shoulder", "peak_elbow", "peak_pitch", "over", "ok"]
               + [f"peak_pullout_{n}" for n in C.SHORT[:3]] + [f"q_start_{n}" for n in C.SHORT] + [f"q_goal_{n}" for n in C.SHORT])
STATE_HZ = 50.0                 # arm_controller state_publish_rate (greenhouse_robot_bringup/config/controllers.yaml)
STATE_QUEUE_DEPTH = 200         # 4 s of controller_state: survives the Plan-time verdict computed in the same executor
AXIS = dict(lift=(0, 0, 1), shoulder=(0, 0, 1), elbow=(0, 0, 1), pitch=(0, 1, 0))   # joint axis in the child-link frame (URDF = MJCF)
JC = [(0.0, 0.447, 0.698), (0.835, 0.369, 0.0), (0.0, 0.62, 0.451), (0.8, 0.475, 0.655)]   # Okabe-Ito, report order
BAR = dict(x=0.45, y=-0.55, h=0.6, step=0.12)                         # load bars in the panel frame [m]; h = 100 % allowance
STRIP = dict(x=0.45, y=-0.95, z=1.35, w=0.9, h=0.35)                  # history chart above the bars: w spans history_s, h = 100 %


class MonitorCore:
    """ROS-free logic: live samples + history, per-plan verdicts + session log."""

    def __init__(self, model: ArmTorqueModel, tool_force: float, history_s: float = 8.0, log_path=None, warn=print):
        self.model, self.tool_force, self.history_s, self.log_path, self.warn = model, float(tool_force), history_s, log_path, warn
        self._t, self._load = deque(), deque()
        self.verdicts = []
        self.last = None

    # ---- live
    def on_reference(self, stamp, joint_names, positions, velocities, accelerations):
        idx = {n: i for i, n in enumerate(joint_names)}
        if any(n not in idx for n in C.ARM):
            self.warn(f"controller_state lacks arm joints: {[n for n in C.ARM if n not in idx]}")
            return None
        pick = lambda vals: np.array([vals[idx[n]] for n in C.ARM], dtype=float) if len(vals) == len(joint_names) else np.zeros(4)
        q, qd, qdd = pick(positions), pick(velocities), pick(accelerations)
        s = self.model.sample(q, qd, qdd, self.tool_force)
        self.last = (q, qd, s)
        self._t.append(float(stamp)); self._load.append(s.load.copy())
        while self._t and self._t[-1] - self._t[0] > self.history_s:
            self._t.popleft(); self._load.popleft()
        return s

    @property
    def history(self):
        return dict(t=np.array(self._t), load=np.array(self._load).reshape(-1, 4))

    # ---- per plan
    def on_plan(self, trajectories):
        parts, t_end = [], 0.0
        try:
            for names, pts in trajectories:
                t0 = t_end - (pts[0]["t"] if pts else 0.0)
                shifted = [dict(p, t=p["t"] + t0) for p in pts]
                t, q, qd, qdd = resample(names, shifted)
                if parts:                                             # drop the duplicate joint sample
                    t, q, qd, qdd = t[1:], q[1:], qd[1:], qdd[1:]
                parts.append((t, q, qd, qdd)); t_end = float(t[-1]) if len(t) else t_end
        except ValueError as e:
            self.warn(f"planned trajectory skipped: {e}")
            return None
        if not parts:
            return None
        t, q, qd, qdd = (np.concatenate([p[k] for p in parts]) for k in range(4))
        v = self.model.verdict(t, q, qd, qdd, self.tool_force)
        self.verdicts.append(v)
        self._log(v)
        return v

    def _log(self, v):
        if not self.log_path:
            return
        new = not os.path.exists(self.log_path)
        os.makedirs(os.path.dirname(os.path.abspath(self.log_path)), exist_ok=True)
        with open(self.log_path, "a", newline="") as f:
            w = csv.writer(f)
            if new:
                w.writerow(LOG_COLUMNS)
            w.writerow([datetime.datetime.now().isoformat(timespec="seconds"), len(self.verdicts), f"{v.duration:.3f}", f"{v.speed_pct:.1f}",
                        f"{v.tool_force:g}", *[f"{100 * x:.1f}" for x in v.peak_load], ";".join(v.over), str(v.ok),
                        *[f"{100 * x:.1f}" for x in v.peak_load_pullout], *[f"{x:.4f}" for x in v.q_start], *[f"{x:.4f}" for x in v.q_goal]])

    def summary(self):
        """Session total: N motions, M over the allowance, by which motor."""
        n_over = sum(not v.ok for v in self.verdicts)
        by = {nm: sum(nm in v.over for v in self.verdicts) for nm in C.SHORT}
        tail = ", ".join(f"{nm} {k}" for nm, k in by.items() if k)
        return f"{len(self.verdicts)} motions, {n_over} over the allowance" + (f" ({tail})" if tail else "")


def load_rgba(u):
    u = float(np.clip(u, 0.0, 1.0))
    return (min(1.0, 2 * u), min(1.0, 2 * (1 - u)) * 0.8, 0.1, 0.95)


TOOL_FORCE_DEFAULT = 1.0         # N: the approach design of the cut-cycle check (-1 = design value of results.json = 2 N)


def make_model():
    """The model the live view shows: the cut-cycle design model (spreadsheet link masses + datasheet motor / camera point masses, ASSUMED
    pose-dependent lift guide friction), the same as cycle_check.Checker uses. NOTE: motions are timed by MoveIt's own time
    parameterization here (the cut-cycle check uses DLS timing), so the numbers are a visual aid, not the cut-cycle verdict."""
    return ArmTorqueModel(masses="spreadsheet+motors", guide_friction=True)


def load_case_text(tool_force):
    """Title text of the RViz2 view; no spaces (RViz2 draws them as wide gaps). 1 N = the approach design of the cut-cycle check."""
    if not tool_force:
        return "motion+Coulomb(ASSUMED)(0N_tool_force)"
    name = "approach_design" if abs(tool_force - 1.0) < 1e-9 else "tool_force"
    return f"{tool_force:.1f}N_{name}(ASSUMED)+Coulomb(ASSUMED)"


def build_markers(sample, verdict, history, frames, tool_force):
    """Plain marker dicts (the node converts them). Text without spaces: RViz2 Humble draws a space as a wide gap."""
    mk, P = [], frames["panel"]
    for j, nm in enumerate(C.SHORT):                                   # torque arrows on the joint axes (child-link frames)
        u = float(sample.load[j]); L = 0.05 + 0.25 * math.sqrt(min(1.0, u)); sgn = 1.0 if sample.tau_motion[j] >= 0 else -1.0
        end = tuple(sgn * L * a for a in AXIS[nm])
        mk.append(dict(ns="torque_arrows", id=j, type="ARROW", frame=frames[nm], points=[(0, 0, 0), end], scale=(0.012, 0.024, 0.03), rgba=load_rgba(u)))
        unit = "N" if nm == "lift" else "Nm"
        case = "design" if tool_force else "with_friction"            # the number the load bar uses, next to the motion-only torque
        mk.append(dict(ns="torque_text", id=j, type="TEXT", frame=frames[nm], pose=(end[0], end[1], end[2] + 0.03), scale=(0, 0, 0.028),
                       rgba=(1, 1, 1, 1), text=f"{nm}:motion{sample.tau_motion[j]:+.3f}{unit}|{case}{sample.tau_case[j]:.3f}{unit}"))
        h = max(1e-3, BAR["h"] * u); y = BAR["y"] + BAR["step"] * j           # live load bars
        mk.append(dict(ns="load_bars", id=j, type="CUBE", frame=P, pose=(BAR["x"], y, h / 2), scale=(0.07, 0.07, h), rgba=load_rgba(u)))
        po = f"|pullout(PLACEHOLDER):{100 * sample.load_pullout[j]:.0f}%" if j < 3 else ""
        mk.append(dict(ns="load_text", id=j, type="TEXT", frame=P, pose=(BAR["x"], y, h + 0.04), scale=(0, 0, 0.026), rgba=(1, 1, 1, 1),
                       text=f"{nm}:{100 * u:.0f}%{po}"))
    mk.append(dict(ns="load_bars", id=10, type="CUBE", frame=P, pose=(BAR["x"], BAR["y"] + 1.5 * BAR["step"], BAR["h"]),
                   scale=(0.10, 4 * BAR["step"] + 0.05, 0.003), rgba=(1.0, 0.2, 0.2, 0.6)))
    # history strip (load vs time, last history_s seconds) in the y-z plane of the panel frame
    t, L = history["t"], history["load"]
    if len(t) > 1:
        span = max(t[-1] - t[0], 1e-6)
        for j in range(4):
            pts = [(STRIP["x"], STRIP["y"] + STRIP["w"] * (tk - t[0]) / span, STRIP["z"] + STRIP["h"] * min(L[k, j], 2.0)) for k, tk in enumerate(t)]
            mk.append(dict(ns="history", id=j, type="LINE_STRIP", frame=P, points=pts, scale=(0.006, 0, 0), rgba=JC[j] + (1.0,)))
    mk.append(dict(ns="history", id=10, type="LINE_STRIP", frame=P, scale=(0.004, 0, 0), rgba=(1.0, 0.2, 0.2, 0.8),
                   points=[(STRIP["x"], STRIP["y"], STRIP["z"] + STRIP["h"]), (STRIP["x"], STRIP["y"] + STRIP["w"], STRIP["z"] + STRIP["h"])]))
    mk.append(dict(ns="history_text", id=0, type="TEXT", frame=P, pose=(STRIP["x"], STRIP["y"] + STRIP["w"] / 2, STRIP["z"] - 0.05),
                   scale=(0, 0, 0.026), rgba=(1, 1, 1, 1), text="motor_load_history|lift|shoulder|elbow|pitch|red=100%"))
    if verdict is not None:                                            # per-motion verdict panel
        parts = [f"{C.SHORT[j]}_{100 * verdict.peak_load[j]:.0f}%{'OVER' if C.SHORT[j] in verdict.over else 'OK'}" for j in range(4)]
        txt = (f"last_motion({verdict.duration:.1f}s,speed_{verdict.speed_pct:.0f}%_of_limit):" + "|".join(parts)
               + ("|=>OVER" if not verdict.ok else "|=>ALL_OK"))
        mk.append(dict(ns="verdict", id=0, type="TEXT", frame=P, pose=(STRIP["x"], STRIP["y"] + STRIP["w"] / 2, STRIP["z"] + 2 * STRIP["h"] + 0.17), scale=(0, 0, 0.035),
                       rgba=(1.0, 0.15, 0.15, 1.0) if not verdict.ok else (0.3, 1.0, 0.3, 1.0), text=txt))
    mk.append(dict(ns="title", id=0, type="TEXT", frame=P, pose=(STRIP["x"], STRIP["y"] + STRIP["w"] / 2, STRIP["z"] + 2 * STRIP["h"] + 0.27), scale=(0, 0, 0.04), rgba=(1, 1, 1, 1),
                   text="Pinocchio_RNEA(MJCF)_motor_load:" + load_case_text(tool_force) + "|100%=50%holding/stall"))
    return mk


# ---------------------------------------------------------------- ROS 2 node
def main():
    import rclpy
    import rclpy.executors
    import rclpy.time
    from control_msgs.msg import JointTrajectoryControllerState
    from geometry_msgs.msg import Point
    from moveit_msgs.msg import DisplayTrajectory
    from rclpy.node import Node
    from sensor_msgs.msg import JointState
    from std_msgs.msg import ColorRGBA, Float64MultiArray
    from tf2_ros import Buffer, TransformListener
    from visualization_msgs.msg import Marker, MarkerArray
    import pinocchio as pin

    TYPES = dict(ARROW=Marker.ARROW, CUBE=Marker.CUBE, TEXT=Marker.TEXT_VIEW_FACING, LINE_STRIP=Marker.LINE_STRIP)
    FRAMES = dict(lift="lift_link", shoulder="arm_link1", elbow="arm_link2", pitch="wrist_link", panel="base_footprint")

    class Monitor(Node):
        def __init__(self):
            super().__init__("moveit_torque_monitor")
            self.declare_parameter("tool_force", TOOL_FORCE_DEFAULT)
            self.declare_parameter("history_s", 8.0)
            self.declare_parameter("log_dir", "~/.ros/pinocchio_moveit_sessions")
            self.declare_parameter("rate", 30.0)
            model = make_model()
            F = self.get_parameter("tool_force").value; F = model.F_design if F < 0 else F
            log = os.path.join(os.path.expanduser(self.get_parameter("log_dir").value), datetime.datetime.now().strftime("%Y%m%d-%H%M%S") + ".csv")
            self.core = MonitorCore(model, F, self.get_parameter("history_s").value, log, warn=self.get_logger().warning)
            self.verdict = None; self.tcp_checked = False
            self.tfb = Buffer(); self.tfl = TransformListener(self.tfb, self)
            self.pub_m = self.create_publisher(MarkerArray, "/pinocchio/markers", 10)
            self.pub_js = self.create_publisher(JointState, "/pinocchio/joint_torques", 10)
            self.pub_u = self.create_publisher(Float64MultiArray, "/pinocchio/motor_load", 10)
            self.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", self.on_state, STATE_QUEUE_DEPTH)
            self.create_subscription(DisplayTrajectory, "/display_planned_path", self.on_plan, 10)
            self.create_timer(1.0 / self.get_parameter("rate").value, self.publish)
            self.get_logger().info(f"Pinocchio {pin.__version__} on {C.MJCF}; load case {load_case_text(F)}; session log {log}")

        def on_state(self, msg):
            r = msg.reference
            stamp = msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec
            if self.core.on_reference(stamp, list(msg.joint_names), list(r.positions), list(r.velocities), list(r.accelerations)) and not self.tcp_checked:
                self.check_tcp()

        def check_tcp(self):
            q, qd, _ = self.core.last
            if np.abs(qd).max() > 1e-6:
                return
            try:
                tf = self.tfb.lookup_transform("base_link", "tcp", rclpy.time.Time())
            except Exception:
                return
            m, d = self.core.model.model, self.core.model.data
            pin.framesForwardKinematics(m, d, q)
            p = (d.oMf[m.getFrameId("base_link")].inverse() * d.oMf[m.getFrameId("tcp")]).translation
            tt = tf.transform.translation; err = float(np.linalg.norm(p - np.array([tt.x, tt.y, tt.z])))
            (self.get_logger().warning if err > 1e-4 else self.get_logger().info)(f"TCP check Pinocchio(MJCF) vs TF(URDF): {1e3 * err:.4f} mm")
            self.tcp_checked = True

        def on_plan(self, msg):
            segs = [(list(rt.joint_trajectory.joint_names), points_from_msg(rt.joint_trajectory)) for rt in msg.trajectory]
            v = self.core.on_plan(segs)
            if v is not None:
                self.verdict = v
                (self.get_logger().warning if not v.ok else self.get_logger().info)(
                    f"motion {len(self.core.verdicts)}: {v.duration:.2f} s, speed {v.speed_pct:.0f} % of limit, peak load "
                    + ", ".join(f"{C.SHORT[j]} {100 * v.peak_load[j]:.0f} %" for j in range(4)) + (f" -> OVER: {', '.join(v.over)}" if v.over else " -> OK"))

        def publish(self):
            if self.core.last is None:
                return
            q, qd, s = self.core.last; now = self.get_clock().now().to_msg()
            js = JointState(); js.header.stamp = now; js.name = list(C.ARM)
            js.position, js.velocity, js.effort = q.tolist(), qd.tolist(), s.tau_motion.tolist()
            self.pub_js.publish(js); self.pub_u.publish(Float64MultiArray(data=s.load.tolist()))
            arr = MarkerArray()
            for d in build_markers(s, self.verdict, self.core.history, FRAMES, self.core.tool_force):
                m = Marker(); m.header.stamp = now; m.header.frame_id = d["frame"]; m.ns = d["ns"]; m.id = d["id"]
                m.type = TYPES[d["type"]]; m.action = Marker.ADD; m.frame_locked = True; m.pose.orientation.w = 1.0
                m.scale.x, m.scale.y, m.scale.z = (float(v) for v in d["scale"])
                m.color = ColorRGBA(r=float(d["rgba"][0]), g=float(d["rgba"][1]), b=float(d["rgba"][2]), a=float(d["rgba"][3]))
                if "pose" in d:
                    m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in d["pose"])
                if "points" in d:
                    m.points = [Point(x=float(a), y=float(b), z=float(c)) for a, b, c in d["points"]]
                if "text" in d:
                    m.text = d["text"]
                arr.markers.append(m)
            self.pub_m.publish(arr)

    rclpy.init()
    node = Monitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        print(f"session: {node.core.summary()}; log {node.core.log_path}", flush=True)
        try:
            node.destroy_node()
        except KeyboardInterrupt:
            pass
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
