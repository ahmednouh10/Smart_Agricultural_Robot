"""a5_event_logger: records one run of the A5 simulation into <run_dir>/events.jsonl (one JSON object per line) for tools/a5_sim/analyze_a5.py.

It is a RECORDER (subscriptions and read-only service calls). It never commands anything. Every line has t_sim (node clock, use_sim_time) and
t_wall (system time); `src` names the source:
  meta        run header (parameters)
  bt          /bt/events of the BT executor: StationReady, look_arrived, look_done, align_start/end, verify_start/end, jaws_through,
              shear_close_cmd, acm_relaxed/acm_restored, servo_paused, arm_motion_done, blacklist, window_done, node_failure, ...
  bt_status   /bt/status operator prompts
  gateway     /a5_sim/gateway_events (GROUND TRUTH STAND-IN calls: next_target, look_pose, refine, verify, blacklist, requeue, inspect)
  servo_call  /a5_sim/servo_calls (servo_proxy: every start/stop/pause/unpause call with its answer)
  action      goal status of MoveArm, FollowJointTrajectory, ExecuteTrajectory, MoveGroup, blade, aligner, DriveSegment, InspectWindow
              (new goal with its accept stamp, every status change) = the goal SENDERS' footprint
  servo_out   a message on /arm_controller/joint_trajectory (Servo output)
  graph       every 5 s: node names and the nodes that own an action client for FollowJointTrajectory / ExecuteTrajectory
  safety      /safety/status on change
  clock       1 Hz (t_sim, t_wall) for the real-time factor
  gt, js, tcp, cmd_vel, leaf   ground-truth base pose 10 Hz, arm joints 20 Hz, TCP in the world 20 Hz, /cmd_vel 10 Hz, leaf z on change
  acm         every 5 s: the planning-scene ACM entries that are open against <octomap>
  rosout      WARN and above of the A5 nodes, plus any "forbidden" line (a motion goal from onHalted = halt violation)
  thermal     every 5 s: k10temp CPU temperature
  ready       first time each server / service of the launch answered (seconds since the logger started)
"""
from __future__ import annotations

import json
import os
import threading
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Log
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.serialization import deserialize_message
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import JointState
from control_msgs.msg import JointTrajectoryControllerState
from std_msgs.msg import String
from trajectory_msgs.msg import JointTrajectory
from geometry_msgs.msg import Twist

ACTIONS = ("/arm_commander/move_arm", "/arm_controller/follow_joint_trajectory", "/execute_trajectory", "/move_action",
           "/blade_controller/gripper_cmd", "/standoff_aligner/align", "/row_drive/drive_segment", "/perception/inspect_window")
ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint", "right_blade_joint")
A5_NODES = ("bt_executor", "move_arm_server", "standoff_aligner", "row_drive", "gt_perception_gateway", "sim_hw_status", "servo_node",
            "servo_proxy", "move_group", "twist_mux")


# ------------------------------------------------------------------------------------------------------------------ pure helpers
def octomap_open_entries(acm, name="<octomap>"):
    """Names that the ACM allows to collide with `name`. acm: moveit_msgs/AllowedCollisionMatrix-like (entry_names, entry_values[].enabled)."""
    if name not in acm.entry_names:
        return []
    i = list(acm.entry_names).index(name)
    return [n for j, n in enumerate(acm.entry_names) if j != i and acm.entry_values[i].enabled[j]]


def cpu_temp_c():
    """k10temp temperature [C] or None."""
    try:
        base = "/sys/class/hwmon"
        for d in sorted(os.listdir(base)):
            if open(os.path.join(base, d, "name")).read().strip() == "k10temp":
                return int(open(os.path.join(base, d, "temp1_input")).read()) / 1000.0
    except (OSError, ValueError):
        pass
    return None


def goal_key(status):
    return bytes(status.goal_info.goal_id.uuid).hex()[:8]


def keep_rosout(name, level, msg):
    """Which /rosout lines are recorded: WARN+ of the A5 nodes, and every 'forbidden' (halt violation) line."""
    if "forbidden" in msg and "onHalted" in msg:
        return True
    return level >= 30 and any(n in name for n in A5_NODES)


class JsonlWriter:
    def __init__(self, path):
        os.makedirs(os.path.dirname(path), exist_ok=True)
        self._f = open(path, "a", buffering=1)
        self._lock = threading.Lock()

    def write(self, rec):
        with self._lock:
            self._f.write(json.dumps(rec, default=float, separators=(",", ":")) + "\n")

    def close(self):
        with self._lock:
            self._f.close()


# ------------------------------------------------------------------------------------------------------------------ node
class EventLogger(Node):
    def __init__(self, writer=None, **kwargs):
        super().__init__("a5_event_logger", **kwargs)
        d = self.declare_parameter
        d("run_dir", os.path.expanduser("~/.ros/a5_runs/manual"))
        d("run_name", "manual")
        d("manifest_path", "")
        d("meta", "")
        gp = lambda n: self.get_parameter(n).value
        self.run_dir = os.path.expanduser(gp("run_dir"))
        self.w = writer if writer is not None else JsonlWriter(os.path.join(self.run_dir, "events.jsonl"))
        self._wall = Clock(clock_type=ClockType.SYSTEM_TIME)
        self._t0_wall = self._wall.now().nanoseconds * 1e-9
        self._seen_goals = {}                    # (action, goal) -> last status
        self._last_safety = None
        self._last_clock_log = -1e9
        self._gt_n = 0
        self._gt_dec = max(1, int(self.declare_parameter("gt_decimation", 100).value))
        self._js_t = self._cmd_t = -1e9
        self._leaf_z = {}
        self._gt = None
        self._ready = {}                         # name -> done
        self._acm_pending = False
        self.rec("meta", run_name=gp("run_name"), run_dir=self.run_dir, meta=gp("meta"), start_wall=self._t0_wall)

        be = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        rel = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=200, reliability=ReliabilityPolicy.RELIABLE)
        tl = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, "/bt/events", self._on_bt, rel)
        self.create_subscription(String, "/bt/status", lambda m: self.rec("bt_status", text=m.data), rel)
        self.create_subscription(String, "/a5_sim/gateway_events", lambda m: self._copy("gateway", m), rel)
        self.create_subscription(String, "/a5_sim/servo_calls", lambda m: self._copy("servo_call", m), rel)
        for a in ACTIONS:
            self.create_subscription(GoalStatusArray, f"{a}/_action/status", lambda m, a=a: self._on_status(a, m), tl)
        self.create_subscription(JointTrajectory, "/arm_controller/joint_trajectory", lambda m: self.rec("servo_out", n=len(m.points)), be)
        self.create_subscription(ClockMsg, "/clock", self._on_clock, be)
        self.create_subscription(Odometry, "/ground_truth", self._on_gt, be, raw=True)
        self.create_subscription(JointState, "/joint_states", self._on_js, qos_profile_sensor_data)
        # JTC tracking error per joint (live run p3a_try12: goal_time_tolerance aborts after fast transits): 20 Hz record
        self._jtc_t = -1e9
        self.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state", self._on_jtc, qos_profile_sensor_data)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, be)
        self.create_subscription(Log, "/rosout", self._on_rosout, rel)
        try:
            from greenhouse_interfaces.msg import SafetyStatus
            self.create_subscription(SafetyStatus, "/safety/status", self._on_safety, be)
        except ImportError:
            pass
        try:
            from mujoco_ros2_control_msgs.msg import FreeJointStateArray
            self.create_subscription(FreeJointStateArray, "/leaf_states", self._on_leaves, be)
        except ImportError:
            self.rec("meta", warning="mujoco_ros2_control_msgs missing: no leaf records")
        try:
            import tf2_ros
            self._tf = tf2_ros.Buffer()
            self._tfl = tf2_ros.TransformListener(self._tf, self)
            self.create_timer(0.05, self._sample_tcp)
        except ImportError:
            self._tf = None
        self.create_timer(5.0, self._graph, clock=self._wall)
        self.create_timer(5.0, self._thermal, clock=self._wall)
        self.create_timer(5.0, self._poll_acm, clock=self._wall)
        self.create_timer(1.0, self._probe_ready, clock=self._wall)
        self._setup_probes()
        self.get_logger().info(f"a5_event_logger: recording to {self.run_dir}/events.jsonl")

    # -- record
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def rec(self, src, **kw):
        # payload keys that collide with the record's own keys are kept with an 'ev_' prefix (BT events carry their own t_wall)
        kw = {("ev_" + k if k in ("src", "t_sim", "t_wall") else k): v for k, v in kw.items()}
        self.w.write(dict(src=src, t_sim=round(self.now(), 4), t_wall=round(self._wall.now().nanoseconds * 1e-9, 3), **kw))

    def _copy(self, src, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            d = dict(raw=m.data)
        d.pop("src", None)
        self.rec(src, **d)

    # -- callbacks
    def _on_bt(self, m):
        try:
            d = json.loads(m.data)
        except ValueError:
            d = dict(raw=m.data)
        self.rec("bt", **d)

    def _on_status(self, action, msg):
        for s in msg.status_list:
            k = (action, goal_key(s))
            if self._seen_goals.get(k) != s.status:
                self.rec("action", action=action, goal=k[1], status=int(s.status), prev=self._seen_goals.get(k),
                         accept_stamp=s.goal_info.stamp.sec + 1e-9 * s.goal_info.stamp.nanosec)
                self._seen_goals[k] = s.status

    def _on_clock(self, m):
        t = m.clock.sec + 1e-9 * m.clock.nanosec
        if t - self._last_clock_log >= 1.0:
            self._last_clock_log = t
            self.rec("clock", clock=t)

    def _on_gt(self, raw):
        self._gt_n += 1
        if self._gt_n % self._gt_dec:          # 10 Hz record (parameter gt_decimation: 100 for 1 kHz input, 10 for the relay)
            return
        m = deserialize_message(raw, Odometry)
        p, o, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear
        yaw = float(np.arctan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z)))
        self._gt = (np.array([p.x, p.y, p.z]), np.array([o.w, o.x, o.y, o.z]))
        self.rec("gt", x=p.x, y=p.y, z=p.z, yaw=yaw, v=float(np.hypot(v.x, v.y)), q=[o.w, o.x, o.y, o.z])

    def _on_jtc(self, m):
        t = self.now()
        if t - self._jtc_t < 0.05:
            return
        self._jtc_t = t
        self.rec("jtc", names=list(m.joint_names), ref=[round(v, 5) for v in m.reference.positions],
                 err=[round(v, 5) for v in m.error.positions], vel=[round(v, 4) for v in m.feedback.velocities])

    def _on_js(self, m):
        t = self.now()
        if t - self._js_t < 0.05:
            return
        self._js_t = t
        try:
            idx = [m.name.index(j) for j in ARM]
        except ValueError:
            return
        self.rec("js", q=[m.position[i] for i in idx], qd=[m.velocity[i] for i in idx] if m.velocity else [])

    def _on_cmd(self, m):
        t = self.now()
        if t - self._cmd_t < 0.1:
            return
        self._cmd_t = t
        self.rec("cmd_vel", vx=m.linear.x, wz=m.angular.z)

    def _on_rosout(self, m):
        if keep_rosout(m.name, m.level, m.msg):
            self.rec("rosout", name=m.name, level=int(m.level), msg=m.msg[:400])

    def _on_safety(self, m):
        key = (m.healthy, m.estop, m.enabled, m.homing, m.position_valid_arm, m.position_valid_steer, m.fault, m.controllers_ok, m.clock_ok, m.reason)
        if key != self._last_safety:
            self._last_safety = key
            self.rec("safety", healthy=m.healthy, estop=m.estop, enabled=m.enabled, homing=m.homing, pv_arm=m.position_valid_arm,
                     pv_steer=m.position_valid_steer, fault=m.fault, controllers_ok=m.controllers_ok, clock_ok=m.clock_ok, reason=m.reason)

    def _on_leaves(self, msg):
        for f in msg.free_joints:
            z = f.pose.pose.position.z
            if abs(z - self._leaf_z.get(f.name, 1e9)) > 0.001:
                self._leaf_z[f.name] = z
                self.rec("leaf", name=f.name, z=z)

    def _sample_tcp(self):
        if self._tf is None or self._gt is None:
            return
        try:
            from rclpy.time import Time
            tf = self._tf.lookup_transform("base_link", "tcp", Time())
        except Exception:      # noqa: BLE001  (not available yet)
            return
        t = tf.transform.translation
        pb, q = self._gt
        w, x, y, z = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                      [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                      [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
        pw = pb + R @ np.array([t.x, t.y, t.z])
        self.rec("tcp", p=[float(v) for v in pw])

    def _graph(self):
        names = self.get_node_names_and_namespaces()
        full = sorted((ns.rstrip("/") + "/" + n) for n, ns in names)
        fjt, et = [], []
        for n, ns in names:
            if n == self.get_name():
                continue
            try:
                cl = self.get_client_names_and_types_by_node(n, ns)
            except Exception:      # noqa: BLE001
                continue
            f = ns.rstrip("/") + "/" + n
            for name, _ in cl:
                if name == "/arm_controller/follow_joint_trajectory/_action/send_goal":
                    fjt.append(f)
                if name == "/execute_trajectory/_action/send_goal":
                    et.append(f)
        self.rec("graph", nodes=full, fjt_clients=sorted(fjt), execute_trajectory_clients=sorted(et))

    def _thermal(self):
        t = cpu_temp_c()
        if t is not None:
            self.rec("thermal", cpu_c=t)

    def _poll_acm(self):
        if self._acm_pending:
            return
        try:
            from moveit_msgs.msg import PlanningSceneComponents
            from moveit_msgs.srv import GetPlanningScene
        except ImportError:
            return
        if not hasattr(self, "_acm_cli"):
            self._acm_cli = self.create_client(GetPlanningScene, "/get_planning_scene")
        if not self._acm_cli.service_is_ready():
            return
        req = GetPlanningScene.Request()
        req.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
        self._acm_pending = True

        def done(f):
            self._acm_pending = False
            try:
                acm = f.result().scene.allowed_collision_matrix
                self.rec("acm", octomap_open=octomap_open_entries(acm), has_octomap="<octomap>" in acm.entry_names)
            except Exception as exc:     # noqa: BLE001
                self.rec("acm", error=repr(exc))
        self._acm_cli.call_async(req).add_done_callback(done)

    # -- readiness of the launch (A5-P3 a1: every server answers within 60 s)
    def _setup_probes(self):
        from greenhouse_interfaces.action import AlignAtStandoff, DriveSegment, InspectWindow, MoveArm
        from greenhouse_interfaces.srv import Blacklist, GetLookPose, NextTarget, RefineCutPoint, RequeueBlacklisted
        from std_srvs.srv import Trigger
        self._probes = {}
        for name, typ in (("/arm_commander/move_arm", MoveArm), ("/standoff_aligner/align", AlignAtStandoff),
                          ("/row_drive/drive_segment", DriveSegment), ("/perception/inspect_window", InspectWindow)):
            self._probes[name] = ActionClient(self, typ, name).server_is_ready
        for name, typ in (("/perception/next_target", NextTarget), ("/perception/blacklist", Blacklist),
                          ("/perception/requeue_blacklisted", RequeueBlacklisted), ("/perception/get_look_pose", GetLookPose),
                          ("/perception/refine_cut_point", RefineCutPoint), ("/perception/ready", Trigger), ("/servo_node/pause_servo", Trigger),
                          ("/servo_node/unpause_servo", Trigger)):
            self._probes[name] = self.create_client(typ, name).service_is_ready
        try:
            from moveit_msgs.action import MoveGroup
            self._probes["/move_action"] = ActionClient(self, MoveGroup, "/move_action").server_is_ready
            from control_msgs.action import FollowJointTrajectory, GripperCommand
            self._probes["/arm_controller/follow_joint_trajectory"] = ActionClient(
                self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory").server_is_ready
            self._probes["/blade_controller/gripper_cmd"] = ActionClient(self, GripperCommand, "/blade_controller/gripper_cmd").server_is_ready
        except ImportError:
            pass

    def _probe_ready(self):
        for name, fn in self._probes.items():
            if not self._ready.get(name) and fn():
                self._ready[name] = True
                self.rec("ready", name=name, since_start_s=round(self._wall.now().nanoseconds * 1e-9 - self._t0_wall, 2))


def main(args=None):
    rclpy.init(args=args)
    node = EventLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.rec("meta", ended=True)
            node.w.close()
        except Exception:      # noqa: BLE001
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
