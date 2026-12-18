"""GROUND TRUTH STAND-IN gateway (A5-P3 (ii)): the perception services of greenhouse_interfaces answered from the aisle manifest and the
measured base pose. NOT perception, NOT evidence for the perception stack. Logic: gateway_core.py (mirrors tools/mujoco_mission/mission.py,
manifest mode).

Serves (names and types exactly as greenhouse_interfaces):
  /perception/next_target          NextTarget          /perception/blacklist           Blacklist
  /perception/requeue_blacklisted  RequeueBlacklisted  /perception/get_look_pose       GetLookPose
  /perception/refine_cut_point     RefineCutPoint      /perception/inspect_window      InspectWindow (action)
Publishes  /perception/petiole_target (PointStamped, base_link) = ground-truth cut point + Gaussian noise (sigma_m, seed) at 10 Hz while a
leaf is active (set by a successful CLOSEUP / BACKUP refine, cleared by VERIFY_DETACHED, Blacklist or a new target) and
/a5_sim/gateway_events (std_msgs/String, JSON lines) for the event logger.
Inputs: /ground_truth (nav_msgs/Odometry, base_link pose in world), /leaf_states (mujoco_ros2_control_msgs/FreeJointStateArray, measurement
only: a leaf is "detached" when its z fell by >= fall_m, as mission.py decides "cut").
"""
from __future__ import annotations

import json
import math
import os
import threading
import time

import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
from std_srvs.srv import Trigger

from greenhouse_arm_commander.kinematics import ArmKinematics
from greenhouse_interfaces.action import InspectWindow
from greenhouse_interfaces.msg import CutTarget
from greenhouse_interfaces.srv import Blacklist, GetLookPose, NextTarget, RefineCutPoint, RequeueBlacklisted

from . import gateway_core as gc

RC = RefineCutPoint.Response


class GtPerceptionGateway(Node):
    def __init__(self, **kwargs):
        super().__init__("gt_perception_gateway", **kwargs)
        d = self.declare_parameter
        d("manifest_path", "")
        d("urdf_file", "")
        d("robot_description", "")
        d("config_file", "")
        d("sigma_m", 0.0003)                 # S's design value: 0.3 mm (RULES A5-P3)
        d("seed", 1)
        d("petiole_rate_hz", 10.0)
        d("manifest_wait_s", 60.0)
        d("b8_min_m", 0.026)
        d("coarse_match_m", 0.05)
        d("verify_wait_s", 1.0)
        d("ground_truth_topic", "/ground_truth")
        d("leaf_states_topic", "/leaf_states")
        d("log_prefix", "")
        d("gt_decimation", 10)               # keep 1 of N /ground_truth messages: 10 for the raw 1 kHz topic, 1 for the 100 Hz relay
        gp = lambda n: self.get_parameter(n).value

        cfg = gc.GatewayConfig()
        if gp("config_file"):
            raw = yaml.safe_load(open(gp("config_file"))) or {}
            raw = raw.get("gt_perception_gateway", {}).get("ros__parameters", raw)
            for k, v in raw.items():
                if hasattr(cfg, k):
                    setattr(cfg, k, tuple(v) if isinstance(v, list) else v)
        self.cfg = cfg
        urdf = gp("robot_description") or (open(gp("urdf_file")).read() if gp("urdf_file") else "")
        if not urdf:
            raise RuntimeError("gt_perception_gateway: set robot_description or urdf_file")
        self.kin = ArmKinematics(urdf)
        self.planner = gc.Planner(self.kin, cfg)
        self.areas = self._wait_manifest(gp("manifest_path"), float(gp("manifest_wait_s")))
        self.leaf_sides = {lf.id: lf.side for a in self.areas for lf in a.leaves}
        self.leaf_by_id = {lf.id: lf for a in self.areas for lf in a.leaves}
        self.state = gc.GatewayState()
        self.rng = np.random.default_rng(int(gp("seed")))
        self._lock = threading.Lock()
        self._base = None
        self._gt_n = 0
        self._gt_dec = max(1, int(gp("gt_decimation")))
        self._z0, self._z = {}, {}

        self._cb = ReentrantCallbackGroup()
        be = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, gp("ground_truth_topic"), self._on_gt, be, callback_group=self._cb, raw=True)
        try:
            from mujoco_ros2_control_msgs.msg import FreeJointStateArray
            self.create_subscription(FreeJointStateArray, gp("leaf_states_topic"), self._on_leaves, be, callback_group=self._cb)
        except ImportError:
            self.get_logger().error("mujoco_ros2_control_msgs not found: /leaf_states unavailable, VERIFY_DETACHED will always report STILL_ATTACHED")
        self._pub_target = self.create_publisher(PointStamped, "/perception/petiole_target", 10)
        self._pub_ev = self.create_publisher(String, "/a5_sim/gateway_events", QoSProfile(depth=200, reliability=ReliabilityPolicy.RELIABLE))
        self.create_service(NextTarget, "/perception/next_target", self._srv_next, callback_group=self._cb)
        self.create_service(Blacklist, "/perception/blacklist", self._srv_blacklist, callback_group=self._cb)
        self.create_service(RequeueBlacklisted, "/perception/requeue_blacklisted", self._srv_requeue, callback_group=self._cb)
        self.create_service(GetLookPose, "/perception/get_look_pose", self._srv_look, callback_group=self._cb)
        self.create_service(RefineCutPoint, "/perception/refine_cut_point", self._srv_refine, callback_group=self._cb)
        self.create_service(Trigger, "/perception/ready", self._srv_ready, callback_group=self._cb)
        self._action = ActionServer(self, InspectWindow, "/perception/inspect_window", execute_callback=self._exec_inspect,
                                    goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT,
                                    callback_group=self._cb)
        self.create_timer(1.0 / float(gp("petiole_rate_hz")), self._publish_target, callback_group=self._cb)
        self.get_logger().warn(
            f"{gc.LABEL}: perception services answered from the manifest + /ground_truth + /leaf_states; "
            f"{len(self.leaf_by_id)} leaves in {len(self.areas)} areas, levels {self.planner.levels}, "
            f"petiole_target noise sigma {float(gp('sigma_m')) * 1e3:.2f} mm seed {int(gp('seed'))}")

    # ------------------------------------------------------------------------------------------------------------------ inputs
    def _wait_manifest(self, path, wait_s):
        t_end = time.monotonic() + wait_s
        while not (path and os.path.isfile(path)):
            if time.monotonic() > t_end:
                raise RuntimeError(f"manifest {path!r} not found after {wait_s:.0f} s (generated by mission_sim.launch.py)")
            time.sleep(0.5)
        time.sleep(0.2)      # the launch writes it in one go; give a possible partial write time to finish
        return gc.load_manifest(path)

    def _on_gt(self, raw):
        self._gt_n += 1
        if self._gt_n % self._gt_dec:            # -> 100 Hz, as mission.py (parameter gt_decimation)
            return
        m = deserialize_message(raw, Odometry)
        p, o = m.pose.pose.position, m.pose.pose.orientation
        with self._lock:
            self._base = dict(p=np.array([p.x, p.y, p.z]), quat=np.array([o.w, o.x, o.y, o.z]), t=self._now())

    def _on_leaves(self, msg):
        with self._lock:
            for f in msg.free_joints:
                z = f.pose.pose.position.z
                self._z0.setdefault(f.name, z)
                self._z[f.name] = z

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def base(self):
        with self._lock:
            return None if self._base is None else dict(self._base)

    def detached_ids(self):
        with self._lock:
            return {lid for lid, lf in self.leaf_by_id.items()
                    if lf.leaf_body in self._z0 and self._z0[lf.leaf_body] - self._z.get(lf.leaf_body, self._z0[lf.leaf_body]) >= self.cfg.fall_m}

    def _event(self, kind, **kw):
        m = String()
        m.data = json.dumps(dict(t=round(self._now(), 4), src="gt_perception_gateway", label=gc.LABEL, kind=kind, **kw), default=float)
        self._pub_ev.publish(m)

    def _scene_context(self):
        """(base, area, plans, skipped) at this instant, or (base|None, None, {}, []) when the robot is not at a station."""
        base = self.base()
        if base is None:
            return None, None, {}, []
        area = gc.nearest_area(self.areas, base, self.cfg.area_tolerance_m)
        if area is None:
            return base, None, {}, []
        plans, skipped = self.planner.plans(area, base)
        return base, area, plans, skipped

    # ------------------------------------------------------------------------------------------------------------------ messages
    def _pose_msg(self, plan: gc.Plan, point_bl=None):
        ps = PoseStamped()
        ps.header.frame_id = "base_footprint"
        ps.header.stamp = self.get_clock().now().to_msg()
        p = (plan.cut_bl if point_bl is None else point_bl) + self.kin.bf_bl
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in p)
        q = gc.R_to_quat(gc.pose_frame(plan.approach, self._petiole_dir_bl(plan)))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = (float(v) for v in q)
        return ps

    def _petiole_dir_bl(self, plan):
        base = self.base()
        return gc.quat_R(*base["quat"]).T @ plan.leaf.petiole_dir_world

    # ------------------------------------------------------------------------------------------------------------------ services
    def _srv_next(self, req, res):
        base, area, plans, skipped = self._scene_context()
        res.found = False
        if base is None:
            res.message = f"{gc.LABEL}: no /ground_truth yet"
            return res
        if area is None:
            res.message = f"{gc.LABEL}: the robot is not within {self.cfg.area_tolerance_m} m of a station stop pose"
            return res
        if req.band_height_m > 0 and abs(req.band_height_m - self.cfg.z_step) > 1e-6:
            self.get_logger().warn(f"NextTarget band_height_m {req.band_height_m} != gateway z_step {self.cfg.z_step}: windows follow the gateway config",
                                   throttle_duration_sec=30.0)
        lf = gc.select_next(plans, area.leaves, self.state, area.index, req.side.lower(), int(req.z_level), self.detached_ids())
        if lf is None:
            res.message = f"{gc.LABEL}: no actionable leaf (area {area.index}, side '{req.side}', level {req.z_level})"
            self._event("next_target", found=False, area=area.index, side=req.side, z_level=int(req.z_level))
            return res
        pl = plans[lf.id]
        t = CutTarget()
        t.leaf_id, t.side = lf.id, lf.side
        t.coarse_cut = self._pose_msg(pl)
        t.confidence = 1.0
        t.lift_z_m = float(pl.lift)
        t.classes = [lf.photo_class]
        res.found, res.target, res.message = True, t, f"{gc.LABEL}: {lf.id}"
        self._event("next_target", found=True, leaf=lf.id, area=area.index, side=lf.side, z_level=int(req.z_level), level=pl.level,
                    lift=float(pl.lift), retry=bool(req.z_level < 0), stem_xy=[float(v) for v in lf.stem_xy])
        return res

    def _srv_blacklist(self, req, res):
        base, area, _, _ = self._scene_context()
        idx = area.index if area is not None else (self.leaf_by_id[req.leaf_id].area if req.leaf_id in self.leaf_by_id else 0)
        self.state.blacklist(idx, req.leaf_id, req.reason)
        res.success = True
        self._event("blacklist", leaf=req.leaf_id, reason=req.reason, area=idx)
        return res

    def _srv_ready(self, _req, res):
        """Camera check before every drive; this stand-in has no camera: ready = its position input is alive (younger than 1 s)."""
        b = self.base()
        res.success = b is not None and self._now() - b["t"] < 1.0
        res.message = "input alive" if res.success else "no position input"
        self._event("ready_check", ok=bool(res.success))
        return res

    def _srv_requeue(self, req, res):
        base, area, _, _ = self._scene_context()
        res.n_requeued = 0
        if area is not None:
            res.n_requeued = self.state.requeue(area.index, req.side.lower(), self.leaf_sides)
        self._event("requeue", n=int(res.n_requeued), side=req.side)
        return res

    def _srv_look(self, req, res):
        base, area, plans, _ = self._scene_context()
        pl = plans.get(req.leaf_id)
        res.success = False
        if pl is None:
            res.message = f"{gc.LABEL}: leaf {req.leaf_id!r} has no plan (not at its station, skipped or unknown)"
            return res
        backup = req.mode == GetLookPose.Request.BACKUP
        lp = self.planner.look_pose(pl, backup=backup)
        if lp is None:
            res.message = f"{gc.LABEL}: no feasible look pose for {req.leaf_id}"
            self._event("look_pose", leaf=req.leaf_id, ok=False, backup=backup)
            return res
        q, tcp, d = lp
        res.success, res.joint_goal, res.pitch = True, [float(v) for v in q], float(pl.pitch)
        ps = self._pose_msg(pl, tcp)
        res.tcp_pose = ps
        res.message = f"{gc.LABEL}: pull-back {d:.3f} m horizontal from the pre-cut TCP, pitch {math.degrees(pl.pitch):.0f} deg"
        self._event("look_pose", leaf=req.leaf_id, ok=True, backup=backup, pullback_m=d, q=[float(v) for v in q])
        return res

    def _srv_refine(self, req, res):
        base, area, plans, _ = self._scene_context()
        res.success, res.detached = False, False
        lid = req.leaf_id
        if req.mode == RefineCutPoint.Request.VERIFY_DETACHED:
            if self.state.active == lid:
                self.state.active = None
            res.detached = self._wait_detached(lid, float(self.get_parameter("verify_wait_s").value))
            if res.detached:
                self.state.cut.add(lid)
                res.success, res.reason, res.message = True, RC.OK, f"{gc.LABEL}: {lid} detached (leaf z fell >= {self.cfg.fall_m} m)"
            else:
                res.reason, res.message = RC.STILL_ATTACHED, f"{gc.LABEL}: {lid} still attached"
            self._event("verify", leaf=lid, detached=bool(res.detached))
            return res
        pl = plans.get(lid)
        if base is None or pl is None:
            res.reason, res.message = RC.PETIOLE_NOT_FOUND, f"{gc.LABEL}: leaf {lid!r} unknown at this station"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason))
            return res
        c = req.coarse_cut.pose.position
        cb = np.array([c.x, c.y, c.z]) - self.kin.bf_bl
        if float(np.linalg.norm(cb - pl.cut_bl)) > float(self.get_parameter("coarse_match_m").value):
            res.reason, res.message = RC.WRONG_LEAF, f"{gc.LABEL}: coarse cut point is {1e3 * np.linalg.norm(cb - pl.cut_bl):.0f} mm from {lid}"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason))
            return res
        clearance = float(np.linalg.norm(pl.leaf.cut_world[:2] - pl.leaf.stem_xy))
        if clearance < float(self.get_parameter("b8_min_m").value):
            res.reason, res.message = RC.WINDOW_OR_B8_VIOLATION, f"{gc.LABEL}: jaw-stem clearance {clearance * 1e3:.1f} mm < B8"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason), clearance=clearance)
            return res
        res.success, res.reason = True, RC.OK
        res.cut_point = self._pose_msg(pl)
        res.confidence = 1.0
        res.expected_error_m = float(self.get_parameter("sigma_m").value)
        res.clearance_m = clearance
        res.cam_depth_m = 0.25 if req.mode == RefineCutPoint.Request.CLOSEUP else 0.30
        res.petiole_inliers = 0
        res.frame_stamp = self.get_clock().now().to_msg()
        res.message = f"{gc.LABEL}: ground-truth cut point of {lid}"
        self.state.active = lid
        self._event("refine", leaf=lid, ok=True, mode=int(req.mode), clearance=clearance)
        return res

    def _wait_detached(self, lid, wait_s):
        t_end = self._now() + wait_s
        wall_end = time.monotonic() + 5.0 * wait_s + 1.0
        while True:
            if lid in self.detached_ids():
                return True
            if self._now() >= t_end or time.monotonic() > wall_end:
                return False
            time.sleep(0.02)

    # ------------------------------------------------------------------------------------------------------------------ action
    def _exec_inspect(self, gh):
        goal = gh.request
        res = InspectWindow.Result()
        t_end = self._now() + self.cfg.inspect_dwell_s
        wall_end = time.monotonic() + 5.0 * self.cfg.inspect_dwell_s + 1.0
        while self._now() < t_end and time.monotonic() < wall_end:
            if gh.is_cancel_requested:
                gh.canceled()
                return res
            time.sleep(0.01)
        base, area, plans, _ = self._scene_context()
        res.success = base is not None and area is not None
        if not res.success:
            res.message = f"{gc.LABEL}: robot not at a station (or no /ground_truth)"
            res.leaf_ids = []
        else:
            det = self.detached_ids()
            lvl = int(goal.z_level)
            ids = [lf.id for lf in area.leaves if lf.id in plans and plans[lf.id].level == lvl and lf.side == goal.side.lower()
                   and lf.id not in det and lf.id not in self.state.cut and not self.state.is_blacklisted(area.index, lf.id)
                   and lf.id not in self.state.requeued.get(area.index, set())]
            res.leaf_ids = ids
            res.message = f"{gc.LABEL}: {len(ids)} actionable leaves"
        res.n_confirmed = len(res.leaf_ids)
        fb = InspectWindow.Feedback()
        fb.frames_done = int(goal.k_frames)
        gh.publish_feedback(fb)
        self._event("inspect", side=goal.side, z_level=int(goal.z_level), n=int(res.n_confirmed), leaf_ids=list(res.leaf_ids))
        gh.succeed()
        return res

    # ------------------------------------------------------------------------------------------------------------------ petiole stream
    def _publish_target(self):
        lid = self.state.active
        if lid is None:
            return
        base, area, plans, _ = self._scene_context()
        pl = plans.get(lid)
        if pl is None:
            return
        p = gc.petiole_target(pl, base, float(self.get_parameter("sigma_m").value), self.rng)
        m = PointStamped()
        m.header.frame_id = "base_link"
        m.header.stamp = self.get_clock().now().to_msg()
        m.point.x, m.point.y, m.point.z = (float(v) for v in p)
        self._pub_target.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = GtPerceptionGateway()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
