"""CAMERA perception gateway (roadmap step 6, design docs/rnd/2026-12-14/CAMERA_MISSION_DESIGN.md, rules sim_results/a5_camera/RULES.md):
the perception services the BT calls, answered from the wrist D405 images, best.pt and depth geometry (option B). It replaces
gt_perception_gateway when a5_sim.launch.py runs with perception:=camera; same service names and types, plus /perception/capture_scan.

Inputs ONLY: /camera/color/image_raw, /camera/aligned_depth_to_color/image_raw (on request via /camera/depth_request),
/camera/color/camera_info, /odom (base_footprint in odom: the robot's own estimate, design D3), /joint_states.
It never reads the aisle manifest, /ground_truth or /leaf_states (RULES a5_camera K1, test_cam_gateway_k1.py).

Scan (design D1, refined 2026-12-14): per side, three wide level views find the plant stems in the depth data (find_row_stems); per band,
views aimed at the reachable stems at the band's height are detected and fused (a band already covered since the side's last detached
leaf is not scanned again, so lower leaves are scanned after the upper ones are cut). Run it with ~/venvs/yolo/bin/python (torch, mujoco)."""
from __future__ import annotations

import bisect
import json
import math
import os
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PointStamped, PoseStamped
from nav_msgs.msg import Odometry
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup, ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import Int32, String
from std_srvs.srv import Trigger

from greenhouse_interfaces.action import InspectWindow
from greenhouse_interfaces.msg import CutTarget
from greenhouse_interfaces.srv import Blacklist, CaptureScan, GetLookPose, NextTarget, RefineCutPoint, RequeueBlacklisted
from greenhouse_perception.camera_model import Intrinsics, depth_from_mm16
from greenhouse_perception.msgs import image_to_array

from . import cam_gateway_core as C
from .fit_worker import FitWorker, scan_job
from . import gateway_core as gc
from . import stem_obstacles as O
from .leaf_register import LeafRegister

IMAGES = QoSProfile(depth=5, reliability=ReliabilityPolicy.RELIABLE)      # both images of a pair are needed
LABEL = "CAMERA (best.pt + depth)"
ARM = ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")
RC = RefineCutPoint.Response


def quat_wxyz_R(w, x, y, z):
    return gc.quat_R(w, x, y, z)


MAX_POSE_AGE_S = 0.5           # /odom and /joint_states arrive at 50-100 Hz; a larger gap means the pose of the picture is not known
STREAM_FRAME_TIMEOUT_S = 2.0   # live target: a normal capture takes 0.95 s (median) and longer when the camera is asked twice; 1.0 s lost every second picture


class History:
    """Time-stamped samples (sim time); value at or before t, None if there is none or it is older than MAX_POSE_AGE_S."""

    def __init__(self, n=400):
        self.t, self.v, self.n, self.lock = [], [], n, threading.Lock()

    def add(self, t, v):
        with self.lock:
            self.t.append(t)
            self.v.append(v)
            if len(self.t) > self.n:
                del self.t[:len(self.t) - self.n]
                del self.v[:len(self.v) - self.n]

    def at(self, t):
        with self.lock:
            if not self.t:
                return None
            i = bisect.bisect_right(self.t, t) - 1
            return self.v[i] if i >= 0 and t - self.t[i] <= MAX_POSE_AGE_S else None

    def last(self):
        with self.lock:
            return self.v[-1] if self.v else None


def lid_again(node, lid):
    """True once, when the detachment of `lid` could not be confirmed and its close-up view is known."""
    if lid not in node.look_again or lid not in node.good_view:
        return False
    node.look_again.discard(lid)
    node.look_done.add(lid)
    return True


class CamPerceptionGateway(Node):
    def __init__(self, **kwargs):
        super().__init__("cam_perception_gateway", **kwargs)
        d = self.declare_parameter
        d("robot_description", "")
        d("urdf_file", "")
        d("model_path", os.path.expanduser("~/Assem6_urdf/models/best.pt"))
        d("device", "0")
        d("cam_config", "{}")                    # JSON overrides of cam_gateway_core.CamConfig
        d("frame_timeout_s", 4.0)
        d("station_move_m", 0.30)                # base moved more than this since the last station = a new station
        d("b8_min_m", 0.026)
        d("verify_wait_s", 1.0)
        d("band_cover_m", 0.03)
        d("target_rate_hz", 4.0)
        d("stem_obstacles", False)               # measured main stems as obstacles for MoveIt (arm links and lift only)
        d("debug_dir", "")                       # non-empty: save every close-up input (cloud, estimate, image) here as .npz
        gp = lambda n: self.get_parameter(n).value
        uf = gp("urdf_file")
        t_end = time.monotonic() + 180.0
        while uf and not os.path.isfile(uf) and time.monotonic() < t_end:   # written by the simulation launch at start-up
            time.sleep(0.5)
        urdf = gp("robot_description") or (open(uf).read() if uf and os.path.isfile(uf) else "")
        if not urdf:
            raise RuntimeError("cam_perception_gateway: set robot_description (or urdf_file)")
        self.kin, self.fk = C.make_camera_fk(urdf)
        self.cam_tool = C.camera_in_tool(self.kin, self.fk)
        self.cfg = C.CamConfig(**{k: tuple(v) if isinstance(v, list) else v for k, v in json.loads(gp("cam_config")).items()})
        self.gcfg = gc.GatewayConfig()
        self.planner = gc.Planner(self.kin, self.gcfg)
        from greenhouse_perception.detector_core import LeafletDetector
        dev = gp("device")
        self.det = LeafletDetector(gp("model_path"), threads=2, device=("cpu" if dev == "cpu" else int(dev)))

        self._lock = threading.RLock()
        self.odom, self.js = History(), History()
        self.intr = None
        self._color = {}                         # stamp_ns -> rgb (latest few)
        self._depth_ev = threading.Condition()
        self._last_depth = None                  # (stamp_s, depth_m)
        self.state = gc.GatewayState()
        self.register = LeafRegister(gp("debug_dir"))     # the list of infected leaves: written only, never read by the loop
        self.station, self.station_xy = 0, None
        self._new_station_state()
        self.active = None                       # leaf id whose petiole target is streamed
        self._timing = {}

        self.fits = FitWorker(lambda s: self.get_logger().warn(s))
        self._cb = ReentrantCallbackGroup()
        img_cb = MutuallyExclusiveCallbackGroup()
        self.create_subscription(Odometry, "/odom", self._on_odom, 20, callback_group=img_cb)
        self.create_subscription(JointState, "/joint_states", self._on_js, qos_profile_sensor_data, callback_group=img_cb)
        self.create_subscription(CameraInfo, "/camera/color/camera_info", self._on_info, qos_profile_sensor_data, callback_group=img_cb)
        self.create_subscription(Image, "/camera/color/image_raw", self._on_color, IMAGES, callback_group=img_cb)
        self.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self._on_depth, IMAGES, callback_group=img_cb)
        self._pub_req = self.create_publisher(Int32, "/camera/depth_request", 10)
        self._pub_target = self.create_publisher(PointStamped, "/perception/petiole_target", 10)
        self._pub_ev = self.create_publisher(String, "/a5_sim/gateway_events", 50)
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene, GetStateValidity
        self._get_scene = self.create_client(GetPlanningScene, "/get_planning_scene", callback_group=self._cb)
        self._apply_scene = self.create_client(ApplyPlanningScene, "/apply_planning_scene", callback_group=self._cb)
        self._val = self.create_client(GetStateValidity, "/check_state_validity", callback_group=self._cb)
        self.create_service(NextTarget, "/perception/next_target", self._srv_next, callback_group=self._cb)
        self.create_service(Blacklist, "/perception/blacklist", self._srv_blacklist, callback_group=self._cb)
        self.create_service(RequeueBlacklisted, "/perception/requeue_blacklisted", self._srv_requeue, callback_group=self._cb)
        self.create_service(GetLookPose, "/perception/get_look_pose", self._srv_look, callback_group=self._cb)
        self.create_service(RefineCutPoint, "/perception/refine_cut_point", self._srv_refine, callback_group=self._cb)
        self.create_service(CaptureScan, "/perception/capture_scan", self._srv_capture, callback_group=self._cb)
        self.create_service(Trigger, "/perception/ready", self._srv_ready, callback_group=self._cb)
        ActionServer(self, InspectWindow, "/perception/inspect_window", execute_callback=self._exec_inspect,
                     goal_callback=lambda g: GoalResponse.ACCEPT, cancel_callback=lambda g: CancelResponse.ACCEPT, callback_group=self._cb)
        self.create_timer(1.0 / float(gp("target_rate_hz")), self._stream_target, callback_group=MutuallyExclusiveCallbackGroup())   # one at a time
        self.get_logger().info(f"{LABEL}: ready (model {gp('model_path')}, device {dev}); inputs: camera, odometry, joint states only (no ground truth)")

    # ------------------------------------------------------------------------------------------------------------------ inputs
    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def _t(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    def _on_odom(self, m):
        p, o = m.pose.pose.position, m.pose.pose.orientation
        self.odom.add(self._t(m.header.stamp), (np.array([p.x, p.y, 0.0]), np.array([o.w, o.x, o.y, o.z])))

    def _on_js(self, m):
        pos = dict(zip(m.name, m.position))
        if all(j in pos for j in ARM):
            self.js.add(self._t(m.header.stamp), np.array([pos[j] for j in ARM]))

    def _on_info(self, m):
        if self.intr is None:
            self.intr = Intrinsics.from_camera_info(m)

    def _on_color(self, m):
        with self._lock:
            self._color[self._t(m.header.stamp)] = m
            for k in sorted(self._color)[:-8]:
                del self._color[k]

    def _on_depth(self, m):
        t = self._t(m.header.stamp)
        dep = depth_from_mm16(image_to_array(m))
        with self._depth_ev:
            self._last_depth = (t, dep)
            self._depth_ev.notify_all()

    # ------------------------------------------------------------------------------------------------------------------ poses
    def base_footprint(self, t=None):
        s = self.odom.at(t) if t is not None else self.odom.last()
        return None if s is None else s

    def base_link_pose(self, t=None):
        """base_link pose in odom (dict p, quat) = what gateway_core.Planner expects (the gt gateway feeds it /ground_truth = base_link)."""
        s = self.base_footprint(t)
        if s is None:
            return None
        p, q = s
        return dict(p=p + quat_wxyz_R(*q) @ self.kin.bf_bl, quat=q)

    def T_odom_cam(self, t):
        s, q = self.base_footprint(t), self.js.at(t)
        if s is None or q is None:
            return None
        p_bf, quat = s
        Rb = quat_wxyz_R(*quat)
        pc, Rc = self.fk.pose(q)
        T = np.eye(4)
        T[:3, :3] = Rb @ Rc[0]
        T[:3, 3] = p_bf + Rb @ (pc[0] + self.kin.bf_bl)
        return T

    def to_bl(self, p_odom, base):
        return quat_wxyz_R(*base["quat"]).T @ (np.asarray(p_odom, float) - base["p"])

    # ------------------------------------------------------------------------------------------------------------------ frames
    def capture(self, timeout=None, attempts=4):
        """(rgb, depth_m, T_odom_cam, stamp) of a fresh colour + depth pair, or None. The images are best effort: when one of the pair is lost
        a new pair is requested (live run cam_smoke6: two leaves were given up because one colour image did not arrive)."""
        for k in range(attempts):
            fr = self._capture_once(timeout)
            if fr is not None:
                return fr
            self._event("frame_lost", attempt=k + 1)
        return None

    def _capture_once(self, timeout=None):
        timeout = float(self.get_parameter("frame_timeout_s").value) if timeout is None else timeout
        t_req = self._now()
        with self._depth_ev:
            self._pub_req.publish(Int32(data=1))
            t_end = time.monotonic() + timeout
            seen = self._last_depth
            while True:
                ld = self._last_depth
                if ld is not None and ld[0] >= t_req:
                    break
                if ld is not seen:                       # our request was answered with a frame stamped just before it: ask again
                    seen = ld
                    self._pub_req.publish(Int32(data=1))
                left = t_end - time.monotonic()
                if left <= 0:
                    return None
                self._depth_ev.wait(left)
        t, depth = ld
        deadline = time.monotonic() + 1.0
        while time.monotonic() < deadline:
            with self._lock:
                cm = self._color.get(t)
            if cm is not None:
                break
            time.sleep(0.01)
        else:
            return None
        T = self.T_odom_cam(t)
        if T is None or self.intr is None:
            if T is None:
                self._event("no_pose_for_picture", stamp=t)
            return None
        return image_to_array(cm), C.without_own_gripper(depth, self.intr, self.cam_tool), T, t

    def _srv_ready(self, _req, res):
        """Camera check before every drive (student 2026-12-18): true only with a fresh colour + depth picture that has depth in it."""
        fr = self.capture(timeout=2.0, attempts=2)
        seen = 0.0 if fr is None else float(np.mean(np.isfinite(fr[1]) & (fr[1] > 0)))
        res.success = seen > 0.0
        res.message = "fresh picture" if res.success else "no fresh camera picture" if fr is None else "picture without any depth"
        self._event("ready_check", ok=bool(res.success), depth_share=round(seen, 3))
        return res

    # ------------------------------------------------------------------------------------------------------------------ station bookkeeping
    def _new_station_state(self):
        self.tracker = C.LeafTracker(self.cfg, self.station)
        self.row_dy = getattr(self, "row_dy", 0.0)       # m: measured sideways shift of the plant rows in odom (heading drift), kept from stop to stop
        self.stems = {"left": None, "right": None}
        self.wide_clouds = {"left": [], "right": []}
        self.leaf_checked = set()                      # leaves that had their extra pictures
        self.stem_guess = {"left": [], "right": []}    # places to look for a stem that the wide views did not show
        self.memory = {"left": C.ScanMemory(), "right": C.ScanMemory()}
        self.seen = C.Seen()                             # all depth points of this stop: which close-up views are blocked
        self.look_used = {}                              # leaf id -> close-up poses already tried
        self.unseen_cuts = {}                            # leaf id -> [(cut, camera place)] measured while the main stem was not visible
        self.near_stem = {}                              # leaf id -> pictures that put the cut too near the main stem (kept for the retry)
        self.covered = {"left": [], "right": []}       # scanned band heights since the side's last detached leaf
        self.scan_plans = {}
        self.refined = {}                              # leaf id -> refine result (odom)
        self.good_view = {}                            # leaf id -> joints of the close-up that gave its cut point
        self.look_done = set()                         # leaves looked at again: the second check is the last one
        self.look_again = set()                        # leaves whose cut could not be confirmed: the next look pose is that close-up
        self.n_ref = {}                                # leaf id -> petiole points beyond the cut in the close-up

    def _check_station(self):
        s = self.base_footprint()
        if s is None:
            return False
        xy = s[0][:2]
        if self.station_xy is None or float(np.hypot(*(xy - self.station_xy))) > float(self.get_parameter("station_move_m").value):
            self.station += 1
            self.station_xy = xy.copy()
            self._new_station_state()
            for side in O.IDS:
                self._stem_obstacles(side, [])           # the plants of the last stop are behind the robot
            self._event("station", station=self.station, xy=[float(v) for v in xy])
        return True

    def _event(self, kind, **kw):
        m = String()
        m.data = json.dumps(dict(t=round(self._now(), 4), src="cam_perception_gateway", label=LABEL, kind=kind, **kw), default=float)
        self._pub_ev.publish(m)

    def _K(self):
        return self.intr.fx, self.intr.fy, self.intr.cx, self.intr.cy

    def leaves(self):
        return {lf.id: lf for lf in self.tracker.leaves(self.cfg, area=self.station)}

    def plans(self):
        base = self.base_link_pose()
        out = {}
        if base is None:
            return out, base
        for lid, lf in self.leaves().items():
            pl, _ = self.planner.plan(lf, base)
            if pl is not None and pl.level is not None:
                out[lid] = pl
        return out, base

    # ------------------------------------------------------------------------------------------------------------------ scan (D1)
    def band_height(self, z_level):
        lift = self.gcfg.levels()[max(0, min(int(z_level), len(self.gcfg.levels()) - 1))]
        return float(self.kin.fk(np.array([lift, 0.0, 0.0, self.cfg.cut_pitch]))[0][2])

    def valid(self, q):
        """MoveIt state validity of an arm configuration (self-collision + planning scene), ARM JOINTS ONLY in the request (live run 18:
        a joint unknown to MoveIt in a request crashed move_group). True when the service is not there (bench / unit test)."""
        if abs(float(q[3])) > self.cfg.wrist_max:        # at its 90 deg end stop the wrist makes the whole arm shake (safe stop of mission real_c11)
            return False
        if not self._val.service_is_ready():
            return True
        from greenhouse_arm_commander import moveit_requests as MR
        from moveit_msgs.srv import GetStateValidity
        rq = GetStateValidity.Request()
        rq.robot_state = MR.robot_state(np.asarray(q, float))
        rq.group_name = "arm"
        fut = self._val.call_async(rq)
        t_end = time.monotonic() + 2.0
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.005)
        return bool(fut.done() and fut.result() is not None and fut.result().valid)

    def _valid_views(self, views, side, kind):
        """The views MoveIt accepts; a refused one is replaced by the next best pose that looks at the same point."""
        out, n_other = [], 0
        for v in views:
            for k, p in enumerate([v] + list(v.get("others", ()))):
                if self.valid(p["q"]):
                    out.append({**v, **p})
                    n_other += k > 0
                    break
        if n_other:
            self._event("views_replaced", side=side, view=kind, n=n_other)
        if len(out) < len(views):
            self._event("views_invalid", side=side, view=kind, dropped=len(views) - len(out), kept=len(out))
        return out

    def _scan_plan(self, side, z_level):
        key = (side, int(z_level))
        pl = self.scan_plans.get(key)
        if pl is None:
            views, kinds = [], []
            if self.stems[side] is None and self.wide_clouds[side]:
                # an earlier band's wide views ended early (a refused or failed view): use the stems of the views that did succeed
                self._measure_stems(side, partial=True)
            if self.stems[side] is None:
                for v in self._valid_views(C.wide_views(self.kin, self.fk, side, self.cfg), side, "wide"):
                    views.append(v)
                    kinds.append("wide")
            covered = any(abs(h - self.band_height(z_level)) <= float(self.get_parameter("band_cover_m").value) for h in self.covered[side])
            pl = dict(views=views, kinds=kinds, aimed_added=covered, covered=covered)
            self.scan_plans[key] = pl
        return pl

    def _measure_stems(self, side, **info):
        """Stems of this side from the wide pictures, and the sideways shift of the row line (kept for the other side and the next stop)."""
        self.stems[side], dy = C.find_row_stems(np.vstack(self.wide_clouds[side]), side, self.cfg, dy=self.row_dy, with_line=True)
        if dy is not None:
            self.row_dy = dy
        self._event("stems", side=side, stems=[[float(s[0]), float(s[1])] for s in self.stems[side]], line_shift_mm=round(1e3 * self.row_dy, 1), **info)
        self._stem_obstacles(side, self.stems[side])

    def _call(self, client, request, timeout=2.0):
        if not client.service_is_ready():
            return None
        fut, t_end = client.call_async(request), time.monotonic() + timeout
        while not fut.done() and time.monotonic() < t_end:
            time.sleep(0.005)
        return fut.result() if fut.done() else None

    def _stem_obstacles(self, side, stems):
        """Tell MoveIt where the measured main stems are. A failure is reported; the arm then plans as before."""
        if not self.get_parameter("stem_obstacles").value:
            return
        base = self.base_link_pose()
        if base is None:
            return
        from moveit_msgs.msg import PlanningSceneComponents
        from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
        obj, acm = O.stem_object(side, stems, base), None
        if obj.operation == obj.ADD:
            got = self._call(self._get_scene, GetPlanningScene.Request(components=PlanningSceneComponents(components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)))
            if got is None or not got.scene.allowed_collision_matrix.entry_names:
                self._event("stem_obstacles", side=side, ok=False, n=len(obj.primitives), note="no answer from MoveIt")
                return
            acm = O.allow(got.scene.allowed_collision_matrix, obj.id)
        elif side not in getattr(self, "_obstacles", set()):
            return                                       # nothing to remove
        r = self._call(self._apply_scene, ApplyPlanningScene.Request(scene=O.scene_diff([obj], acm)))
        self._obstacles = (getattr(self, "_obstacles", set()) - {side}) | ({side} if obj.operation == obj.ADD else set())
        self._event("stem_obstacles", side=side, ok=bool(r is not None and r.success), n=len(obj.primitives))

    def _add_aimed(self, side, z_level, pl):
        if pl["aimed_added"]:
            return
        pl["aimed_added"] = True
        base = self.base_link_pose()
        if base is None or self.stems[side] is None:
            return
        cfg = C.CamConfig(**{**self.cfg.__dict__, "scan_lifts": (self.gcfg.levels()[max(0, min(int(z_level), len(self.gcfg.levels()) - 1))],)})
        views = C.stem_views(self.kin, self.fk, self.stems[side], base, side, cfg)
        self.stem_guess[side] = []
        guess = C.expected_stems(self.stems[side], float(base["p"][0]), side, self.cfg, dy=self.row_dy)
        if views:                                        # a plant in reach was found, but another one may be hidden in front of the arm (real_c14, stop 3 left)
            guess = C.missing_plants(guess, self.stems[side], float(base["p"][0]), self.cfg)
        if guess:
            self.stem_guess[side] = guess
            views = views + C.stem_views(self.kin, self.fk, guess, base, side, cfg)
            self._event("stems_expected", side=side, z_level=int(z_level), stems=[[float(s[0]), float(s[1])] for s in self.stem_guess[side]], views=len(views))
        for v in C.drop_repeated(self._valid_views(views, side, "aimed")):
            pl["views"].append(v)
            pl["kinds"].append("steep" if v["steep"] else "aimed")

    def _add_leaf_checks(self, side, pl):
        """Leaves marked from one camera place too few: a few more pictures of the leaf itself, once per leaf."""
        base = self.base_link_pose()
        if base is None or self.cfg.check_views < 1:
            return
        for tr in list(self.tracker.tracks.values()):
            if tr.side != side or tr.id in self.leaf_checked or tr.centre is None or len(tr.views) != self.cfg.confirm_views - 1:
                continue
            self.leaf_checked.add(tr.id)
            views = self._valid_views(C.leaf_views(self.fk, tr, base, self.cfg), side, "check")
            self._event("leaf_check", leaf=tr.id, side=side, views=len(views), marks=len(tr.scores), best=max(tr.scores, default=0.0))
            pl["views"] += views
            pl["kinds"] += ["check"] * len(views)

    def _scan_view(self, side, z_level, k):
        pl = self._scan_plan(side, z_level)
        if k >= len(pl["views"]) and all(kd == "wide" for kd in pl["kinds"]) and self.stems[side] is not None:
            self._add_aimed(side, z_level, pl)
        if k >= len(pl["views"]) and not pl.get("leaf_checks"):
            pl["leaf_checks"] = True
            self._add_leaf_checks(side, pl)
        if k < len(pl["views"]):
            return pl["views"][k], pl["kinds"][k]
        return None, None

    def _srv_capture(self, req, res):
        t0 = time.monotonic()
        side, z, k = req.side.lower(), int(req.z_level), int(req.index)
        res.success, res.n_candidates = False, 0
        with self._lock:
            self._check_station()
            pl = self.scan_plans.get((side, z))
        if pl is None or k >= len(pl["views"]):
            res.message = f"{LABEL}: no scan view {k} for ({side}, {z})"
            return res
        kind = pl["kinds"][k]
        fr = self.capture()
        if fr is None:
            res.message = f"{LABEL}: no camera frame"
            self._event("capture", side=side, z_level=z, index=k, view=kind, ok=False)
            return res
        rgb, depth, T, t = fr
        self.seen.add(C.cloud_from_depth(depth, self.intr, T, 2, self.cfg.max_range))
        n_new, n_det = 0, 0
        with self._lock:
            if kind == "wide":
                self.wide_clouds[side].append(C.cloud_from_depth(depth, self.intr, T, 2, 0.6))
                if sum(1 for kd in pl["kinds"] if kd == "wide") == len(self.wide_clouds[side]):
                    self._measure_stems(side)
            else:
                if self.stem_guess[side]:                # the stem itself must be measured in these nearer pictures before a leaf can belong to it
                    near = C.cloud_from_depth(depth, self.intr, T, 2, 0.6)       # only the surroundings of the expected stems: the search time grows with the points
                    self.wide_clouds[side].append(near[np.min([np.abs(near[:, 0] - g[0]) for g in self.stem_guess[side]], axis=0) < 0.15])
                    new = [s for s in C.find_row_stems(np.vstack(self.wide_clouds[side]), side, self.cfg, dy=self.row_dy)
                           if any(abs(s[0] - g[0]) < self.cfg.plant_jitter for g in self.stem_guess[side]) and all(abs(s[0] - o[0]) > 0.10 for o in self.stems[side])]
                    if new:
                        self.stems[side] = sorted(list(self.stems[side]) + new, key=lambda p: p[0])
                        self._event("stems", side=side, stems=[[float(s[0]), float(s[1])] for s in self.stems[side]], nearer=True)
                        self._stem_obstacles(side, self.stems[side])
                dets = self.det.detect(rgb)
                n_det = len(dets)
                cands, self.memory[side] = self.fits.call(scan_job, dets, depth, self.intr, T, self.cfg, self.stems[side] or (), self.memory[side])
                n_new = self.tracker.add(side, cands)
                self.covered[side].append(self.band_height(z))
            res.n_candidates = sum(1 for tr in self.tracker.tracks.values() if tr.side == side)
            for lf in self.leaves().values():
                tr = self.tracker.tracks[lf.id]
                if self.register.lock(tr, lf.photo_class, t, self.station):
                    self.register.picture_found(lf.id, rgb, dets if kind != "wide" else [], T, self._K())
                    self._event("locked", leaf=lf.id, side=lf.side, disease=lf.photo_class, confidence=self.register.leaves[lf.id]["confidence"], joint_odom=[float(v) for v in tr.junction])
        dbg = self.get_parameter("debug_dir").value
        if dbg:                                          # scan images, for offline diagnosis (never read by the loop)
            try:
                np.savez_compressed(os.path.join(dbg, f"scan_{side}_{z}_{k}_{kind}_{int(t * 1000)}.npz"), rgb=rgb, depth_mm=np.nan_to_num(depth * 1000.0).astype(np.uint16),
                                    cam=T, stems=np.array([np.asarray(s_, float)[:2] for s_ in (self.stems[side] or ())], float), n_det=n_det)
            except OSError:
                pass
        res.success = True
        res.message = f"{LABEL}: {kind} view {k}: {n_det} detections, {n_new} new leaves, {res.n_candidates} on this side"
        self._event("capture", side=side, z_level=z, index=k, view=kind, ok=True, detections=n_det, new=n_new,
                    n_side=int(res.n_candidates), dt=time.monotonic() - t0)
        return res

    # ------------------------------------------------------------------------------------------------------------------ messages
    def _pose_msg(self, plan, base, point_bl=None):
        ps = PoseStamped()
        ps.header.frame_id = "base_footprint"
        ps.header.stamp = self.get_clock().now().to_msg()
        p = (plan.cut_bl if point_bl is None else point_bl) + self.kin.bf_bl
        ps.pose.position.x, ps.pose.position.y, ps.pose.position.z = (float(v) for v in p)
        d_bl = quat_wxyz_R(*base["quat"]).T @ plan.leaf.petiole_dir_world
        q = gc.R_to_quat(gc.pose_frame(plan.approach, d_bl))
        ps.pose.orientation.x, ps.pose.orientation.y, ps.pose.orientation.z, ps.pose.orientation.w = (float(v) for v in q)
        return ps

    # ------------------------------------------------------------------------------------------------------------------ services
    def _srv_next(self, req, res):
        res.found = False
        with self._lock:
            self._check_station()
            plans, base = self.plans()
            if base is None:
                res.message = f"{LABEL}: no /odom yet"
                return res
            lf = gc.select_next(plans, list(self.leaves().values()), self.state, self.station, req.side.lower(), int(req.z_level), self.state.cut,
                                late=True)
            if lf is None:
                res.message = f"{LABEL}: no actionable leaf (side '{req.side}', level {req.z_level})"
                self._event("next_target", found=False, side=req.side, z_level=int(req.z_level))
                return res
            pl = plans[lf.id]
            tr = self.tracker.tracks[lf.id]
            t = CutTarget()
            t.leaf_id, t.side = lf.id, lf.side
            t.coarse_cut = self._pose_msg(pl, base)
            t.confidence = float(min(1.0, sum(tr.scores) / max(1, len(tr.scores))))
            t.lift_z_m = float(pl.lift)
            t.classes = sorted(set(tr.classes))
        res.found, res.target, res.message = True, t, f"{LABEL}: {lf.id}"
        self._event("next_target", found=True, leaf=lf.id, side=lf.side, z_level=int(req.z_level), level=pl.level, lift=float(pl.lift),
                    cut_odom=[float(v) for v in lf.cut_world], cut_bl=[float(v) for v in pl.cut_bl], retry=bool(req.z_level < 0))
        return res

    def _srv_blacklist(self, req, res):
        self.state.blacklist(self.station, req.leaf_id, req.reason)
        if self.active == req.leaf_id:                   # given up: stop measuring it (cam_smoke9: it went on and starved the other requests)
            self.active = None
        res.success = True
        self.register.stage(req.leaf_id, "given up", self._now(), reason=str(req.reason))
        self._event("blacklist", leaf=req.leaf_id, reason=req.reason)
        return res

    def _srv_requeue(self, req, res):
        sides = {tid: tr.side for tid, tr in self.tracker.tracks.items()}
        res.n_requeued = self.state.requeue(self.station, req.side.lower(), sides)
        self.look_used = {}                              # second round: every view may be tried again (leaves moved, more was seen)
        self._event("requeue", n=int(res.n_requeued), side=req.side)
        return res

    def _close_up(self, lid, pl, base):
        """The best close-up view MoveIt accepts that was not tried for this leaf yet, or None."""
        tr = self.tracker.tracks.get(lid)
        if tr is None:
            return None
        used = self.look_used.setdefault(lid, [])
        views = C.close_up_views(self.kin, self.fk, tr, base["p"], quat_wxyz_R(*base["quat"]), self.seen, self.cfg, used=used, q_near=pl.q_pre)
        n = 0
        # first the clearly free views, then partly free ones, then the ones expected to be hidden: the forecast uses a joint that is 7 mm off, so the picture decides
        # (student 2026-12-19: go to the angle and look; real_c10 refused 6 to 12 reachable angles of a leaf without looking)
        top = 1.01
        for least in (self.cfg.look_min_free, 0.15, 0.0):
            tier, top = [v for v in views if least <= v["visible"] < top], least
            for v in tier:
                if n < 30:
                    n += 1
                    if self.valid(v["q"]):
                        used.append(v["q"])
                        return dict(v, n=len(views))
        self._event("no_close_up", leaf=lid, views=len(views), checked=n, best=max([v["visible"] for v in views], default=0.0))
        return None

    def _srv_look(self, req, res):
        res.success = False
        with self._lock:
            self._check_station()
            if req.mode == GetLookPose.Request.SCAN:
                try:
                    side, z, k = req.leaf_id.split(":")
                    v, kind = self._scan_view(side.lower(), int(z), int(k))
                except ValueError:
                    res.message = f"{LABEL}: SCAN leaf_id must be '<side>:<z_level>:<index>', got {req.leaf_id!r}"
                    return res
                if v is None:
                    res.message = f"{LABEL}: no more scan views for {req.leaf_id}"
                    self._event("scan_view", id=req.leaf_id, ok=False)
                    return res
                res.success, res.joint_goal, res.pitch = True, [float(x) for x in v["q"]], float(v["q"][3])
                res.message = f"{LABEL}: {kind} scan view {req.leaf_id}"
                self._event("scan_view", id=req.leaf_id, ok=True, view=kind)
                return res
            plans, base = self.plans()
            pl = plans.get(req.leaf_id)
            if pl is None:
                res.message = f"{LABEL}: leaf {req.leaf_id!r} has no plan"
                return res
            backup = req.mode == GetLookPose.Request.BACKUP
            if req.mode == GetLookPose.Request.CHECK_CUT and req.leaf_id in self.good_view:
                self.look_again.add(req.leaf_id)
            if lid_again(self, req.leaf_id):             # after the cut: the view that showed the stalk before (jaws and leaves hide it from the cut pose)
                q = self.good_view[req.leaf_id]
                res.success, res.joint_goal, res.pitch = True, [float(x) for x in q], float(q[3])
                res.message = f"{LABEL}: the close-up view of {req.leaf_id} again, to see whether it is detached"
                self._event("look_pose", leaf=req.leaf_id, ok=True, backup=False, again=True)
                return res
            if self.near_stem.get(req.leaf_id, 0) >= self.cfg.near_stem_max:      # real_c11: three angles refused, the fourth measured wrong and the blade met the stem
                res.message = f"{LABEL}: {req.leaf_id} skipped, {self.near_stem[req.leaf_id]} pictures put the cut too near the main stem"
                self._event("look_pose", leaf=req.leaf_id, ok=False, backup=backup, near_stem=self.near_stem[req.leaf_id])
                return res
            if self.cfg.cut_method == "trace":           # the least blocked view of the stalk's first piece; BACKUP = another one, knowing the first picture
                v = self._close_up(req.leaf_id, pl, base)
                if v is not None:
                    res.success, res.joint_goal, res.pitch = True, [float(x) for x in v["q"]], float(v["q"][3])
                    res.message = f"{LABEL}: close-up of {req.leaf_id}, {v['visible'] * 100:.0f} % of the stalk expected visible"
                    self._event("look_pose", leaf=req.leaf_id, ok=True, backup=backup, visible=v["visible"], side=v["side"], standoff=v["standoff"], push=v["push"],
                                pitch=v["pitch"], q=[float(x) for x in v["q"]], n=v["n"])
                    return res
                res.message = f"{LABEL}: no free view of the stalk of {req.leaf_id}"     # the old look pose has no rule for a free view: 0 of 15 of its pictures were usable in real_c3
                self._event("look_pose", leaf=req.leaf_id, ok=False, backup=backup)
                return res
            lp = self.planner.look_pose(pl, backup=backup)
            if lp is None:
                res.message = f"{LABEL}: no feasible look pose for {req.leaf_id}"
                self._event("look_pose", leaf=req.leaf_id, ok=False, backup=backup)
                return res
            q, tcp, d = lp
            res.success, res.joint_goal, res.pitch = True, [float(v) for v in q], float(pl.pitch)
            res.tcp_pose = self._pose_msg(pl, base, tcp)
            res.message = f"{LABEL}: look pose, pull-back {d:.3f} m"
        self._event("look_pose", leaf=req.leaf_id, ok=True, backup=backup, pullback_m=d)
        return res

    def _srv_refine(self, req, res):
        t0 = time.monotonic()
        res.success, res.detached = False, False
        lid = req.leaf_id
        if req.mode == RefineCutPoint.Request.VERIFY_DETACHED:
            return self._verify(lid, res, t0)
        with self._lock:
            tr = self.tracker.tracks.get(lid)
        if tr is None:
            res.reason, res.message = RC.PETIOLE_NOT_FOUND, f"{LABEL}: unknown leaf {lid!r}"
            return res
        fr = self.capture()
        if fr is None:
            res.reason, res.message = RC.NO_FRAME, f"{LABEL}: no camera frame"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason))
            return res
        rgb, depth, T, t = fr
        traced = self.cfg.cut_method == "trace"
        self.seen.add(C.cloud_from_depth(depth, self.intr, T, 2, self.cfg.max_range))
        if traced:                                       # fuse a few frames: the camera stands still at the look pose
            frames = [depth]
            for _ in range(int(self.cfg.fuse_frames) - 1):
                f2 = self.capture(attempts=1)
                if f2 is not None and np.linalg.norm(f2[2][:3, 3] - T[:3, 3]) < 5e-4:
                    frames.append(f2[1])
            depth = C.fuse_depth(frames)
        cloud = C.cloud_from_depth(depth, self.intr, T, 1, self.cfg.max_range)
        if traced:
            r, reason, note = self.fits.call(C.refine_cut_trace, depth, self.intr, T, tr, self.cfg)
        else:
            r, reason, note = self.fits.call(C.refine_cut, cloud, tr, T[:3, 3], self.cfg)
        dbg = self.get_parameter("debug_dir").value
        if dbg:                                          # every close-up input, for offline diagnosis (never read by the loop)
            try:
                np.savez_compressed(os.path.join(dbg, f"refine_{lid}_{int(req.mode)}_{int(t * 1000)}.npz"), cloud=cloud.astype(np.float32),
                                    cam=T, cut=tr.cut, junction=tr.junction, dir=tr.dir, stem_xy=tr.stem_xy, piece=np.zeros((0, 3)) if tr.piece is None else tr.piece, ok=r is not None,
                                    reason=reason, rgb=rgb)
            except OSError:
                pass
        if r is None:
            res.reason, res.message = getattr(RC, reason), f"{LABEL}: {note}"
            if traced and reason == "WINDOW_OR_B8_VIOLATION":
                self.near_stem[lid] = self.near_stem.get(lid, 0) + 1
            self.register.angle(lid, note)
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason), note=note, dt=time.monotonic() - t0)
            return res
        b8 = r.get("stem_r", 0.005) + self.cfg.min_stem_gap if traced else float(self.get_parameter("b8_min_m").value)
        if r["clearance"] < b8:
            res.reason, res.message = RC.WINDOW_OR_B8_VIOLATION, f"{LABEL}: jaw-stem clearance {r['clearance'] * 1e3:.1f} mm < B8"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason), clearance=r["clearance"])
            return res
        if traced and not r["stem_seen"] and not C.second_view_agrees(self.unseen_cuts.setdefault(lid, []), r["cut"], T[:3, 3], self.cfg, tr.cut if tr.refined else None):
            res.reason, res.message = RC.PETIOLE_NOT_FOUND, f"{LABEL}: main stem not visible, the cut point needs the same answer from another angle"
            self.register.angle(lid, "main stem not visible, one more angle")
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason), note="stem not visible, one more angle needed", stem_seen=False, clearance=r["clearance"],
                        cut_odom=[float(v) for v in r["cut"]], dt=time.monotonic() - t0)
            return res
        with self._lock:
            tr.cut, tr.dir, tr.junction, tr.stem_xy, tr.refined = r["cut"], r["dir"], r["junction"], r["stem_xy"], True
            self.refined[lid] = r
            self.n_ref[lid] = C.petiole_points_beyond(cloud, r["cut"], r["dir"])
            if self.look_used.get(lid):
                self.good_view[lid] = self.look_used[lid][-1]
            self.look_again.discard(lid)
            plans, base = self.plans()
            pl = plans.get(lid)
        self.register.angle(lid)
        self.register.stage(lid, "cut point", t, cut_odom=[round(float(v), 4) for v in r["cut"]], room_to_stem_mm=round(1e3 * float(r["clearance"]), 1), stem_seen=bool(r.get("stem_seen", True)), reachable=pl is not None)
        self.register.picture_cut(lid, rgb, T, self._K(), r["cut"], r["dir"], r["stem_xy"], r.get("path"))
        if pl is None:
            res.reason, res.message = RC.WINDOW_OR_B8_VIOLATION, f"{LABEL}: refined cut point of {lid} is not reachable in any band"
            self._event("refine", leaf=lid, ok=False, reason=int(res.reason), note="stalk found, but the arm cannot reach the cut point", no_path=True, stem_seen=bool(r.get("stem_seen", True)),
                        cut_odom=[float(v) for v in r["cut"]], cut_bl=[float(v) for v in quat_wxyz_R(*base["quat"]).T @ (np.asarray(r["cut"], float) - base["p"])] if base is not None else None)
            return res
        res.success, res.reason = True, RC.OK
        res.cut_point = self._pose_msg(pl, base)
        res.confidence = float(min(1.0, r["inliers"] / 200.0))
        res.expected_error_m = 0.002
        res.clearance_m = float(r["clearance"])
        res.cam_depth_m = float(np.linalg.norm(r["cut"] - T[:3, 3]))
        res.petiole_inliers = int(r["inliers"])
        res.frame_stamp.sec, res.frame_stamp.nanosec = int(t), int((t % 1) * 1e9)
        res.message = f"{LABEL}: refined cut point of {lid} ({r['d'] * 100:.1f} cm from the stem, {r['inliers']} inliers)"
        self.active = lid
        self._event("refine", leaf=lid, ok=True, mode=int(req.mode), method=r.get("method", ""), stem_seen=bool(r.get("stem_seen", True)), clearance=r["clearance"], inliers=r["inliers"],
                    cut_odom=[float(v) for v in r["cut"]], cut_bl=[float(v) for v in pl.cut_bl], dt=time.monotonic() - t0)
        return res

    def _verify(self, lid, res, t0):
        if self.active == lid:
            self.active = None
        with self._lock:
            r = self.refined.get(lid)
            tr = self.tracker.tracks.get(lid)
        if r is None or tr is None:
            res.reason, res.message = RC.STILL_ATTACHED, f"{LABEL}: {lid} was never refined"
            return res
        n_ref = max(self.n_ref.get(lid, 0), 1)
        second = lid in self.look_done
        self.look_done.discard(lid)
        t_end = time.monotonic() + max(0.5, float(self.get_parameter("verify_wait_s").value) * 4)
        n, there, judged = None, 1.0, 0.0
        while time.monotonic() < t_end:
            fr = self.capture()
            if fr is not None:
                _, depth, T, _ = fr
                n = C.petiole_points_beyond(C.cloud_from_depth(depth, self.intr, T, 1, self.cfg.max_range), r["cut"], r["dir"])
                judged, there = C.leaf_still_there(depth, self.intr, T, r["cut"], r["dir"])
                if judged >= 0.3 and there <= 0.25 and n <= max(5, 0.25 * n_ref):
                    break
        res.detached = n is not None and judged >= 0.3 and there <= 0.25 and n <= max(5, 0.25 * n_ref)      # seen to be gone, not just "nothing measured"
        if res.detached:
            with self._lock:
                self.state.cut.add(lid)
                self.register.stage(lid, "cut", self._now())
                self.seen = C.Seen()                     # the fallen leaf no longer blocks anything
                self.memory[tr.side] = C.ScanMemory()    # the cut leaf is gone: its points must not stay
                self.covered[tr.side] = []               # lower bands of this side are scanned again (top-down: they are visible now)
                self.scan_plans = {k: v for k, v in self.scan_plans.items() if k[0] != tr.side}
            res.success, res.reason = True, RC.OK
            res.message = f"{LABEL}: {lid} detached ({n} petiole points beyond the cut, {n_ref} before)"
        else:
            if lid in self.good_view and not second:
                self.look_again.add(lid)
            res.reason, res.message = RC.STILL_ATTACHED, f"{LABEL}: {lid} {'still attached' if judged >= 0.3 else 'cannot see whether it is detached'} ({n} points beyond the cut, {n_ref} before; {judged * 100:.0f} % of the place visible)"
        dbg = str(self.get_parameter("debug_dir").value)
        if dbg and n is not None:
            try:
                np.savez_compressed(os.path.join(dbg, f"verify_{lid}_{int(time.time())}.npz"), rgb=fr[0] if fr else [], depth_mm=np.nan_to_num(1e3 * depth).astype(np.uint16),
                                    cam=T, cut=r["cut"], dir=r["dir"], detached=bool(res.detached))
            except (OSError, ValueError):
                pass
        self._event("verify", leaf=lid, detached=bool(res.detached), n=n, n_ref=n_ref, judged=round(judged, 2), there=round(there, 2), dt=time.monotonic() - t0)
        return res

    # ------------------------------------------------------------------------------------------------------------------ action
    def _exec_inspect(self, gh):
        goal = gh.request
        res = InspectWindow.Result()
        with self._lock:
            self._check_station()
            plans, base = self.plans()
            side, lvl = goal.side.lower(), int(goal.z_level)
            rq = self.state.requeued.get(self.station, set())
            ids = [lid for lid, pl in plans.items() if pl.leaf.side == side and pl.level >= lvl and lid not in self.state.cut
                   and not self.state.is_blacklisted(self.station, lid) and lid not in rq]
        res.success = base is not None
        res.leaf_ids = ids
        res.n_confirmed = len(ids)
        res.message = f"{LABEL}: {len(ids)} actionable leaves"
        fb = InspectWindow.Feedback()
        fb.frames_done = int(goal.k_frames)
        gh.publish_feedback(fb)
        self._event("inspect", side=goal.side, z_level=lvl, n=len(ids), leaf_ids=list(ids))
        gh.succeed()
        return res

    # ------------------------------------------------------------------------------------------------------------------ petiole stream
    def _stream_target(self):
        """While a leaf is active (refined, not yet verified): re-measure its petiole in fresh depth frames and publish the cut point
        (base_link) for the standoff aligner's verification."""
        lid = self.active
        if lid is None:
            return
        r = self.refined.get(lid)
        t0 = time.monotonic()
        fr = self.capture(timeout=STREAM_FRAME_TIMEOUT_S, attempts=1)
        t1 = time.monotonic()
        if r is None or fr is None or self.active != lid:
            self._event("target", leaf=lid, out="no_refine" if r is None else "no_frame" if fr is None else "inactive", capture=t1 - t0)
            return
        _, depth, T, t = fr
        cloud = C.cloud_from_depth(depth, self.intr, T, 1, self.cfg.max_range)
        p = self.fits.call(C.measure_cut_trace, depth, self.intr, T, r) if self.cfg.cut_method == "trace" else self.fits.call(C.measure_cut, cloud, r)
        base = self.base_link_pose(t)
        self._event("target", leaf=lid, out="not_clear" if p is None else "no_base" if base is None else "sent", stamp=t, capture=t1 - t0,
                    fit=time.monotonic() - t1, dt=time.monotonic() - t0)
        if p is None or base is None:                    # petiole not clear in this frame: say nothing rather than repeat the old point
            return
        pb = self.to_bl(p, base)
        m = PointStamped()
        m.header.frame_id = "base_link"
        m.header.stamp.sec, m.header.stamp.nanosec = int(t), int((t % 1) * 1e9)
        m.point.x, m.point.y, m.point.z = (float(v) for v in pb)
        self._pub_target.publish(m)


def main(args=None):
    rclpy.init(args=args)
    node = CamPerceptionGateway()
    ex = MultiThreadedExecutor(num_threads=6)
    ex.add_node(node)
    try:
        ex.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.fits.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
