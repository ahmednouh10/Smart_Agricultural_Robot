#!/usr/bin/python3
"""flow_monitor: a live window of the data flow of the deployable stack (roadmap step 3, Part M).

  ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor            # window, ~5 Hz (needs DISPLAY; tkinter canvas, CPU only)
  ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor --png out.png [--png-after 3]   # one headless frame (PIL) and exit
  ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor --dump 5   # print the measured rates for 5 s, no figure (used to set EXPECT)

A plain rclpy node: it only SUBSCRIBES (best-effort / transient-local, raw messages where only the rate matters), so it adds no load to the
control loop and can run on the real robot. Where each number comes from:
  Pi side (works on the real robot): /joint_states, /cmd_vel, /odom, /arm_controller/controller_state, /ackermann_steering_controller/controller_state,
      /dynamic_joint_states (the esp32/* GPIO state interfaces of GreenhouseRobotSystem: link_ok, enabled, estop, watchdog, fault_code,
      position_valid_arm/steer, homing, queue_depth, clamp_count, clamp_axes, clock_offset_us, link_delay_us, battery_v),
      the action status topics (goal events), /robot_description (joint limits for the bars), the host CPU temperature.
  Sim side, labelled "(sim)": /sim_truth/diag and /sim_truth/joint_states of mujoco_esp32_sim: serial frames per second in each direction,
      bad frames, resync count, RTF and physics lag, truth positions, stepper torque as a percentage of T_po(w), slips, drive duty and torque.
      On the real robot these need a Pi-side status publisher (roadmap step 5/7): the firmware's STATE frame has no frame counters, no resync count and
      no torque estimate today.
"""
import argparse
import collections
import glob
import json
import math
import os
import signal
import sys
import threading
import time
import xml.etree.ElementTree as ET

import rclpy
from action_msgs.msg import GoalStatusArray
from control_msgs.msg import DynamicJointState, JointTrajectoryControllerState, SteeringControllerStatus
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String

GREEN, AMBER, RED, GREY, BLUE = "#2e9e4f", "#e0a000", "#d03030", "#9a9a9a", "#2a6fb0"
# nominal publish rates [Hz] of the Pi-side topics (set from --dump of a healthy run; ratio >= 0.9 green, >= 0.5 amber, below red)
# (--dump of the healthy idle stack: 100 Hz everywhere; the JTC state_publish_rate is 50 Hz but delivers ~38 Hz on the 10 ms cycle)
EXPECT = {"joint_states": 100.0, "odom": 100.0, "arm_state": 38.0, "ack_state": 100.0, "dyn": 100.0, "cmd_serial": 100.0, "state_serial": 100.0}
DYN_EVERY = 4
AXES = ["lift", "shoulder", "elbow", "steer", "wrist", "shear", "drive"]
AXIS_JOINT = {"lift": "lift_joint", "shoulder": "shoulder_joint", "elbow": "elbow_joint", "steer": "front_right_steering_joint",
              "wrist": "wrist_pitch_joint", "shear": "right_blade_joint", "drive": "rear_right_wheel_joint"}
# display scales of the error bars (half width of the bar): the gates of RULES (2 mm / 1 deg) and 0.5 rad/s for the wheel speed
ERR_SCALE = {"lift": 0.002, "shoulder": math.radians(1), "elbow": math.radians(1), "steer": math.radians(1), "wrist": math.radians(1),
             "shear": math.radians(1), "drive": 0.5}
UNIT = {"lift": ("mm", 1e3), "shoulder": ("deg", 180 / math.pi), "elbow": ("deg", 180 / math.pi), "steer": ("deg", 180 / math.pi),
        "wrist": ("deg", 180 / math.pi), "shear": ("deg", 180 / math.pi), "drive": ("rad/s", 1.0)}
DEFAULT_RANGE = {"lift": (0.0, 0.5), "shoulder": (-1.6, 1.6), "elbow": (-2.6, 2.6), "steer": (-0.5, 0.5), "wrist": (-1.6, 1.6),
                 "shear": (-1.0, 1.0), "drive": (-6.0, 6.0)}
RUN_STATUS = os.environ.get("GH_RUN_STATUS", os.path.join(os.path.expanduser("~"), ".ros", "greenhouse_esp32_sim", "run_status.json"))
STATUS = {1: "accepted", 2: "executing", 3: "canceling", 4: "succeeded", 5: "canceled", 6: "aborted"}


def cpu_temp():
    """Host CPU temperature [C]: hwmon k10temp/coretemp first (on this laptop thermal_zone0 is the WiFi chip), then thermal zones."""
    best = None
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if open(h + "/name").read().strip() not in ("k10temp", "coretemp", "zenpower", "cpu_thermal"):
                continue
            for f in glob.glob(h + "/temp*_input"):
                v = int(open(f).read()) / 1000.0
                best = v if best is None else max(best, v)
        except (OSError, ValueError):
            pass
    if best is None:
        for z in glob.glob("/sys/class/thermal/thermal_zone*"):
            try:
                if open(z + "/type").read().strip() in ("x86_pkg_temp", "cpu-thermal", "k10temp", "acpitz"):
                    v = int(open(z + "/temp").read()) / 1000.0
                    best = v if best is None else max(best, v)
            except (OSError, ValueError):
                pass
    return best


class Feed(Node):
    """Subscriptions + bookkeeping. Callbacks only count and store; everything else happens at the refresh (collect())."""

    def __init__(self):
        super().__init__("flow_monitor")
        be = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=16)
        tl = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL, history=HistoryPolicy.KEEP_LAST, depth=10)
        self.n = collections.defaultdict(int)
        self.seen = {}
        self.raw = {}
        self.esp = {}                       # latest esp32/* GPIO values (Pi side)
        self.clamp_seen = [0.0] * 7         # monotonic time of the last STATE that had the clamp bit of each axis set
        self.clamp_events = [0] * 7
        self.last_clamp_count = None
        self._esp_idx = None
        self.goals = {"arm": {}, "blade": {}}
        self.goal_stat = {k: {"succeeded": 0, "aborted": 0, "canceled": 0, "last": None, "t": 0.0, "base": False} for k in self.goals}
        self.limits = {}
        for key, topic, typ in (("joint_states", "/joint_states", JointState), ("cmd_vel", "/cmd_vel", Twist), ("odom", "/odom", Odometry),
                                ("arm_state", "/arm_controller/controller_state", JointTrajectoryControllerState),
                                ("ack_state", "/ackermann_steering_controller/controller_state", SteeringControllerStatus),
                                ("diag", "/sim_truth/diag", Float64MultiArray), ("truth", "/sim_truth/joint_states", JointState)):
            self.create_subscription(typ, topic, self._raw_cb(key), be, raw=True)
        self.create_subscription(DynamicJointState, "/dynamic_joint_states", self._dyn_cb, be, raw=True)
        self.create_subscription(GoalStatusArray, "/arm_controller/follow_joint_trajectory/_action/status", self._goal_cb("arm"), tl)
        self.create_subscription(GoalStatusArray, "/blade_controller/gripper_cmd/_action/status", self._goal_cb("blade"), tl)
        self.create_subscription(String, "/robot_description", self._urdf_cb, tl)

    def _raw_cb(self, key):
        def cb(msg):
            self.n[key] += 1
            self.seen[key] = time.monotonic()
            self.raw[key] = msg
        return cb

    def _dyn_cb(self, raw):
        now = time.monotonic()
        self.n["dyn"] += 1
        self.seen["dyn"] = now
        if self.n["dyn"] % DYN_EVERY:      # deserialise every DYN_EVERY-th message only (25 Hz): the rate is counted on all of them
            return
        msg = deserialize_message(raw, DynamicJointState)
        if self._esp_idx is None or self._esp_idx >= len(msg.joint_names) or msg.joint_names[self._esp_idx] != "esp32":
            self._esp_idx = msg.joint_names.index("esp32") if "esp32" in msg.joint_names else None
        if self._esp_idx is None:
            return
        iv = msg.interface_values[self._esp_idx]
        d = dict(zip(iv.interface_names, iv.values))
        self.esp = d
        mask = int(d.get("clamp_axes", 0.0))
        for i in range(7):
            if mask >> i & 1:
                self.clamp_seen[i] = now
                self.clamp_events[i] += 1

    def _goal_cb(self, key):
        def cb(msg):
            g = self.goals[key]
            gs = self.goal_stat[key]
            first = not gs["base"]
            for s in msg.status_list:
                gid = bytes(s.goal_info.goal_id.uuid)
                old = g.get(gid)
                g[gid] = s.status
                if first or old == s.status:
                    continue
                gs["last"], gs["t"] = STATUS.get(s.status, str(s.status)), time.monotonic()
                if s.status == 4:
                    gs["succeeded"] += 1
                elif s.status == 6:
                    gs["aborted"] += 1
                elif s.status == 5:
                    gs["canceled"] += 1
            gs["base"] = True
        return cb

    def _urdf_cb(self, msg):
        try:
            root = ET.fromstring(msg.data)
            for j in root.iter("joint"):
                lim = j.find("limit")
                if lim is not None:
                    self.limits[j.get("name")] = (float(lim.get("lower", "nan")), float(lim.get("upper", "nan")), float(lim.get("velocity", "nan")))
        except ET.ParseError:
            pass


class Rates:
    """Rate of a monotonically growing counter over a sliding window (~1.5 s)."""

    def __init__(self, win=1.5):
        self.win, self.h = win, collections.defaultdict(collections.deque)

    def update(self, key, count, now):
        h = self.h[key]
        h.append((now, count))
        while len(h) > 2 and now - h[1][0] >= self.win:
            h.popleft()
        t0, c0 = h[0]
        return (count - c0) / (now - t0) if now - t0 > 0.2 else float("nan")


def health(rate, expect, stale):
    if stale is None:
        return "idle"
    if stale > 1.0:
        return "bad"
    if rate != rate:
        return "ok"
    r = rate / expect
    return "ok" if r >= 0.9 else "warn" if r >= 0.5 else "bad"


class Collector:
    """Turns the Feed into one dict of display values (called at the refresh rate)."""

    def __init__(self, feed):
        self.f, self.r = feed, Rates()
        self.temp, self.temp_t = None, 0.0
        self.slip_hist = collections.deque()
        self.clamp_hist = collections.deque()

    def collect(self):
        f, now = self.f, time.monotonic()
        d = {"t": now, "rate": {}, "stale": {}}
        for k in ("joint_states", "cmd_vel", "odom", "arm_state", "ack_state", "dyn", "diag", "truth"):
            d["rate"][k] = self.r.update(k, f.n[k], now)
            d["stale"][k] = None if k not in f.seen else now - f.seen[k]
        msg = lambda k, typ: deserialize_message(f.raw[k], typ) if k in f.raw else None
        js, tr, ast, kst, dg = (msg("joint_states", JointState), msg("truth", JointState), msg("arm_state", JointTrajectoryControllerState),
                                msg("ack_state", SteeringControllerStatus), msg("diag", Float64MultiArray))
        D = list(dg.data) if dg is not None else []
        D += [float("nan")] * (26 - len(D))
        d["diag"] = D
        d["diag_ok"] = dg is not None and len(dg.data) >= 26
        # serial frame rates (sim) from the cumulative counters in /sim_truth/diag
        for k, i in (("cmd_serial", 16), ("state_serial", 17)):
            d["rate"][k] = self.r.update(k, D[i], now) if d["diag_ok"] else float("nan")
        d["bad_rate"] = self.r.update("bad", D[15], now) if d["diag_ok"] else float("nan")
        # per axis: command (Pi), reported (Pi), truth (sim)
        jp = dict(zip(js.name, js.position)) if js else {}
        jv = dict(zip(js.name, js.velocity)) if js else {}
        tp = dict(zip(tr.name, tr.position)) if tr else {}
        tv = dict(zip(tr.name, tr.velocity)) if tr else {}
        tt = dict(zip(tr.name, tr.effort)) if tr else {}
        cmd = {}
        if ast is not None:
            ref = dict(zip(ast.joint_names, ast.reference.positions)) if len(ast.reference.positions) else {}
            cmd.update({a: ref.get(AXIS_JOINT[a]) for a in ("lift", "shoulder", "elbow", "wrist")})
        if kst is not None:
            cmd["steer"] = kst.steering_angle_command[0] if len(kst.steering_angle_command) else None
            cmd["drive"] = sum(kst.linear_velocity_command) / len(kst.linear_velocity_command) if len(kst.linear_velocity_command) else None
        ax = {}
        for a in AXES:
            j = AXIS_JOINT[a]
            if a == "drive":
                rep = 0.5 * (jv.get("rear_right_wheel_joint", float("nan")) + jv.get("rear_left_wheel_joint", float("nan"))) if js else None
                tru = 0.5 * (tv.get("rear_right_wheel_joint", float("nan")) + tv.get("rear_left_wheel_joint", float("nan"))) if tr else None
            elif a == "steer":
                rep = jp.get(j) if js else None
                tru = D[24] if d["diag_ok"] else None
            else:
                rep, tru = (jp.get(j) if js else None), (tp.get(j) if tr else None)
            ax[a] = {"cmd": cmd.get(a), "rep": rep, "truth": tru}
        d["nut_truth"] = tp.get("steering_nut_joint")
        for i, a in enumerate(("lift", "shoulder", "elbow", "steer")):
            e = tt.get(("lift_joint", "shoulder_joint", "elbow_joint", "steering_nut_joint")[i]) if tr else None
            tpo = D[18 + i]
            ax[a]["tau"], ax[a]["tpo"] = e, tpo
            ax[a]["pct"] = abs(e) / tpo * 100 if e is not None and tpo == tpo and tpo > 1e-9 else None
            ax[a]["slips"] = D[3 + i]
        ax["drive"].update({"duty": D[22], "tm": D[23]})
        for i, a in enumerate(AXES):
            ax[a]["clamp"] = (now - f.clamp_seen[i]) < 1.5
            ax[a]["clamp_events"] = f.clamp_events[i]
        d["ax"] = ax
        d["limits"] = {a: (f.limits.get(AXIS_JOINT[a]) or (None, None, None)) for a in AXES}
        d["esp"] = dict(f.esp)
        d["goals"] = {k: dict(v, active=sum(1 for s in f.goals[k].values() if s in (1, 2, 3))) for k, v in f.goal_stat.items()}
        if now - self.temp_t > 1.0:
            self.temp, self.temp_t = cpu_temp(), now
        d["temp"] = self.temp
        d["run"] = self.run_status()
        return d

    def run_status(self):
        """the campaign runner / rig writes what is running (run id, group, target, tank, step) into this file; read when it changes"""
        try:
            m = os.stat(RUN_STATUS).st_mtime
            if m != getattr(self, "_rs_m", None):
                self._rs_m, self._rs = m, json.load(open(RUN_STATUS))
            st = self._rs
            if time.time() - st.get("t", 0) > 600:
                return None
            return st
        except (OSError, ValueError, AttributeError):
            return None


# ---------------------------------------------------------------------------------------------------------------------------------
# Drawing. A tiny scene graph (rectangles, lines/arrows, text) with two backends: tkinter Canvas (the live window: native text, only the
# items whose value changed are touched, so the window costs a few percent of a core) and PIL (the headless PNG of the same scene).
W, H = 1600, 940
FONT = {False: "DejaVu Sans", True: "DejaVu Sans Mono"}
TTF = "/usr/share/fonts/truetype/dejavu/DejaVuSans{}.ttf"
TTFM = "/usr/share/fonts/truetype/dejavu/DejaVuSansMono{}.ttf"
ANCH = {"n": "ma", "s": "md", "e": "rm", "w": "lm", "center": "mm", "ne": "ra", "nw": "la", "se": "rd", "sw": "ld"}


def fpx(pt):
    return max(7, int(round(pt * 100 / 72)))


class Item:
    def __init__(self, scene, kind, **p):
        self.scene, self.kind, self.p, self.h = scene, kind, p, None

    def set(self, **kw):
        ch = {k: v for k, v in kw.items() if self.p.get(k) != v}
        if ch:
            self.p.update(ch)
            self.scene.sync(self, ch)


class Panel:
    """data coordinates (x right, y UP, 0..xmax / 0..ymax) -> pixels of a rectangle of the window"""

    def __init__(self, sc, x0, y0, w, h, xmax=100.0, ymax=100.0):
        self.sc, self.x0, self.y0, self.w, self.h, self.xm, self.ym = sc, x0, y0, w, h, xmax, ymax

    def X(self, x):
        return self.x0 + x / self.xm * self.w

    def Y(self, y):
        return self.y0 + (self.ym - y) / self.ym * self.h

    def rect(self, x, y, w, h, fill="", outline="", lw=1.0, dash=None):
        return self.sc.add(Item(self.sc, "rect", x0=self.X(x), y0=self.Y(y + h), x1=self.X(x + w), y1=self.Y(y), fill=fill, outline=outline, lw=lw, dash=dash))

    def line(self, a, b, color="#888888", lw=1.0, arrow=False, dash=None):
        return self.sc.add(Item(self.sc, "line", x0=self.X(a[0]), y0=self.Y(a[1]), x1=self.X(b[0]), y1=self.Y(b[1]), color=color, lw=lw, arrow=arrow, dash=dash))

    def text(self, x, y, s, pt=7.0, bold=False, mono=False, anchor="center", color="#000000", justify="left"):
        return self.sc.add(Item(self.sc, "text", x=self.X(x), y=self.Y(y), text=s, px=fpx(pt), bold=bold, mono=mono, anchor=anchor, color=color, justify=justify))

    def span(self, item, x0, x1):
        item.set(x0=self.X(min(x0, x1)), x1=self.X(max(x0, x1)))


class Scene:
    def __init__(self):
        self.items = []

    def add(self, it):
        self.items.append(it)
        self.create(it)
        return it

    def create(self, it):
        pass

    def sync(self, it, ch):
        pass


class TkScene(Scene):
    def __init__(self, root):
        import tkinter as tk
        import tkinter.font as tkfont
        self.tk, self.root = tk, root
        self.cv = tk.Canvas(root, width=W, height=H, bg="#fafafa", highlightthickness=0)
        self.cv.pack(fill="both", expand=True)
        self.fonts = {}
        self.tkfont = tkfont
        super().__init__()

    def font(self, it):
        k = (it.p["px"], it.p["bold"], it.p["mono"])
        if k not in self.fonts:
            self.fonts[k] = self.tkfont.Font(family=FONT[k[2]], size=-k[0], weight="bold" if k[1] else "normal")
        return self.fonts[k]

    @staticmethod
    def dash(d):
        return d if d else ()

    def create(self, it):
        p, cv = it.p, self.cv
        if it.kind == "rect":
            it.h = cv.create_rectangle(p["x0"], p["y0"], p["x1"], p["y1"], fill=p["fill"], outline=p["outline"], width=p["lw"], dash=self.dash(p["dash"]))
        elif it.kind == "line":
            it.h = cv.create_line(p["x0"], p["y0"], p["x1"], p["y1"], fill=p["color"], width=p["lw"], dash=self.dash(p["dash"]),
                                  arrow="last" if p["arrow"] else "none", arrowshape=(11, 13, 5))
        else:
            it.h = cv.create_text(p["x"], p["y"], text=p["text"], font=self.font(it), anchor=p["anchor"], fill=p["color"], justify=p["justify"])

    def sync(self, it, ch):
        p, cv = it.p, self.cv
        if it.kind == "rect":
            if {"x0", "y0", "x1", "y1"} & set(ch):
                cv.coords(it.h, p["x0"], p["y0"], p["x1"], p["y1"])
            cv.itemconfigure(it.h, fill=p["fill"], outline=p["outline"], width=p["lw"], dash=self.dash(p["dash"]))
        elif it.kind == "line":
            cv.itemconfigure(it.h, fill=p["color"], width=p["lw"], dash=self.dash(p["dash"]))
        else:
            cv.itemconfigure(it.h, text=p["text"], fill=p["color"])


class PilScene(Scene):
    def __init__(self):
        super().__init__()
        self.fonts = {}

    def font(self, p):
        from PIL import ImageFont
        k = (p["px"], p["bold"], p["mono"])
        if k not in self.fonts:
            self.fonts[k] = ImageFont.truetype((TTFM if k[2] else TTF).format("-Bold" if k[1] else ""), k[0])
        return self.fonts[k]

    def save(self, path):
        from PIL import Image, ImageDraw
        im = Image.new("RGB", (W, H), "#fafafa")
        d = ImageDraw.Draw(im)
        for it in self.items:
            p = it.p
            if it.kind == "rect":
                if p["x1"] - p["x0"] >= 0.5:
                    d.rectangle([p["x0"], p["y0"], p["x1"], p["y1"]], fill=p["fill"] or None, outline=p["outline"] or None, width=max(1, int(round(p["lw"]))))
            elif it.kind == "line":
                self.pil_line(d, p)
            else:
                d.multiline_text((p["x"], p["y"]), p["text"], fill=p["color"], font=self.font(p), anchor=ANCH[p["anchor"]], align=p["justify"])
        im.save(path)

    @staticmethod
    def pil_line(d, p):
        x0, y0, x1, y1, w = p["x0"], p["y0"], p["x1"], p["y1"], max(1, int(round(p["lw"])))
        L = math.hypot(x1 - x0, y1 - y0) or 1.0
        ux, uy = (x1 - x0) / L, (y1 - y0) / L
        end = L - (11 if p["arrow"] else 0)
        if p["dash"]:
            t = 0.0
            while t < end:
                d.line([x0 + ux * t, y0 + uy * t, x0 + ux * min(t + 4 * w, end), y0 + uy * min(t + 4 * w, end)], fill=p["color"], width=w)
                t += 7 * w
        else:
            d.line([x0, y0, x0 + ux * end, y0 + uy * end], fill=p["color"], width=w)
        if p["arrow"]:
            bx, by = x1 - ux * 13, y1 - uy * 13
            d.polygon([(x1, y1), (bx - uy * 5, by + ux * 5), (bx + uy * 5, by - ux * 5)], fill=p["color"])


def build(sc):
    """the whole picture; returns the handles render() updates"""
    G = {"boxes": {}, "arrows": {}, "stat": {}, "cols": {}}
    F = Panel(sc, 8, 24, 1042, 566)
    S = Panel(sc, 1068, 24, 524, 566)
    B = Panel(sc, 8, 600, 1584, 334, 7.0, 100.0)
    G["title"] = sc.add(Item(sc, "text", x=W / 2 - 150, y=11, text="", px=fpx(10), bold=True, mono=False, anchor="center", color="#000000", justify="center"))
    G["run"] = sc.add(Item(sc, "text", x=W - 8, y=11, text="", px=fpx(8.5), bold=True, mono=True, anchor="e", color="#1f4f8f", justify="right"))
    mono = True

    def box(name, x, y, w, h, title, sub="", fc="#ffffff", ec="#444444", lw=1.2, live=False, fs=7.2):
        F.rect(x, y, w, h, fill=fc, outline=ec, lw=lw)
        F.text(x + w / 2, y + h - 1.0, title, fs, bold=True, anchor="n")
        t = F.text(x + w / 2, y + h - 4.4, sub, fs - 0.8, mono=True, anchor="n", justify="center") if (sub or live) else None
        G["boxes"][name] = t
        return t

    box("rig", 1, 82, 41, 16, "rig / MoveIt replay  (also teleop / row_drive)", fc="#fdf6e3", live=True)
    box("consumers", 47, 84, 52, 14, "consumers (RViz, MoveIt, rig, EKF)", "/joint_states  /odom  controller_state", fc="#f2f2f2")
    box("blade", 1, 60, 17, 15, "blade_controller", "gripper action", fc="#e8f3ef")
    box("arm", 20, 60, 23, 15, "arm_controller", "JTC pos + vel", fc="#e8f3ef")
    box("ack", 45, 60, 29, 15, "ackermann_steering_ctrl", "2 wheel vel + 2 kingpins", fc="#e8f3ef")
    box("jsb", 76, 60, 23, 15, "joint_state_broadcaster", fc="#e8f3ef", live=True)
    box("cm", 1, 39, 98, 15, "controller_manager @100 Hz  +  GreenhouseRobotSystem (hardware plugin)", fc="#d4ebe6", ec="#1c5c52", lw=2.0, live=True)
    box("serial", 19, 28, 62, 7.5, "2 serial links, arm + base ESP32  (USB 921600 on the robot, pty in the simulation)", fc="#fbeaea", ec=RED, lw=1.6, live=True)
    box("core", 19, 15.5, 62, 9, "ESP32 firmware core (firmware_core.hpp)", fc="#e8edfb", ec=BLUE, lw=2.0, live=True)
    mx = {}
    for i, a in enumerate(AXES):
        x = 1 + i * 14.1
        box("m_" + a, x, 0.8, 13.0, 10.2, {"steer": "steering nut"}.get(a, a), fc="#ffffff", live=True, fs=7.0)
        mx[a] = x + 6.5

    def arrow(key, a, b, label=None, lx=0.0, ly=0.0, anchor="w"):
        ln = F.line(a, b, GREY, 1.1, arrow=True)
        t = F.text((a[0] + b[0]) / 2 + lx, (a[1] + b[1]) / 2 + ly, "", 6.8, mono=True, anchor=anchor) if label else None
        G["arrows"][key] = (ln, t)

    arrow("act_arm", (14, 82), (28, 75))
    arrow("cmd_vel", (30, 82), (56, 75))
    arrow("act_blade", (5, 82), (7, 75))
    arrow("arm_state", (40, 75), (56, 84), True, lx=3, ly=-1)
    arrow("odom", (70, 75), (70, 84), True, lx=0.8)
    arrow("joint_states", (92, 75), (92, 84), True, lx=-1, anchor="e")
    for k, xx in (("blade", 9), ("arm", 31), ("ack", 59)):
        arrow("down_" + k, (xx, 60), (xx, 54))
    arrow("up_jsb", (87, 54), (87, 60))
    arrow("ser_cmd", (35, 39), (35, 35.5), True, lx=-1.5, anchor="e")
    arrow("ser_cmd2", (35, 28), (35, 24.5))
    arrow("ser_state", (65, 35.5), (65, 39), True, lx=1.5)
    arrow("ser_state2", (65, 24.5), (65, 28))
    for a in AXES:
        arrow("mot_" + a, (min(max(mx[a], 25), 75), 15.5), (mx[a], 11))

    # status panel
    S.rect(0.5, 0.5, 99, 99, fill="#ffffff", outline="#999999")
    S.text(3, 97, "status", 9, bold=True, anchor="w")
    S.text(97, 97, "Pi = read on the Pi side   (sim) = simulator process   local = this PC", 5.8, anchor="e", color="#666666")
    rows = [("link_ok", "Pi"), ("enabled", "Pi"), ("E-stop", "Pi"), ("watchdog", "Pi"), ("fault code", "Pi"), ("position_valid arm", "Pi"),
            ("position_valid steer", "Pi"), ("homing / battery", "Pi"), ("queue depth", "Pi"), ("clamp_count (+/s)", "Pi"),
            ("clamp mask (1.5 s)", "Pi"), ("resync count", "(sim)"), ("clock offset", "Pi"), ("link delay", "Pi"), ("bad frames", "(sim)"),
            ("RTF  /  physics lag", "(sim)"), ("CPU temperature", "local")]
    y = 91.0
    for name, src in rows:
        S.text(3, y, name, 7.4, mono=True, anchor="w")
        S.text(97, y, src, 6.0, anchor="e", color="#777777")
        G["stat"][name] = S.text(50, y, "", 7.8, bold=True, mono=True, anchor="w")
        y -= 5.1
    G["stat"]["_goals"] = S.text(3, 3.5, "", 7.0, mono=True, anchor="sw")

    # per-axis columns
    for i, a in enumerate(AXES):
        x0, w = i + 0.05, 0.9
        B.rect(x0, 2, w, 96, fill="#ffffff", outline="#bbbbbb")
        B.text(x0 + 0.04, 96, f"{a}  [{UNIT[a][0]}]", 8.2, bold=True, anchor="nw")
        c = {"pos": {}, "val": {}}
        bx, bw = x0 + 0.17, 0.46
        c["bx"], c["bw"] = bx, bw
        for r, (lab, ypos) in enumerate((("cmd", 85), ("rep", 78), ("truth", 71))):
            B.text(x0 + 0.04, ypos, lab, 6.8, mono=True, anchor="w")
            B.rect(bx, ypos - 2, bw, 4, fill="#eeeeee", outline="#cccccc", lw=0.6)
            c["pos"][lab] = B.rect(bx, ypos - 2, 0.0, 4, fill=[BLUE, "#d9822b", "#222222"][r])
            c["val"][lab] = B.text(x0 + w - 0.03, ypos, "", 6.9, mono=True, anchor="e")
        ex0, ew = bx + 0.07, bw - 0.07
        for lab, ypos in (("truth-cmd", 59), ("rep-truth", 52)):
            B.text(x0 + 0.04, ypos, lab, 6.0, mono=True, anchor="w")
            B.rect(ex0, ypos - 2, ew, 4, fill="#eeeeee", outline="#cccccc", lw=0.6)
            B.line((ex0 + ew / 2, ypos - 2.6), (ex0 + ew / 2, ypos + 2.6), "#888888", 1.0)
            c["pos"][lab] = B.rect(ex0 + ew / 2, ypos - 1.6, 0.0, 3.2, fill=GREEN)
            c["val"][lab] = B.text(x0 + w - 0.03, ypos, "", 6.9, mono=True, anchor="e")
        c["ex0"], c["ew"] = ex0, ew
        B.text(x0 + 0.04, 44.5, f"error bars: +-{ERR_SCALE[a] * UNIT[a][1]:g} {UNIT[a][0]}", 5.6, anchor="w", color="#777777")
        if a in ("lift", "shoulder", "elbow", "steer", "drive"):
            B.text(x0 + 0.04, 36, "duty" if a == "drive" else "T/Tpo", 6.6, mono=True, anchor="w")
            B.rect(bx, 34, bw, 4, fill="#eeeeee", outline="#cccccc", lw=0.6)
            c["tq"] = B.rect(bx, 34, 0.0, 4, fill=GREEN)
            if a != "drive":
                B.line((bx + bw * 100 / 120, 33), (bx + bw * 100 / 120, 39), "#555555", 1.2)    # 100 % of T_po
            c["tq_v"] = B.text(x0 + w - 0.03, 36, "", 6.9, mono=True, anchor="e")
            B.text(x0 + 0.04, 29, "(sim)  duty and motor torque" if a == "drive" else "(sim)  % of T_po(w), tick = 100 %", 5.4, anchor="w", color="#777777")
        else:
            B.text(x0 + 0.04, 36, "hobby servo: no torque model output", 5.8, anchor="w", color="#777777")
        c["slip"] = B.text(x0 + 0.04, 22, "", 7.4, bold=True, mono=True, anchor="w")
        c["clamp"] = B.text(x0 + 0.04, 12, "", 7.4, bold=True, mono=True, anchor="w")
        G["cols"][a] = c
    G["F"], G["S"], G["B"] = F, S, B
    return G


STY = {"ok": (GREEN, 2.4, None), "warn": (AMBER, 3.4, None), "bad": (RED, 4.4, None), "idle": (GREY, 1.2, (4, 3))}
TXT = {"ok": "#1f7a3a", "warn": "#b07800", "bad": RED, "idle": "#777777"}


def fmt(v, n=1, unit=""):
    return "  --" if v is None or v != v else f"{v:.{n}f}{unit}"


def render(G, d, hist):
    rate, stale, esp, ax, diag = d["rate"], d["stale"], d["esp"], d["ax"], d["diag"]
    sim_ok, have = d["diag_ok"], bool(d["esp"])
    link_ok = esp.get("link_ok") == 1.0
    G["title"].set(text=f"flow monitor    ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0')}    {time.strftime('%H:%M:%S')}")
    rs = d.get("run")
    G["run"].set(text="  |  ".join(str(rs[k]) for k in ("run", "group", "target", "tank", "step") if rs.get(k)) if rs else "")

    def style(key, state, text=None):
        ln, t = G["arrows"][key]
        col, lw, dash = STY[state]
        ln.set(color=col, lw=lw, dash=dash)
        if t is not None and text is not None:
            t.set(text=text, color=col if state != "idle" else "#777777")

    hz = lambda k: health(rate[k], EXPECT[k], stale.get(k))
    show = lambda r: "  --" if r != r else f"{r:3.0f}"      # whole Hz: the window changes only when the rate really changes
    gl, now = d["goals"], time.monotonic()

    def goal_state(g):
        if g["active"]:
            return "ok"
        if g["last"] == "aborted" and now - g["t"] < 30:
            return "bad"
        return "ok" if g["last"] in ("succeeded", "canceled") and now - g["t"] < 30 else "idle"

    rig = []
    for key, nm, g in (("act_arm", "FollowJointTrajectory", gl["arm"]), ("act_blade", "gripper_cmd", gl["blade"])):
        last = f"{g['last']} {int(now - g['t'])}s ago" if g["last"] else "no goal yet"
        style(key, goal_state(g))
        rig.append(f"{nm:<22s} active {g['active']}  ok {g['succeeded']}  abort {g['aborted']}  ({last})")
    cv = "idle" if stale.get("cmd_vel") is None or stale["cmd_vel"] > 1.0 else "ok"
    style("cmd_vel", cv)
    rig.append(f"{'/cmd_vel':<22s} {show(rate['cmd_vel']) + ' Hz' if cv == 'ok' else 'idle'}")
    G["boxes"]["rig"].set(text="\n".join(rig))
    style("arm_state", hz("arm_state"), f"controller_state {show(rate['arm_state'])} Hz")
    style("odom", hz("odom"), f"/odom {show(rate['odom'])} Hz")
    style("joint_states", hz("joint_states"), f"/joint_states\n{show(rate['joint_states'])} Hz")
    for k in ("down_blade", "down_arm", "down_ack", "up_jsb"):
        style(k, "bad" if have and not link_ok else ("ok" if have else "idle"))
    bad_recent = d["bad_rate"] == d["bad_rate"] and d["bad_rate"] > 0.05
    sc = health(rate["cmd_serial"], EXPECT["cmd_serial"], stale.get("diag")) if sim_ok else "idle"
    ss = health(rate["state_serial"], EXPECT["state_serial"], stale.get("diag")) if sim_ok else "idle"
    if have and not link_ok:
        sc = ss = "bad"
    elif bad_recent and sc == "ok":
        sc = ss = "warn"
    style("ser_cmd", sc, f"COMMAND {show(rate['cmd_serial'])}/s (sim)")
    style("ser_cmd2", sc)
    style("ser_state", ss, f"STATE {show(rate['state_serial'])}/s (sim)")
    style("ser_state2", ss)
    Bx = G["boxes"]
    Bx["jsb"].set(text=f"/dynamic_joint_states\n{show(rate['dyn'])} Hz")
    co, ld = esp.get("clock_offset_us"), esp.get("link_delay_us")
    Bx["cm"].set(text=f"read()/write() every 10 ms     link_ok {int(link_ok)}     clock offset {fmt(co / 1e3 if co is not None else None, 0, ' ms')}     "
                      f"link delay {fmt(ld / 1e3 if ld is not None else None, 1, ' ms')}\nesp32/* GPIO state interfaces ride on /dynamic_joint_states ({show(rate['dyn'])} Hz)")
    Bx["serial"].set(text=f"COMMAND  Pi -> ESP32 {show(rate['cmd_serial'])}/s      STATE  ESP32 -> Pi {show(rate['state_serial'])}/s      bad frames {fmt(diag[15], 0)}  (sim)")
    Bx["core"].set(text=f"queue depth {fmt(esp.get('queue_depth'), 0)}   clamp_count {fmt(esp.get('clamp_count'), 0)}   resync {fmt(diag[12], 0)} (sim)   "
                        f"fault {fmt(esp.get('fault_code'), 0)}\nsetpoint queue, v/a limiter, step-loss re-base, drive loop, watchdog 200 ms")
    for a in AXES:
        c = ax[a]
        if a in ("lift", "shoulder", "elbow", "steer"):
            pct, sl = c["pct"], c["slips"]
            Bx["m_" + a].set(text=f"{fmt(pct, 0, ' %')} of T_po\nslips {fmt(sl, 0)} (sim)")
            state = "bad" if sl == sl and sl > 0 else ("warn" if pct is not None and pct > 80 else ("ok" if pct is not None else "idle"))
        elif a == "drive":
            Bx["m_" + a].set(text=f"duty {fmt(c['duty'] * 100 if c['duty'] == c['duty'] else None, 0, ' %')}\nT {fmt(c['tm'], 2, ' N m')} (sim)")
            state = "ok" if sim_ok else "idle"
        else:
            Bx["m_" + a].set(text="servo PWM\n(no torque model)")
            state = "ok" if sim_ok else "idle"
        if esp.get("estop") == 1.0 or esp.get("fault") == 1.0:
            state = "bad"
        style("mot_" + a, state)

    St = G["stat"]

    def put(key, text, state="ok"):
        St[key].set(text=text, color=TXT[state])

    def flag(key, val, good_text, bad_text, good):
        put(key, good_text if val else bad_text, "ok" if bool(val) == good else "bad") if have else put(key, "--", "idle")
    flag("link_ok", link_ok, "yes", "NO", True)
    put("enabled", "yes" if esp.get("enabled") == 1.0 else "no", "ok" if esp.get("enabled") == 1.0 else "warn") if have else put("enabled", "--", "idle")
    flag("E-stop", esp.get("estop") == 1.0, "PRESSED", "released", False)
    flag("watchdog", esp.get("watchdog") == 1.0, "TRIPPED", "ok", False)
    fc = esp.get("fault_code", 0.0)
    put("fault code", "none" if fc == 0 else f"{int(fc)}", "ok" if fc == 0 else "bad") if have else put("fault code", "--", "idle")
    flag("position_valid arm", esp.get("position_valid_arm") == 1.0, "valid", "NOT VALID", True)
    flag("position_valid steer", esp.get("position_valid_steer") == 1.0, "valid", "NOT VALID", True)
    put("homing / battery", f"{'HOMING' if esp.get('homing') == 1.0 else 'no'}  /  {fmt(esp.get('battery_v'), 1, ' V')}", "warn" if esp.get("homing") == 1.0 else "ok") if have else put("homing / battery", "--", "idle")
    qd = esp.get("queue_depth")
    put("queue depth", fmt(qd, 0), "idle" if qd is None else "ok" if qd >= 2 else "warn")
    cc = esp.get("clamp_count")
    hist.append((d["t"], cc if cc is not None else float("nan")))
    while len(hist) > 2 and d["t"] - hist[1][0] > 2.0:
        hist.popleft()
    dcc = (hist[-1][1] - hist[0][1]) / (hist[-1][0] - hist[0][0]) if len(hist) > 1 and hist[-1][0] > hist[0][0] and cc is not None else float("nan")
    put("clamp_count (+/s)", f"{fmt(cc, 0)}  ({fmt(dcc, 1)}/s)", "idle" if cc is None else "warn" if dcc == dcc and dcc > 0.2 else "ok")
    mask = "".join(n if ax[a]["clamp"] else "-" for n, a in zip("LSENWBD", AXES))
    put("clamp mask (1.5 s)", mask + "  (L S E N W B D)", "warn" if mask.strip("-") else "ok")
    put("resync count", fmt(diag[12], 0), "idle" if not sim_ok else "warn" if diag[12] > 0 else "ok")
    put("clock offset", fmt(co / 1e3 if co is not None else None, 1, " ms"), "ok" if have else "idle")
    put("link delay", fmt(ld / 1e3 if ld is not None else None, 1, " ms"), "idle" if ld is None else "bad" if ld > 15000 else "warn" if ld > 8000 else "ok")
    put("bad frames", f"{fmt(diag[15], 0)}  ({fmt(d['bad_rate'], 1)}/s)", "idle" if not sim_ok else "bad" if diag[15] > 0 else "ok")
    rtf, lag = diag[0], diag[1]
    put("RTF  /  physics lag", f"{fmt(rtf, 2)}  /  {fmt(lag, 0, ' ms')}", "idle" if not sim_ok else "ok" if rtf >= 0.95 and lag <= 20 else "bad")
    T = d["temp"]
    put("CPU temperature", fmt(T, 0, " C") + ("  (guard 85/70)" if T is not None else ""), "idle" if T is None else "bad" if T >= 85 else "warn" if T >= 75 else "ok")
    nut = d["nut_truth"]
    St["_goals"].set(text=f"steering nut truth {fmt(nut * 1e3 if nut is not None else None, 2, ' mm')} (sim)     sim time {fmt(diag[14], 0, ' s')}")

    Bp = G["B"]
    for a in AXES:
        c, col = ax[a], G["cols"][a]
        u, k = UNIT[a]
        lo, hi, vel = d["limits"][a]
        if a == "drive":
            vm = vel if vel and vel == vel else DEFAULT_RANGE["drive"][1]
            lo, hi = -vm, vm
        if lo is None or lo != lo or hi != hi:
            lo, hi = DEFAULT_RANGE[a]
        span = (hi - lo) or 1.0
        for lab in ("cmd", "rep", "truth"):
            v = c[lab]
            if v is None or v != v:
                Bp.span(col["pos"][lab], col["bx"], col["bx"])
                col["val"][lab].set(text="   --")
            else:
                Bp.span(col["pos"][lab], col["bx"], col["bx"] + min(max((v - lo) / span, 0.0), 1.0) * col["bw"])
                col["val"][lab].set(text=f"{v * k:9.3f}")
        e = {"truth-cmd": c["truth"] - c["cmd"] if c["truth"] is not None and c["cmd"] is not None else None,
             "rep-truth": c["rep"] - c["truth"] if c["rep"] is not None and c["truth"] is not None else None}
        xc = col["ex0"] + col["ew"] / 2
        for lab, ev in e.items():
            bar, txt = col["pos"][lab], col["val"][lab]
            if ev is None or ev != ev:
                Bp.span(bar, xc, xc)
                txt.set(text="   --")
                continue
            r = max(min(ev / ERR_SCALE[a], 1.0), -1.0)
            Bp.span(bar, xc, xc + r * col["ew"] / 2)
            ar = abs(ev) / ERR_SCALE[a]
            bar.set(fill=GREEN if ar <= 1 else AMBER if ar <= 2 else RED)
            txt.set(text=f"{ev * k:+9.4f}")
        if "tq" in col:
            if a == "drive":
                duty = c["duty"]
                Bp.span(col["tq"], col["bx"], col["bx"] + (min(abs(duty), 1.0) if duty == duty else 0.0) * col["bw"])
                col["tq"].set(fill=BLUE)
                col["tq_v"].set(text=fmt(duty * 100 if duty == duty else None, 0, " %"))
                col["slip"].set(text=f"motor torque {fmt(c['tm'], 2, ' N m')}", color="#000000")
            else:
                pct = c["pct"]
                Bp.span(col["tq"], col["bx"], col["bx"] + (min(pct, 120.0) / 120.0 if pct is not None else 0.0) * col["bw"])
                col["tq"].set(fill=GREEN if pct is None or pct < 80 else AMBER if pct <= 100 else RED)
                col["tq_v"].set(text=fmt(pct, 0, " %"))
                sl = c["slips"]
                col["slip"].set(text=f"slips {fmt(sl, 0)}", color=RED if sl == sl and sl > 0 else "#1f7a3a")
        col["clamp"].set(text="CLAMPING" if c["clamp"] else f"clamp events {c['clamp_events']}", color=AMBER if c["clamp"] else "#777777")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--png", help="write one frame to this PNG (headless, PIL) and exit")
    ap.add_argument("--png-after", type=float, default=3.0, help="seconds of collection before the frame (default 3)")
    ap.add_argument("--dump", type=float, default=0.0, help="print measured rates for N seconds and exit (no figure)")
    ap.add_argument("--hz", type=float, default=5.0, help="refresh rate of the window (default 5)")
    args, ros_args = ap.parse_known_args()
    rclpy.init(args=ros_args or None)
    stop = threading.Event()
    for sg in (signal.SIGINT, signal.SIGTERM):       # rclpy's own handlers would leave the Tk loop running
        signal.signal(sg, lambda *_: stop.set())
    feed = Feed()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(feed)
    def spin():
        # drain in batches every 25 ms (queue depth 16 holds 0.16 s of a 100 Hz topic): one wake-up then serves every topic, instead of
        # ~640 wake-ups/s with one wait set each (measured: 24 % -> a few % of a core)
        while not stop.is_set():
            time.sleep(0.025)
            idle = 0
            while idle < 2 and not stop.is_set():
                before = sum(feed.n.values())
                ex.spin_once(timeout_sec=0.001)
                idle = idle + 1 if sum(feed.n.values()) == before else 0
    th = threading.Thread(target=spin, daemon=True)
    th.start()
    col = Collector(feed)
    hist = collections.deque()
    print(f"flow_monitor: ROS_DOMAIN_ID={os.environ.get('ROS_DOMAIN_ID', '0 (unset)')}", flush=True)
    try:
        if args.dump:
            t_end = time.monotonic() + args.dump
            while time.monotonic() < t_end and not stop.is_set():
                time.sleep(1.0)
                d = col.collect()
                print("  ".join(f"{k} {v:6.1f}" for k, v in d["rate"].items()) + f"   esp32 gpio: {len(d['esp'])} interfaces", flush=True)
            return
        if args.png:
            sc = PilScene()
            G = build(sc)
            t_end = time.monotonic() + args.png_after
            while time.monotonic() < t_end and not stop.is_set():
                time.sleep(0.2)
                render(G, col.collect(), hist)
            sc.save(args.png)
            print(f"flow_monitor: wrote {args.png}", flush=True)
            return
        if not os.environ.get("DISPLAY"):
            print("flow_monitor: no DISPLAY, nothing to show (use --png for a headless frame)", file=sys.stderr)
            return
        import tkinter as tk
        root = tk.Tk()
        root.title("greenhouse flow monitor")
        root.geometry(f"{W}x{H}")
        sc = TkScene(root)
        G = build(sc)

        def tick():
            if stop.is_set():
                root.destroy()
                return
            render(G, col.collect(), hist)
            root.after(int(1000 / args.hz), tick)
        root.protocol("WM_DELETE_WINDOW", root.destroy)
        root.after(100, tick)
        root.mainloop()
    finally:
        ex.shutdown()
        th.join(timeout=2.0)
        feed.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
