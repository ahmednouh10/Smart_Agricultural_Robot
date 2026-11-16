#!/usr/bin/env python3
"""Live plots of the mobile base while it drives in Gazebo (mode:=effort). Sim time, updated 5 times per second.

layout "base" (last 20 s):
  1. speed: commanded, true (ground truth) and rear wheel speed x r
  2. drive-motor torque T_axle / (n eta) with the motor's rated and stall lines (motors.yaml)
  3. drive-motor operating point on its torque-speed curve (last 3 s)
  4. normal force on the rear wheels (wheel-joint FT sensors)
  5. slip of the rear wheels: (wheel speed x r - true speed) / (wheel speed x r)
  6. steering stepper torque vs its pull-out torque at the current speed
layout "paper" (whole run; the reference paper's Figs. 10-11, faint = raw, bold = 2nd-order 1 Hz low-pass):
  1. normal force on the rear-left wheel   2. displacement   3. linear velocity (ground truth)
  4. rear-left wheel torque   5. rear-left wheel angular velocity [deg/s]   6. motor operating point (last 3 s)

ros2 run greenhouse_robot_bringup live_plot.py [drive] [final_drive] [layout]
    drive: name in motors.yaml drive_options (empty = default_drive); final_drive: empty = the drive's ratio; layout: base | paper
"""
import collections, math, os, sys, threading
import matplotlib
matplotlib.use("TkAgg")
import matplotlib.pyplot as plt
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from scipy.signal import butter, lfilter
from sensor_msgs.msg import JointState
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist, WrenchStamped

R, G, WINDOW = 0.103, 9.81, 20.0
WHEEL_MASS = 1.560
arg = lambda i: sys.argv[i] if len(sys.argv) > i and sys.argv[i] and not sys.argv[i].startswith("--") else ""
MOT = yaml.safe_load(open(os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "config", "motors.yaml")))
DRV, STR = MOT["drive_options"][arg(1) or MOT["default_drive"]], MOT["steering"]
N_D = float(arg(2) or DRV["ratio"])
ETA = DRV["efficiency"]
PAPER = arg(3) == "paper"
LP = butter(2, 1.0 / 25.0)          # 2nd-order low-pass, 1 Hz at the 50 Hz plot sampling


def stamp(m):
    return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9


class Live(Node):
    def __init__(self):
        super().__init__("live_plot")
        self.data = collections.defaultdict(lambda: collections.deque(maxlen=20000))
        self.q, self.v_true, self.v_cmd, self.x0, self.x = {}, 0.0, 0.0, None, 0.0
        self.create_subscription(JointState, "/joint_states", self.on_js, 10)
        self.create_subscription(Odometry, "/ground_truth", self.on_gt, 10)
        self.create_subscription(Twist, "/cmd_vel", lambda m: setattr(self, "v_cmd", m.linear.x), 10)
        for w in ("rear_left", "rear_right"):
            self.create_subscription(WrenchStamped, f"/ft/{w}_wheel_joint", lambda m, w=w: self.on_ft(w, m), 10)
        self.now, self.last_js = 0.0, -1.0

    def on_gt(self, m):
        self.v_true = m.twist.twist.linear.x          # world x = along the lane / ramp direction (good enough below 5 deg)
        if self.x0 is None: self.x0 = m.pose.pose.position.x
        self.x = m.pose.pose.position.x - self.x0

    def on_js(self, m):
        now = stamp(m); self.now = now
        self.q = dict(zip(m.name, m.position))
        if now - self.last_js < 0.02: return              # 50 Hz is enough for plotting
        self.last_js = now
        e = dict(zip(m.name, m.effort)); v = dict(zip(m.name, m.velocity))
        w_wheel = 0.5 * (v["rear_left_wheel_joint"] + v["rear_right_wheel_joint"])
        motor = (e["rear_left_wheel_joint"] + e["rear_right_wheel_joint"]) / (N_D * ETA)
        w_r = w_wheel * R
        steer_t = (e["front_left_steering_joint"] + e["front_right_steering_joint"]) / (STR["ratio"] * STR["efficiency"])
        w_steer = STR["ratio"] * 0.5 * (v["front_left_steering_joint"] + v["front_right_steering_joint"])
        pull_out = STR["torque"] * max(0.0, 1 - abs(w_steer) / STR["max_speed"])
        for k, val in (("v_cmd", self.v_cmd), ("v_true", self.v_true), ("v_wheel", w_r), ("motor", motor),
                       ("w_motor", w_wheel * N_D * 60 / (2 * math.pi)), ("slip", (w_r - self.v_true) / w_r if abs(w_r) > 0.02 else 0.0),
                       ("steer", abs(steer_t)), ("pull_out", pull_out), ("x", self.x),
                       ("torque_rl", e["rear_left_wheel_joint"]), ("w_rl", math.degrees(v["rear_left_wheel_joint"]))):
            self.data[k].append((now, val))

    def on_ft(self, w, m):
        a = self.q.get(f"{w}_wheel_joint", 0.0)            # FT is in the spinning wheel frame: rotate to the parent
        fz = -math.sin(a) * m.wrench.force.x + math.cos(a) * m.wrench.force.z
        if stamp(m) - (self.data[f"N_{w}"][-1][0] if self.data[f"N_{w}"] else -1) >= 0.02:
            self.data[f"N_{w}"].append((stamp(m), WHEEL_MASS * G + fz))


def setup(ax):
    """Returns the plotted series: (axis index, data key, label, style, filtered?)."""
    rated, stall, w0 = DRV["rated"], DRV["torque"], DRV["max_speed"] * 60 / (2 * math.pi)
    if PAPER:
        series = [(0, "N_rear_left", "rear-left normal force", "C0", True), (1, "x", "displacement", "C0", False),
                  (2, "v_cmd", "commanded", "k--", False), (2, "v_true", "true speed", "C0", True),
                  (3, "torque_rl", "rear-left wheel torque", "C0", True), (4, "w_rl", "rear-left wheel", "C0", True)]
        ax[4].axhline(math.degrees(0.2 / R), color="0.3", ls=":", lw=1, label="2V/d = 111.25 deg/s")
        labels = ["normal force [N]", "displacement [m]", "linear velocity [m/s]", "wheel torque [N·m]",
                  "wheel angular velocity [deg/s]", "motor torque [N·m]"]
        op = 5
    else:
        series = [(0, "v_cmd", "commanded", "k--", False), (0, "v_true", "true speed", "C0", False),
                  (0, "v_wheel", "wheel speed x r", "C1", False), (1, "motor", "drive motor torque", "C0", False),
                  (3, "N_rear_left", "rear left", "C0", False), (3, "N_rear_right", "rear right", "C1", False),
                  (4, "slip", "rear slip", "C3", False), (5, "steer", "|steering stepper torque|", "C0", False),
                  (5, "pull_out", "pull-out torque", "r", False)]
        ax[1].axhline(rated, color="orange", ls="--", lw=1, label=f"rated {rated} N·m")
        ax[1].axhline(stall, color="r", ls=":", lw=1, label=f"stall {stall} N·m")
        labels = ["speed [m/s]", "drive motor torque [N·m]", "motor torque [N·m]", "rear normal force [N]", "slip [-]",
                  "steering torque [N·m]"]
        op = 2
    wc = np.linspace(0, w0, 50)
    ax[op].plot(wc, stall * (1 - wc / w0), "k", label="torque-speed limit")
    ax[op].axhline(rated, color="orange", ls="--", lw=1, label=f"rated {rated} N·m")
    pts = ax[op].scatter([], [], s=6, c="C0", label="operating point (last 3 s)")
    ax[op].set_xlim(0, w0 * 1.05); ax[op].set_ylim(0, stall * 1.1); ax[op].set_xlabel("motor speed [rpm]")
    lines = {}
    for i, k, lab, s, filt in series:
        if filt:
            lines[(k, "raw")] = ax[i].plot([], [], s, lw=0.5, alpha=0.3)[0]
        lines[(k, "f" if filt else "raw")] = ax[i].plot([], [], s, lw=2 if filt else 1.5, label=lab)[0]
    for a, lab in zip(ax, labels):
        a.set_ylabel(lab); a.grid(lw=0.3); a.legend(fontsize=7, loc="upper left")
    ax[4].set_xlabel("sim time [s]"); ax[5].set_xlabel("sim time [s]" if not PAPER else "motor speed [rpm]")
    return lines, pts, op


def main():
    rclpy.init(); node = Live()
    ex = SingleThreadedExecutor(); ex.add_node(node)

    def spin():
        try: ex.spin()
        except (ExternalShutdownException, rclpy.executors.ShutdownException): pass
    th = threading.Thread(target=spin); th.start()
    plt.ion(); fig, axs = plt.subplots(3, 2, figsize=(12, 8.5)); ax = axs.flatten()
    fig.canvas.manager.set_window_title(f"Mobile base live: {DRV['motor'].split(',')[0][:60]}, final drive {N_D:g}:1")
    lines, pts, op = setup(ax)
    plt.tight_layout()
    try:
        while plt.fignum_exists(fig.number):
            now = node.now; t_min = 0.0 if PAPER else now - WINDOW
            for (k, kind), ln in lines.items():
                d = [p for p in list(node.data[k]) if p[0] > t_min]
                if not d: continue
                t, y = np.array([p[0] for p in d]), np.array([p[1] for p in d])
                if kind == "f" and len(y) > 10: y = lfilter(*LP, y - y[0]) + y[0]
                ln.set_data(t, y)
            tw = [p for p in list(node.data["w_motor"]) if p[0] > now - 3]; tm = [p for p in list(node.data["motor"]) if p[0] > now - 3]
            k = min(len(tw), len(tm))
            if k: pts.set_offsets(np.c_[[p[1] for p in tw[-k:]], [p[1] for p in tm[-k:]]])
            for i, a in enumerate(ax):
                if i == op: continue
                a.set_xlim(max(0.0, t_min), max(WINDOW, now)); a.relim(); a.autoscale_view(scalex=False)
            if not PAPER: ax[1].set_ylim(min(-1.0, ax[1].get_ylim()[0]), max(DRV["torque"] * 1.1, ax[1].get_ylim()[1]))
            plt.pause(0.2)
    except KeyboardInterrupt:
        pass
    finally:   # clean shutdown: stop the spin thread BEFORE the interpreter exits (else: "terminate called ...")
        ex.shutdown(); node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()
        th.join(timeout=2.0); plt.close("all")


if __name__ == "__main__":
    main()
