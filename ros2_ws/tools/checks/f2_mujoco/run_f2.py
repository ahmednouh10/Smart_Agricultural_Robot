#!/usr/bin/env python3
"""F2 runtime test (MUJOCO_BASE_PLAN.md §13): checks the six pass rules against the running rig (rig.launch.py).
Writes f2_result.json next to this file. Simulation only: the rig has no hardware attached."""
import json, os, subprocess, time, threading
import numpy as np, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import JointState
from control_msgs.msg import SteeringControllerStatus

HERE = os.path.dirname(os.path.abspath(__file__))
R, V = 0.103, 0.2; W_REF = V / R                                   # expected mean rear-wheel speed [rad/s]
LIMIT = {"rear_right_wheel_joint": 9.86, "rear_left_wheel_joint": 9.86,
         "front_right_steering_joint": 13.73, "front_left_steering_joint": 13.73}
REAR, STEER = ["rear_right_wheel_joint", "rear_left_wheel_joint"], ["front_right_steering_joint", "front_left_steering_joint"]


def sh(cmd): return subprocess.run(cmd, shell=True, capture_output=True, text=True).stdout


class T(Node):
    def __init__(self):
        super().__init__("f2_test", parameter_overrides=[rclpy.parameter.Parameter("use_sim_time", value=True)])
        self.js, self.st, self.lock = [], [], threading.Lock()
        self.pub = self.create_publisher(Twist, "/cmd_vel", 10)
        self.create_subscription(JointState, "/joint_states", self.on_js, 100)
        self.create_subscription(SteeringControllerStatus, "/ackermann_steering_controller/controller_state", self.on_st, 10)

    def now(self): return self.get_clock().now().nanoseconds * 1e-9

    def on_js(self, m):
        t = m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec; d = dict(zip(m.name, zip(m.position, m.velocity, m.effort or [0.0] * len(m.name))))
        with self.lock: self.js.append((t, d))

    def on_st(self, m):
        with self.lock: self.st.append((self.now(), list(m.steering_angle_command)))

    def drive(self, v, w, dur):
        t0 = self.now(); tw = Twist(); tw.linear.x = v; tw.angular.z = w
        while self.now() - t0 < dur: self.pub.publish(tw); time.sleep(0.02)
        return t0, self.now()

    def window(self, t0, t1):
        with self.lock: return [d for t, d in self.js if t0 <= t <= t1]


def main():
    res = {}
    # rules 1-2: controllers active, chained, effort interfaces claimed
    for _ in range(60):
        lc = sh("ros2 control list_controllers")
        if all(f"{c}" in lc for c in ("joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller")) \
                and lc.count("active") >= 3: break
        time.sleep(1)
    hw = sh("ros2 control list_hardware_interfaces")
    clean = lambda s: __import__("re").sub(r"\x1b\[[0-9;]*m", "", s)
    lc, hw = clean(lc), clean(hw)
    active = {c: (c in lc and "active" in [l for l in lc.splitlines() if c in l][0]) for c in
              ("joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller")}
    chained = all(f"differential_effort_controller/{j}" in hw and "claimed" in [l for l in hw.splitlines() if f"differential_effort_controller/{j}" in l][0]
                  for j in REAR + STEER)
    effort_claimed = all(any(f"{j}/effort" in l and "claimed" in l and "differential_effort_controller/" not in l for l in hw.splitlines()) for j in REAR + STEER)
    res["rule1_active_and_chained"] = dict(active=active, chained=chained, PASS=all(active.values()) and chained)
    res["rule2_effort_claimed"] = dict(PASS=effort_claimed)
    if not res["rule1_active_and_chained"]["PASS"]:
        res["STOP"] = "rule 1 failed: F2 = no (stop condition)"; return res, lc, hw
    rclpy.init(); n = T(); threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    while not n.js: time.sleep(0.1)
    # rule 3: straight 0.2 m/s for 3 s
    t0, t1 = n.drive(V, 0.0, 3.0); w = n.window(t1 - 1.0, t1)
    wm = float(np.mean([0.5 * (d[REAR[0]][1] + d[REAR[1]][1]) for d in w]))
    res["rule3_wheel_speed"] = dict(mean_rad_s=wm, expected=W_REF, err_pct=100 * (wm / W_REF - 1), PASS=abs(wm / W_REF - 1) <= 0.05)
    # rule 4: turn 0.2 m/s, 0.3 rad/s for 3 s
    t2, t3 = n.drive(V, 0.3, 3.0); w = n.window(t3 - 1.0, t3)
    pos = [float(np.mean([d[j][0] for d in w])) for j in STEER]
    with n.lock: cmd = [s for t, s in n.st if t2 <= t <= t3]
    cmd = cmd[-1] if cmd else []
    ok4 = bool(cmd) and all(np.sign(p) == np.sign(c) and abs(p - c) <= 0.10 * abs(c) for p, c in zip(pos, cmd))
    res["rule4_steering"] = dict(kingpin_rad=pos, commanded_rad=cmd, PASS=ok4)
    # rule 6: stop publishing; wheel speed < 5 % within 0.5 s timeout + 1 s
    t4 = n.now(); time.sleep(2.5); w = n.window(t4 + 1.5, t4 + 2.0)
    ws = float(np.max([abs(0.5 * (d[REAR[0]][1] + d[REAR[1]][1])) for d in w])) if w else float("nan")
    res["rule6_timeout_stop"] = dict(speed_after_1p5s=ws, threshold=0.05 * W_REF, PASS=ws < 0.05 * W_REF)
    # rule 5: effort within limits over the whole run
    w = n.window(t0, n.now()); mx = {j: float(np.max([abs(d[j][2]) for d in w])) for j in LIMIT}
    res["rule5_effort_limits"] = dict(max_effort=mx, limits=LIMIT, PASS=all(mx[j] <= LIMIT[j] + 1e-6 for j in LIMIT))
    res["ALL_PASS"] = all(v.get("PASS") for k, v in res.items() if k.startswith("rule"))
    return res, lc, hw


if __name__ == "__main__":
    r, lc, hw = main()
    json.dump(r, open(os.path.join(HERE, "f2_result.json"), "w"), indent=1)
    open(os.path.join(HERE, "f2_controllers.txt"), "w").write(lc + "\n" + hw)
    print(json.dumps(r, indent=1)); os._exit(0)
