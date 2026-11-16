#!/usr/bin/env python3
"""Watch M1 (pure analytical) execute target 18 in Gazebo: its saved move + straight 30 mm approach, whose elbow acceleration
demand is about 3x the joint limit. Measures, from the Gazebo joint states, the TCP deviation from the straight line, the
elbow tracking error and the elbow effort vs its limit. Live plot window as in the Stage A/B demos.
Start Gazebo first (gui, arm_bench world), then:  python3 tools/singularity/gazebo_m1_target.py [target, default 18]"""
import json, math, os, sys, threading, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
for p in (os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS): sys.path.insert(0, p)
import live_demo as L
import live_demo_b as LB
import common as C
import rclpy

TARGETS = [int(x) for x in sys.argv[1:]] or [18, 3]          # 18: near full reach (demand ~3x); 3: well conditioned (control)
CMP = json.load(open(os.path.join(C.WS, "sim_results", "comparison", "compare.json")))
METHOD = os.environ.get("CMP_METHOD", "M1")                    # which saved method's trajectories to execute
OUT = os.path.join(C.WS, "sim_results", "singularity"); EFF_ELBOW = None


class DemoM1(LB.DemoB):
    def __init__(self):
        super().__init__("CHOMP"); self.result = {}; self.err = []
        from control_msgs.msg import JointTrajectoryControllerState
        self.create_subscription(JointTrajectoryControllerState, "/arm_controller/controller_state",
                                 lambda m: self.err.append((m.header.stamp.sec + 1e-9 * m.header.stamp.nanosec,
                                                            m.error.positions[m.joint_names.index("elbow_joint")] if m.error.positions else 0.0)), 50)

    def measure(self, K, t_start, t_end, t, w0, w1):
        with self.lock:
            ts = np.array(self.buf["t"]); Q = np.array(self.buf["q"]); REF = np.array(self.buf["ref"]); LD = np.array(self.buf["load"])
        m = (ts >= t_start) & (ts <= t_end)
        p0, c0 = np.array(t["pre"]), np.array(t["cut"]); u = (c0 - p0) / np.linalg.norm(c0 - p0)
        P = np.array([C.tcp_bf(q)[0] for q in Q[m]])
        dev = [float(np.linalg.norm((x - p0) - ((x - p0) @ u) * u)) for x in P]
        end_err = float(np.linalg.norm(C.tcp_bf(Q[m][-1])[0] - c0)) if m.any() else float("nan")
        lag = [abs(e) for ts_, e in self.err if w0 <= ts_ <= w1]          # controller's own elbow error during the approach
        return dict(target=K, line_dev_max_mm=1e3 * max(dev), elbow_ctrl_err_max_deg=float(np.degrees(max(lag))) if lag else None,
                    elbow_load_max_pct=float(LD[m][:, 2].max()), end_err_mm=1e3 * end_err, samples=int(m.sum()))

    def mission(self):
        self.ac.wait_for_server(); self.gs.wait_for_service(timeout_sec=10); self.grip.wait_for_server(timeout_sec=10)
        self.status = "placing the planning scene ..."; self.show_scene(); cyc = 0
        while rclpy.ok():
            for K in TARGETS:
                cyc += 1; t = CMP["targets"][K]; r = CMP[METHOD]["S1"][K]; mv, ap = r["move"]["traj"], r["approach"]["traj"]
                dem = {18: "~3x", 3: "0.56x"}.get(K, "")
                head = f"{METHOD}, target {K}, run {cyc}: "
                self.status = head + "going home"; self.go(C.HOME); self.shear(0.1745); time.sleep(1.0)
                self.status = head + "move to the pre-cut pose"; self.run_traj(mv); time.sleep(1.5)
                self.status = head + "straight 30 mm approach"
                with self.lock: t0 = self.buf["t"][-1] if self.buf["t"] else 0.0
                w0 = self.get_clock().now().nanoseconds * 1e-9
                code = self.run_traj(ap, cut=True); time.sleep(1.0)            # cut approach: per-goal tolerances
                w1 = self.get_clock().now().nanoseconds * 1e-9
                with self.lock: t1 = self.buf["t"][-1]
                res = self.measure(K, t0, t1, t, w0, w1); res["controller_error_code"] = code; self.result[K] = res
                _fn = "gazebo_m1_targets.json" if METHOD == "M1" else f"gazebo_{METHOD}_targets.json"
                _old = json.load(open(os.path.join(OUT, _fn))) if os.path.exists(os.path.join(OUT, _fn)) else {}
                _old.update({str(k): v for k, v in self.result.items()}); json.dump(_old, open(os.path.join(OUT, _fn), "w"), indent=1)
                print("MEASURED", json.dumps(res), flush=True)
                self.status = (head + f"done: max deviation from the line {res['line_dev_max_mm']:.1f} mm, elbow control error "
                               f"{res['elbow_ctrl_err_max_deg'] or 0:.2f}°, elbow load {res['elbow_load_max_pct']:.0f} %, end error {res['end_err_mm']:.1f} mm")
                self.shear(0.0); time.sleep(1.0); self.shear(0.1745); time.sleep(4.0)


def main():
    rclpy.init(); n = DemoM1()
    threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
    threading.Thread(target=n.mission, daemon=True).start()
    L.run_window(n, "M1 analytical, targets " + " and ".join(map(str, TARGETS)) + ": live joints and motor load")


if __name__ == "__main__":
    main()
