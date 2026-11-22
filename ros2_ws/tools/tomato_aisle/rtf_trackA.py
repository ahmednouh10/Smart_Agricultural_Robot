#!/usr/bin/env python3
"""Real-time factor of Track A (mujoco_ros2_control) in the tomato aisle vs the flat world, and a Track A check of the
greenhouse.leaf_cut plugin (loaded through the ament index) and its recorder.

    source /opt/ros/humble/setup.bash && source ~/mujoco_ws/install/setup.bash && source ros2_ws/install/setup.bash
    python3 tools/tomato_aisle/rtf_trackA.py [--seconds 30] [--gui]

Launches arm_sim.launch.py (robot + arm_controller, base parked) headless (or with the MuJoCo window, --gui) in its own
process group on ROS_DOMAIN_ID 66, measures sim time (/clock) against wall time once the controllers are up, then stops
ONLY that process group. Writes sim_results/tomato_aisle/rtf_trackA.json."""
import argparse, json, os, signal, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE))
OUT = os.path.join(WS, "sim_results", "tomato_aisle"); RAW = os.path.join(OUT, "raw")
DOMAIN = "66"
os.environ["ROS_DOMAIN_ID"] = DOMAIN


def launch(world, gui, tag, record=None):
    os.makedirs(RAW, exist_ok=True); log = os.path.join(RAW, f"launch_{tag}.log")
    env = dict(os.environ, ROS_DOMAIN_ID=DOMAIN)
    if record: env["LEAF_CUT_RECORD"] = record
    cmd = ["ros2", "launch", "greenhouse_robot_mujoco", "arm_sim.launch.py", f"headless:={'false' if gui else 'true'}",
           f"world:={world}", f"visual:={'true' if gui else 'false'}", f"out_dir:={os.path.join(RAW, 'model_' + tag)}", "state_rate:=100"]
    p = subprocess.Popen(cmd, stdout=open(log, "w"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True, env=env)
    return p, os.getpgid(p.pid), log


def stop(p, pgid):
    for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 5)):
        try: os.killpg(pgid, sig)
        except ProcessLookupError: return
        try: p.wait(timeout=wait); time.sleep(1)
        except subprocess.TimeoutExpired: pass
        if not subprocess.run(["ps", "-o", "pid=", "-g", str(pgid)], capture_output=True, text=True).stdout.split(): return


def measure(seconds):
    import rclpy
    from rclpy.node import Node
    from rosgraph_msgs.msg import Clock
    rclpy.init(); n = Node("rtf_probe"); s = []
    n.create_subscription(Clock, "/clock", lambda m: s.append((time.monotonic(), m.clock.sec + 1e-9 * m.clock.nanosec)), 50)
    w0 = time.monotonic()
    while time.monotonic() - w0 < seconds: rclpy.spin_once(n, timeout_sec=0.05)
    n.destroy_node(); rclpy.shutdown()
    if len(s) < 2: return None
    (w_a, t_a), (w_b, t_b) = s[0], s[-1]
    return dict(wall_s=round(w_b - w_a, 2), sim_s=round(t_b - t_a, 2), rtf=round((t_b - t_a) / (w_b - w_a), 3))


def wait_controllers(p, log, timeout=180):
    w0 = time.time()
    while time.time() - w0 < timeout:
        time.sleep(2)
        if p.poll() is not None: return False
        out = subprocess.run(["ros2", "control", "list_controllers"], capture_output=True, text=True, env=dict(os.environ, ROS_DOMAIN_ID=DOMAIN)).stdout
        if out.count("active") >= 2: time.sleep(3); return True
    return False


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--seconds", type=float, default=30.0); ap.add_argument("--gui", action="store_true")
    a = ap.parse_args(); res = {}
    for world in ("flat", "tomato_aisle"):
        tag = f"{world}_{'gui' if a.gui else 'headless'}"; rec = os.path.join(RAW, f"rec_{tag}") if world == "tomato_aisle" else None
        p, pgid, log = launch(world, a.gui, tag, rec)
        print(f"[rtf] {tag}: pid {p.pid} pgid {pgid} log {log}", flush=True)
        try:
            if not wait_controllers(p, log): res[tag] = dict(error="controllers did not come up", log=log); continue
            r = measure(a.seconds); res[tag] = dict(r or {}, log=log)
            txt = open(log, errors="replace").read()
            res[tag]["leaf_cut_plugin_loaded"] = "greenhouse.leaf_cut" in txt
            if rec:
                res[tag]["recording"] = rec
                if os.path.exists(rec + ".header.json"):
                    import numpy as np
                    h = json.load(open(rec + ".header.json")); raw = np.fromfile(rec + ".bin", dtype="<f8")
                    rows = raw[: len(raw) // h["row_len"] * h["row_len"]].reshape(-1, h["row_len"])
                    dt = np.diff(rows[:, 0])
                    res[tag]["recording_check"] = dict(rows=int(len(rows)), t_last=round(float(rows[-1, 0]), 3), rate_hz=h["rate_hz"],
                                                       dt_median=round(float(np.median(dt)), 5) if len(dt) else None,
                                                       mjcf_copy=os.path.exists(h["mjcf"]))
        finally:
            stop(p, pgid)
        print(json.dumps(res[tag]), flush=True)
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, f"rtf_trackA{'_gui' if a.gui else ''}.json")
    json.dump(res, open(path, "w"), indent=1); print("wrote", path)


if __name__ == "__main__":
    main()
