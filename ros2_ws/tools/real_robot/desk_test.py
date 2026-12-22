#!/usr/bin/env python3
"""Desk test of the real robot's mission: real_mission.launch.py, unchanged, over the real serial path to the fake ESP32 (fake_esp32_pty, not homed, as after power-up).

  python3 tools/real_robot/desk_test.py <out folder> [--stations 2] [--spacing 0.4] [--device 0] [--pull-cable]

STAND-INS, both labelled in the result: the ESP32 (its firmware core runs, the motors are ideal) and the camera (an EMPTY aisle: grey pictures, almost no depth, so no
leaf is ever found and nothing is cut). It shows that the real launch starts, homes, scans, drives and ends. It shows nothing about plants, cutting, the D405 or the hardware.
--pull-cable: the ESP32 goes away in the middle of the first stop; the mission must stop, the link must come back in HOLD, and the row is finished after "reset"."""
import argparse, json, os, signal, subprocess, sys, tempfile, threading, time
ap = argparse.ArgumentParser(); ap.add_argument("out"); ap.add_argument("--stations", type=int, default=2); ap.add_argument("--spacing", type=float, default=0.4); ap.add_argument("--device", default="0")
ap.add_argument("--pull-cable", action="store_true"); ap.add_argument("--limit", type=float, default=600.0); a = ap.parse_args()
import numpy as np, rclpy                                                                                    # noqa: E402
from control_msgs.msg import DynamicJointState                                                              # noqa: E402
from nav_msgs.msg import Odometry                                                                           # noqa: E402
from sensor_msgs.msg import CameraInfo, Image                                                               # noqa: E402
from std_msgs.msg import String                                                                             # noqa: E402

out = os.path.abspath(a.out); os.makedirs(out, exist_ok=True); prefix = os.path.join(tempfile.mkdtemp(), "esp32"); log = open(os.path.join(out, "launch.log"), "w")
start = lambda *c: subprocess.Popen(c, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)                                  # only what this program started
        try: p.wait(25)
        except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)


board = lambda: start("ros2", "run", "greenhouse_robot_hardware", "fake_esp32_pty", prefix, "--unhomed")
esp = board(); time.sleep(1.0)
robot = start("ros2", "launch", "greenhouse_a5_bringup", "real_mission.launch.py", f"port:={prefix}_robot", "camera:=false", f"run_dir:={out}/run", f"n_stations:={a.stations}", f"station_spacing:={a.spacing}", f"camera_device:={a.device}", f"groot_port:={20000 + os.getpid() % 20000}")
rclpy.init(); n = rclpy.create_node("desk_test"); t0 = time.monotonic(); now = lambda: round(time.monotonic() - t0, 1)
R = dict(generator="tools/real_robot/desk_test.py", stand_ins=["fake ESP32 (firmware core, ideal motors)", "camera: empty aisle"], stations=a.stations, spacing_m=a.spacing, cable_pulled=a.pull_cable, timeline=[])
S = dict(flags={}, x=0.0, events=[], done=False, prompts=[]); say = lambda what: (R["timeline"].append([now(), what]), print(now(), what, flush=True))
cmd = n.create_publisher(String, "/bt/operator_command", 10)
pi, pc, pd = n.create_publisher(CameraInfo, "/camera/color/camera_info", 5), n.create_publisher(Image, "/camera/color/image_raw", 5), n.create_publisher(Image, "/camera/aligned_depth_to_color/image_raw", 5)
W, H = 848, 480; colour = np.full((H, W, 3), 128, np.uint8).tobytes(); z = np.zeros((H, W), np.uint16); z[-40:, :60] = 450; depth = z.tobytes()     # one corner has depth: the camera check needs some


def camera():
    t = n.get_clock().now().to_msg(); i = CameraInfo(width=W, height=H, k=[425.0, 0.0, W / 2, 0.0, 425.0, H / 2, 0.0, 0.0, 1.0])
    c, d = Image(height=H, width=W, encoding="rgb8", step=3 * W), Image(height=H, width=W, encoding="16UC1", step=2 * W); c._data, d._data = __import__("array").array("B", colour), __import__("array").array("B", depth)
    for m in (i, c, d): m.header.stamp, m.header.frame_id = t, "camera_color_optical_frame"
    pi.publish(i); pc.publish(c); pd.publish(d)


def flags(m):
    for name, iv in zip(m.joint_names, m.interface_values):
        if name == "esp32":
            f = dict(zip(iv.interface_names, iv.values))
            for k in ("link_ok", "enabled", "homing", "position_valid_arm"):
                if S["flags"].get(k) != f.get(k): say(f"esp32 {k} = {f.get(k):.0f}")
            S["flags"] = f


def status(m):
    S["prompts"].append(m.data); say("BT: " + m.data[:110]); word = "ack" if m.data.startswith(("START ROW", "CLEAR TO DRIVE")) else None
    if m.data.startswith("SAFE STOP"): S["stopped"] = now()
    if word: threading.Timer(1.0, lambda: (say("operator: " + word), cmd.publish(String(data=word)))).start()
    S["done"] |= "row complete" in m.data


n.create_timer(0.1, camera); n.create_subscription(DynamicJointState, "/dynamic_joint_states", flags, 10); n.create_subscription(String, "/bt/status", status, 50)
n.create_subscription(Odometry, "/odom", lambda m: S.update(x=m.pose.pose.position.x), 10); n.create_subscription(String, "/bt/events", lambda m: S["events"].append((now(), m.data)), 100)
pulled = back = reset = 0.0
try:
    while not S["done"] and now() < a.limit and robot.poll() is None:
        rclpy.spin_once(n, timeout_sec=0.05)
        if a.pull_cable and not pulled and any("StationReady" in e for _, e in S["events"]): pulled = now() + 8.0
        if pulled and not back and now() > pulled: say("CABLE PULLED"); R["pulled_s"] = now(); stop(esp); back = now() + 6.0
        if back and not reset and now() > back: say("cable back (the board restarted: no position)"); esp = board(); reset = now() + 8.0
        if reset and reset > 0 and now() > reset and S["flags"].get("link_ok") == 1.0:
            R["after_reconnect"] = dict(enabled=S["flags"].get("enabled"), position_valid_arm=S["flags"].get("position_valid_arm")); say("operator: reset"); cmd.publish(String(data="reset")); reset = -1.0
    say("end: " + ("row complete" if S["done"] else "NOT finished"))
finally:
    stop(robot); stop(esp); log.close()
ev = [json.loads(e) if e.startswith("{") else {"event": e} for _, e in S["events"]]; names = [str(e.get("event")) for e in ev]
R.update(row_complete=S["done"], seconds=now(), driven_m=round(S["x"], 3), events={k: names.count(k) for k in sorted(set(names))}, prompts=S["prompts"], safe_stop_s=S.get("stopped"))
json.dump(R, open(os.path.join(out, "results.json"), "w"), indent=1); print(json.dumps({k: v for k, v in R.items() if k not in ("timeline", "prompts")}, indent=1)); rclpy.shutdown(); sys.exit(not S["done"])
