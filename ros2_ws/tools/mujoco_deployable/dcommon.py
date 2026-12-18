#!/usr/bin/env python3
"""Shared parts of the deployable-stack campaigns (RULES.md in sim_results/mujoco_deployable): launch/stop of
deployable_sim.launch.py in its own process group, the thermal guard (A4), a recorder node (everything the Pi sees plus
the simulator's truth channels), the per-run validity checks V4 / V6 / V7, and the run-status file the flow_monitor shows.

System Python 3.10 + ROS 2 Humble, workspace sourced. ROS_DOMAIN_ID is fixed to 80 for every campaign run and printed at each run start.
Process rule: the launch is started with start_new_session=True and stopped ONLY by signalling its own process group (no pkill)."""
import glob, json, math, os, shutil, signal, subprocess, sys, tempfile, threading, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
RULES = os.path.join(WS, "sim_results", "mujoco_deployable", "RULES.md")
OUT = os.path.join(WS, "sim_results", os.environ.get("GH_CAMPAIGN", "mujoco_two_boards"))    # A10: the 2026-11-27 one-board record stays in mujoco_deployable
DOMAIN = 80
os.environ["ROS_DOMAIN_ID"] = str(DOMAIN)
CFG = os.path.join(WS, "src", "greenhouse_robot_bringup", "config")
STATUS_FILE = os.environ.get("GH_RUN_STATUS", os.path.join(os.path.expanduser("~"), ".ros", "greenhouse_esp32_sim", "run_status.json"))
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
LEAD = 0.030                                   # s: the firmware executes every setpoint 30 ms after its stamp (kLeadTime)
# the log columns of mujoco_esp32.hpp log_columns(), by name, are read from the run's .json


def git_commit():
    return subprocess.run(["git", "-C", WS, "rev-parse", "HEAD"], capture_output=True, text=True).stdout.strip()


def git_dirty():
    return bool(subprocess.run(["git", "-C", WS, "status", "--porcelain", "--untracked-files=no", "--", "src", "tools"], capture_output=True, text=True).stdout.strip())


def set_status(**kw):
    """what the flow_monitor shows in its title: run id, group, target, tank, step (atomic write)."""
    try:
        os.makedirs(os.path.dirname(STATUS_FILE), exist_ok=True)
        cur = {}
        try: cur = json.load(open(STATUS_FILE))
        except Exception: pass
        cur.update(kw, t=time.time()); tmp = STATUS_FILE + ".tmp"
        json.dump(cur, open(tmp, "w")); os.replace(tmp, STATUS_FILE)
    except OSError: pass


# ------------------------------------------------------------------ thermal guard (RULES A4; hwmon k10temp, NOT thermal_zone0 = WiFi chip)
def cpu_temp():
    best = None
    for h in glob.glob("/sys/class/hwmon/hwmon*"):
        try:
            if open(h + "/name").read().strip() in ("k10temp", "coretemp", "zenpower", "cpu_thermal"):
                for f in glob.glob(h + "/temp*_input"):
                    v = int(open(f).read()) / 1000.0; best = v if best is None else max(best, v)
        except (OSError, ValueError): pass
    if best is None:                              # fall back to the thermal zones (A4 wording) if no CPU hwmon exists
        for z in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
            try: v = int(open(z).read()) / 1000.0; best = v if best is None else max(best, v)
            except (OSError, ValueError): pass
    return best


class Thermal:
    HOT, OK, COOL_S = 105.0, 95.0, 30.0        # A10: student 2026-12-06 (was 85 / 70); HOT = mean over 10 s
    last_end = 0.0

    @classmethod
    def guard(cls):
        """Before a run: >= 30 s since the last run ended; if >= 85 C pause until <= 70 C. Returns what happened (for results.json)."""
        rec = dict(temp_before=cpu_temp(), waited_cool_s=0.0, waited_heat_s=0.0)
        w = cls.last_end + cls.COOL_S - time.time()
        if w > 0: time.sleep(w); rec["waited_cool_s"] = w
        t0 = time.time(); T = cpu_temp()
        if T is not None and T >= cls.HOT:
            print(f"[thermal] {T:.0f} C >= {cls.HOT:.0f}: pausing until <= {cls.OK:.0f} C", flush=True)
            while T is not None and T > cls.OK: time.sleep(10); T = cpu_temp()
        rec["waited_heat_s"] = time.time() - t0; rec["temp_start"] = cpu_temp(); return rec


# ------------------------------------------------------------------ one simulation run
class SimRun:
    """with SimRun(tag, world=..., tank_fill=..., sets=...) as s: ... s.meta() ; the run dir holds launch.log, truth.bin(+.json), rtf.csv."""
    def __init__(self, tag, world="flat", tank_fill=0, sets="", monitor=False, keyframe="home", out=None, drive_brake=False, env=None, use_ekf=False):
        self.drive_brake, self.env, self.use_ekf = drive_brake, dict(env or {}), use_ekf
        self.tag, self.world, self.tank_fill, self.sets, self.monitor, self.keyframe = tag, world, tank_fill, sets, monitor, keyframe
        self.dir = os.path.join(out or os.path.join(OUT, "runs"), tag); os.makedirs(self.dir, exist_ok=True)
        self.heat_abort = False; self._stop_temp = threading.Event(); self.temps = []

    def __enter__(self):
        self.thermal = Thermal.guard()
        self.log = os.path.join(self.dir, "launch.log")
        # the simulator writes its logs inside the real-time loop: in memory during the run (a disk write stalls it up to 37 ms every 5 s, 2026-12-18), moved to the run folder at the end
        self.live = tempfile.mkdtemp(prefix="gh_run_", dir="/dev/shm"); self.truth = os.path.join(self.live, "truth.bin")
        cmd = ["ros2", "launch", "greenhouse_esp32_sim", "deployable_sim.launch.py", f"world:={self.world}", f"tank_fill:={self.tank_fill}",
               f"keyframe:={self.keyframe}", f"out_dir:={self.live}", f"log:={self.truth}", f"monitor:={'true' if self.monitor else 'false'}"]
        if self.sets: cmd.append(f"sets:={self.sets}")
        if self.use_ekf: cmd.append("use_ekf:=true")
        self.cmd = cmd
        print(f"[run {self.tag}] ROS_DOMAIN_ID={DOMAIN}  world {self.world}  tank_fill {self.tank_fill}  sets '{self.sets}'  "
              f"T {self.thermal['temp_start']:.0f} C", flush=True)
        set_status(run=self.tag, world=self.world, tank=f"tank fill {self.tank_fill}", sets=self.sets)
        self.p = subprocess.Popen(cmd, stdout=open(self.log, "w"), stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL, start_new_session=True,
                                  env=dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), **({"GH_SIM_DRIVE_BRAKE": "1"} if self.drive_brake else {}), **self.env))
        self.pgid = os.getpgid(self.p.pid); self.t_launch = time.time()
        threading.Thread(target=self._temp_loop, daemon=True).start()
        for _ in range(90):
            time.sleep(1)
            if self.p.poll() is not None: self.stop(); raise RuntimeError(f"launch exited, see {self.log}")
            if open(self.log, errors="ignore").read().count("Configured and activated") >= 4: time.sleep(2.0); return self
        self.stop(); raise RuntimeError("controllers did not come up")

    def _temp_loop(self):
        while not self._stop_temp.wait(5.0):
            T = cpu_temp()
            if T is not None:
                self.temps.append(T)
                if len(self.temps) >= 2 and sum(self.temps[-2:]) / 2 >= Thermal.HOT: self.heat_abort = True

    def stop(self):
        self._stop_temp.set()
        for sig, wait in ((signal.SIGINT, 20), (signal.SIGKILL, 5)):
            try: os.killpg(self.pgid, sig)
            except ProcessLookupError: break
            try: self.p.wait(timeout=wait); time.sleep(1)
            except subprocess.TimeoutExpired: pass
            if not subprocess.run(["ps", "-o", "pid=", "-g", str(self.pgid)], capture_output=True, text=True).stdout.split(): break
        for f in (sorted(os.listdir(self.live)) if os.path.isdir(self.live) else []):
            if os.path.isfile(os.path.join(self.live, f)): shutil.move(os.path.join(self.live, f), os.path.join(self.dir, f))
        shutil.rmtree(self.live, ignore_errors=True)
        Thermal.last_end = time.time()

    def __exit__(self, *a): self.stop(); return False

    def meta(self):
        """what every run records: commit, config hash, command line, temperatures, RTF series."""
        txt = open(self.log, errors="ignore").read()
        h = ""
        if "config 0x" in txt: h = txt.split("config 0x")[1][:8]
        rtf = []
        try:
            rows = [l.strip().split(",") for l in open(os.path.join(self.live if os.path.isdir(self.live) else self.dir, "rtf.csv")).read().strip().split("\n")[1:]]
            rtf = [[float(x) for x in r] for r in rows if len(r) >= 6]
        except OSError: pass
        return dict(tag=self.tag, git=git_commit(), git_dirty=git_dirty(), config_hash=h, cmd=" ".join(self.cmd), ros_domain_id=DOMAIN,
                    thermal=self.thermal, temp_max=max(self.temps) if self.temps else None, temp_end=cpu_temp(), heat_abort=self.heat_abort,
                    rtf_series=rtf, date=time.strftime("%Y-%m-%d %H:%M:%S"), world=self.world, tank_fill=self.tank_fill, sets=self.sets, drive_brake=self.drive_brake, env=self.env)


def v4(rtf_series, skip_first=2):
    """RULES V4: RTF >= 0.95 in every 1 s window and lag <= 20 ms in every window (the sim logs the max lag per window)."""
    rows = rtf_series[skip_first:] if len(rtf_series) > skip_first + 3 else rtf_series
    if not rows: return dict(PASS=False, note="no rtf.csv")
    r = [x[2] for x in rows]; lag = [x[3] for x in rows]; cpu = [x[4] for x in rows]
    return dict(PASS=bool(min(r) >= 0.95 and max(lag) <= 20.0), rtf_min=min(r), rtf_mean=float(np.mean(r)), lag_max_ms=max(lag),
                compute_us_per_tick_mean=float(np.mean(cpu)), windows=len(rows), skipped_startup_windows=skip_first if rows is not rtf_series else 0)


# ------------------------------------------------------------------ recorder (the Pi's view + the simulator's truth)
class Rec:
    """Records, with wall-clock stamps: /joint_states, /arm_controller/controller_state, /dynamic_joint_states (esp32 gpio), /odom,
    ackermann controller_state, /ground_truth, /sim_truth/joint_states and /sim_truth/diag. Also the arm action client and /cmd_vel publisher."""
    ESP = ["enabled", "battery_v", "link_ok", "homing", "link_delay_us", "fault", "clamp_axes", "clock_offset_us", "clamp_count",
           "queue_depth", "position_valid_arm", "position_valid_steer", "watchdog", "fault_code", "estop"]
    # A10: each board has its own clock; the combined esp32/clock_offset_us follows the worse link, so it can switch boards
    BOARD = [f"{b}/{k}" for b in ("esp32_arm", "esp32_base") for k in ("clock_offset_us", "link_delay_us", "clamp_count", "fault_code")]
    COLS = ESP + BOARD

    def __init__(self, base=False):
        import rclpy
        from rclpy.node import Node
        from rclpy.action import ActionClient
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
        from sensor_msgs.msg import JointState
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist
        from std_msgs.msg import Float64MultiArray
        from control_msgs.msg import JointTrajectoryControllerState, SteeringControllerStatus, DynamicJointState
        from control_msgs.action import FollowJointTrajectory
        self.rclpy, self.FJT, self.Twist = rclpy, FollowJointTrajectory, Twist
        rclpy.init(); self.n = Node("deployable_rig")
        q = QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST)
        self.lock = threading.Lock(); self.stop_ev = threading.Event()
        self.js, self.cs, self.dyn, self.odom, self.ack, self.gt, self.tjs, self.diag, self.cmd = ([] for _ in range(9))
        self.js_names = self.tjs_names = None; self._esp = None; self.base = base
        self.clock_ref0 = time.time() - time.monotonic()      # wall = CLOCK_MONOTONIC + this (the simulated ESP32 runs on the monotonic clock)
        cb = self.n.create_subscription
        cb(JointState, "/joint_states", self._js, q)
        cb(JointTrajectoryControllerState, "/arm_controller/controller_state", self._cs, q)
        cb(DynamicJointState, "/dynamic_joint_states", self._dyn, q)
        cb(Odometry, "/ground_truth", self._gt, q)
        cb(JointState, "/sim_truth/joint_states", self._tjs, q)
        cb(Float64MultiArray, "/sim_truth/diag", self._diag, q)
        if base:
            cb(Odometry, "/odom", self._odom, q); cb(SteeringControllerStatus, "/ackermann_steering_controller/controller_state", self._ack, q)
        self.ac = ActionClient(self.n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory")
        self.pub = self.n.create_publisher(Twist, "/cmd_vel", 10)
        self.ex = SingleThreadedExecutor(); self.ex.add_node(self.n)
        self.th = threading.Thread(target=self._spin, daemon=True); self.th.start()
        assert self.ac.wait_for_server(timeout_sec=30), "arm_controller action server not available"
        w0 = time.time()
        while len(self.js) < 20 or len(self.diag) < 20 or len(self.gt) < 5 or len(self.dyn) < 5:
            time.sleep(0.1)
            if time.time() - w0 > 60: raise RuntimeError("no data from the stack within 60 s")

    def _spin(self):
        while not self.stop_ev.is_set():
            time.sleep(0.02)
            idle = 0
            while idle < 2 and not self.stop_ev.is_set():
                before = self._count
                self.ex.spin_once(timeout_sec=0.001); idle = idle + 1 if self._count == before else 0

    _count = 0
    @staticmethod
    def st(h): return h.stamp.sec + 1e-9 * h.stamp.nanosec

    def _js(self, m):
        self._count += 1
        if self.js_names is None: self.js_names = list(m.name)
        self.js.append((self.st(m.header), *m.position, *m.velocity))

    def _tjs(self, m):
        self._count += 1
        if self.tjs_names is None: self.tjs_names = list(m.name)
        self.tjs.append((self.st(m.header), *m.position, *m.velocity, *m.effort))

    def _cs(self, m):
        self._count += 1; r = m.reference
        nan = [math.nan] * 4
        self.cs.append((self.st(m.header), *(r.positions if len(r.positions) == 4 else nan), *(r.velocities if len(r.velocities) == 4 else nan),
                        *(r.accelerations if len(r.accelerations) == 4 else nan)))

    def _dyn(self, m):
        self._count += 1
        d = {}
        for g, iv in zip(m.joint_names, m.interface_values):
            if g.startswith("esp32"): d.update({(k if g == "esp32" else f"{g}/{k}"): v for k, v in zip(iv.interface_names, iv.values)})
        if "link_ok" not in d: return
        self.dyn.append((time.time(), *[d.get(k, math.nan) for k in self.COLS]))

    def _gt(self, m):
        self._count += 1; p, o, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        self.gt.append((self.st(m.header), p.x, p.y, p.z, o.x, o.y, o.z, o.w, v.x, v.y, v.z, w.x, w.y, w.z))

    def _odom(self, m):
        self._count += 1; p, o, v, w = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist.linear, m.twist.twist.angular
        self.odom.append((self.st(m.header), p.x, p.y, o.z, o.w, v.x, v.y, w.z))

    def _ack(self, m):
        self._count += 1; pad = lambda a: (list(a) + [math.nan, math.nan])[:2]
        self.ack.append((self.st(m.header), *pad(m.steering_angle_command), *pad(m.steer_positions), *pad(m.linear_velocity_command), *pad(m.traction_wheels_velocity)))

    def _diag(self, m):
        self._count += 1; self.diag.append((time.time(), *m.data))

    # ---- commands
    @staticmethod
    def now(): return time.time()

    def sleep(self, s): time.sleep(s)

    def q(self):
        """latest reported arm joint positions (what the Pi believes), after the stream is fresh"""
        i = [self.js_names.index(j) for j in ARM]; row = self.js[-1]
        return np.array([row[1 + k] for k in i])

    def send(self, pts, path_tol=None, goal_tol=None, extra=1.0, timeout_wall=120.0, monitor=None):
        """pts: list of (t, q, qd|None, qdd|None). Returns dict(code, t_send, t_accept, t_traj_end, t_result, t_end) in wall time.
        monitor: a greenhouse_arm_commander PathMonitor fed live with the controller reference and /joint_states, as move_arm_server does (step 5);
        when it trips the goal is cancelled and the code is -4 (path tolerance), with stopped_by = "monitor"."""
        from trajectory_msgs.msg import JointTrajectoryPoint
        from control_msgs.msg import JointTolerance
        g = self.FJT.Goal(); g.trajectory.joint_names = list(ARM)
        for t, qq, qd, qdd in pts:
            p = JointTrajectoryPoint(); p.positions = [float(x) for x in qq]
            if qd is not None: p.velocities = [float(x) for x in qd]
            if qdd is not None: p.accelerations = [float(x) for x in qdd]
            ns = int(round(t * 1e9)); p.time_from_start.sec = ns // 10**9; p.time_from_start.nanosec = ns % 10**9
            g.trajectory.points.append(p)
        if path_tol: g.path_tolerance = [JointTolerance(name=j, position=float(path_tol[j])) for j in ARM]
        if goal_tol: g.goal_tolerance = [JointTolerance(name=j, position=float(goal_tol[j])) for j in ARM]
        t_send = self.now(); f = self.ac.send_goal_async(g); w0 = time.time()
        while not f.done():
            time.sleep(0.001)
            if time.time() - w0 > 10: raise RuntimeError("goal not answered")
        h = f.result()
        if not h.accepted: return dict(code=None, accepted=False, t_send=t_send, t_accept=t_send, t_traj_end=t_send, t_result=t_send, t_end=t_send)
        t_acc = self.now(); rf = h.get_result_async(); w0 = time.time(); ncs, njs, stopped = max(0, len(self.cs) - 10), len(self.js), None
        while not rf.done():
            time.sleep(0.002)
            if monitor is not None and stopped is None:
                for row in self.cs[ncs:]: ncs += 1; monitor.add_reference(row[0], row[1:5])
                i = [1 + self.js_names.index(j) for j in ARM]
                for row in self.js[njs:]: njs += 1; monitor.add_measured(row[0], [row[k] for k in i])
                if monitor.tripped: stopped = "monitor"; h.cancel_goal_async()
            if time.time() - w0 > timeout_wall: raise RuntimeError("result timeout")
        res = rf.result().result; t_res = self.now(); T = float(pts[-1][0])
        t_end = max(t_res, t_acc + T) + extra; time.sleep(max(0.0, t_end - self.now()))
        mon = {} if monitor is None else dict(monitor_worst=monitor.worst, stopped_by=stopped, monitor_detail=monitor.detail)
        return dict(code=-4 if stopped else int(res.error_code), error_string=res.error_string, accepted=True, **mon, t_send=t_send, t_accept=t_acc,
                    t_traj_end=t_acc + T, t_result=t_res, t_end=t_end)

    def cmd_vel(self, v, wz):
        tw = self.Twist(); tw.linear.x = float(v); tw.angular.z = float(wz); self.pub.publish(tw); self.cmd.append((self.now(), v, wz))

    # ---- save
    def save(self, path):
        arr = lambda L: np.array(L, float) if L else np.zeros((0, 1))
        np.savez_compressed(path, js=arr(self.js), cs=arr(self.cs), dyn=arr(self.dyn), gt=arr(self.gt), tjs=arr(self.tjs), diag=arr(self.diag),
                            odom=arr(self.odom), ack=arr(self.ack), cmd=arr(self.cmd), js_names=json.dumps(self.js_names), tjs_names=json.dumps(self.tjs_names),
                            esp_names=json.dumps(self.COLS), clock_ref=np.array([self.clock_ref0, time.time() - time.monotonic()]))

    def close(self):
        self.stop_ev.set(); self.th.join(timeout=2.0); self.ex.shutdown(); self.n.destroy_node(); self.rclpy.shutdown()


# ------------------------------------------------------------------ truth log (1 kHz) and its time base
ESP_OFFSET_S = 1.234567                    # MujocoEsp32::Options::clock_offset_us (the ESP32 clock = host steady clock + this)


class Truth:
    """The simulator's 1 kHz log (truth.bin, truth.bin.json, truth.bin.t0) mapped to wall-clock time EXACTLY: rows are one per tick,
    t_k = t0 + k ms on the ESP32 clock (t0 from <log>.t0, microseconds), ESP32 clock = CLOCK_MONOTONIC + 1.234567 s, and the recorder noted
    wall - CLOCK_MONOTONIC (`clock_ref`) at its start and end. `check_ms` compares this with the diag-arrival estimate (publisher latency)."""
    def __init__(self, run_dir, diag, clock_ref):
        j = json.load(open(os.path.join(run_dir, "truth.bin.json"))); self.cols = j["columns"]
        raw = np.fromfile(os.path.join(run_dir, "truth.bin"), dtype=np.float32); n = len(self.cols)
        self.a = raw[: len(raw) // n * n].reshape(-1, n).astype(np.float64); self.c = {k: i for i, k in enumerate(self.cols)}
        t0 = int(open(os.path.join(run_dir, "truth.bin.t0")).read().strip()) * 1e-6
        ref = float(np.mean(clock_ref)); self.clock_ref_drift_ms = 1e3 * float(abs(clock_ref[1] - clock_ref[0]))
        self.t = t0 - ESP_OFFSET_S + ref + np.arange(len(self.a)) * 1e-3
        d = np.asarray(diag); off = d[:, 0] - d[:, 1 + 14]; self.C = float(self.t[0] - t0)
        self.check_ms = 1e3 * float(np.percentile(off, 2) - (-ESP_OFFSET_S + ref))   # latency of the fastest diag messages (>= 0 expected)
        self.offset_spread_ms = 1e3 * float(np.percentile(off, 98) - np.percentile(off, 2))

    def __getitem__(self, k): return self.a[:, self.c[k]]

    def win(self, t0, t1):
        return slice(int(np.searchsorted(self.t, t0)), int(np.searchsorted(self.t, t1)))


# ------------------------------------------------------------------ per-run validity: V6 link integrity, V7 clock sync
def wrapped_total(x):
    """increase of a 16-bit counter over a window; the firmware's clamp_count rolls over at 65536 (RULES A13)"""
    x = np.asarray(x, float); d = np.diff(x[x == x]); return float(np.sum(np.where(d < -32768, d + 65536, d)))


def validity(run_dir, induced=()):
    """V6: bad frames, Pi read() ERRORs, watchdog events, firmware faults all 0 (except tests that induce them: `induced`).
    V7: clock_offset_us within +-2 ms of its value after the first 2 s; link_delay p99 reported."""
    z = np.load(os.path.join(run_dir, "rec.npz")); dyn, diag = z["dyn"], z["diag"]; ix = {k: i + 1 for i, k in enumerate(json.loads(str(z["esp_names"])))}
    t = dyn[:, 0]; s = t > t[0] + 2.0; B = [b for b in ("esp32_arm/", "esp32_base/") if b + "clock_offset_us" in ix and np.isfinite(dyn[s, ix[b + "clock_offset_us"]]).any()] or [""]    # "" = one board (since 2026-12-18 the two-board columns are empty)
    txt = open(os.path.join(run_dir, "launch.log"), errors="ignore").read().split("\n")
    # real errors only: the SIGINT teardown prints "process has died ... exit code -2" for every node, which is not a read() error
    # (the JTC's "[tolerances] State tolerances failed" errors are goal aborts, not link errors: only the hardware plugin's read()/write() errors count)
    errs = [l for l in txt if "ERROR" in l and ("GreenhouseRobotSystem" in l or "ESP32 link lost" in l or "serial write" in l or "Hardware" in l)]
    v6 = dict(bad_frames=int(diag[-1, 1 + 15]), read_errors=len(errs), read_error_samples=errs[:3], watchdog_events=int(np.sum(np.diff(dyn[:, ix["watchdog"]]) > 0)),
              watchdog_seen=bool(np.nanmax(dyn[:, ix["watchdog"]]) > 0), fault_seen=bool(np.nanmax(dyn[:, ix["fault"]]) > 0),
              fault_codes=sorted({int(x) for x in dyn[:, ix["fault_code"]] if x == x and x != 0}), link_ok_min=float(np.nanmin(dyn[:, ix["link_ok"]])))
    v6["PASS"] = bool(v6["bad_frames"] == 0 and v6["read_errors"] == 0 and not v6["watchdog_seen"] and not v6["fault_seen"] and v6["link_ok_min"] == 1.0) or bool(induced)
    per = {}
    for b in B:
        off, ld = dyn[s, ix[b + "clock_offset_us"]], dyn[s, ix[b + "link_delay_us"]]
        per[b.strip("/") or "esp32"] = dict(offset_dev_us=float(np.max(np.abs(off - off[0]))), link_delay_p99_us=float(np.percentile(ld, 99)), link_delay_median_us=float(np.median(ld)))
    v7 = {k: max(p[k] for p in per.values()) for k in ("offset_dev_us", "link_delay_p99_us", "link_delay_median_us")}; v7["per_board"] = per      # the worse board
    v7["PASS"] = bool(v7["offset_dev_us"] <= 2000.0)
    return dict(V6=v6, V7=v7, induced=list(induced), resync_total=float(diag[-1, 1 + 12] - diag[0, 1 + 12]),
                clamp_total=wrapped_total(dyn[:, ix["clamp_count"]]))
