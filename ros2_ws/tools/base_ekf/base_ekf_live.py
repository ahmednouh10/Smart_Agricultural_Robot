#!/usr/bin/env python3
"""Step 6b live test (rules: sim_results/base_ekf/RULES.md): drive 3 x 1.8 m and back, stopping on the fused wheel + gyro estimate.
  python3 base_ekf_live.py run zero|plus|minus      one simulation each
  python3 base_ekf_live.py analyze                  results.json + SUMMARY.md from the recordings, no hand-typed number"""
import json, math, os, signal, subprocess, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
os.environ["GH_CAMPAIGN"] = "base_ekf"
sys.path[:0] = [os.path.join(TOOLS, "mujoco_deployable")]
import dcommon as D
OUT = os.path.join(WS, "sim_results", "base_ekf"); RUNS = {"zero": 0.0, "plus": 1.0, "minus": -1.0}; DIST = [1.8, 1.8, 1.8, -1.8]; SPEED, PAUSE, PARK = 0.2, 8.0, 60.0
yaw_of = lambda o: math.atan2(2 * (o.w * o.z + o.x * o.y), 1 - 2 * (o.y * o.y + o.z * o.z))


def run(kind):
    import rclpy
    from rclpy.action import ActionClient
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float64
    from tf2_msgs.msg import TFMessage
    from greenhouse_interfaces.action import DriveSegment
    with D.SimRun(f"ekf_{kind}", world="flat", sets=f"kingpin_zero_error_deg={RUNS[kind]}", out=os.path.join(OUT, "runs"), use_ekf=True) as s:
        log = open(os.path.join(s.dir, "base.log"), "w")
        base = subprocess.Popen(["ros2", "launch", "greenhouse_base_executive", "base_executive.launch.py", "use_ekf:=true", "bench_override:=true"], stdout=log, stderr=subprocess.STDOUT,
                                stdin=subprocess.DEVNULL, start_new_session=True, env=dict(os.environ, ROS_DOMAIN_ID=str(D.DOMAIN)))
        R = D.Rec(base=True); est, odo, bias, tf = [], [], [], []; n = R.n
        row = lambda m: (R.st(m.header), time.time(), m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation))
        def sub(typ, topic, keep):
            def cb(m): R._count += 1; keep(m)                       # the recorder sleeps 20 ms when it sees no new count: every callback must count
            n.create_subscription(typ, topic, cb, 50)
        sub(Odometry, "/odometry/filtered", lambda m: est.append(row(m))); sub(Odometry, "/odom", lambda m: odo.append(row(m)))
        sub(Float64, "/gyro_zero/bias", lambda m: bias.append((time.time(), m.data)))
        sub(TFMessage, "/tf", lambda m: tf.extend(time.time() for t in m.transforms if t.child_frame_id == "base_footprint"))
        ac = ActionClient(n, DriveSegment, "/row_drive/drive_segment"); segs = []

        def drive(dist, on_go=None):
            g = DriveSegment.Goal(); g.distance_m, g.max_speed_mps, g.timeout_s = float(dist), SPEED, 30.0
            f = ac.send_goal_async(g); t0 = time.time()
            while not f.done(): time.sleep(0.005)
            rf = f.result().get_result_async(); t_fault = on_go() if on_go else None
            while not rf.done() and time.time() - t0 < 40: time.sleep(0.005)
            r = rf.result().result if rf.done() else None
            return dict(dist=dist, t0=t0, t1=time.time(), code=r.error_code if r else None, travelled=r.travelled_m if r else None, t_fault=t_fault)
        try:
            assert ac.wait_for_server(timeout_sec=30.0), "no row_drive"
            t_park = time.time(); time.sleep(PARK)
            for d in DIST: segs.append(drive(d)); print(f"[{kind}] {d:+.1f} m: code {segs[-1]['code']}, reported {segs[-1]['travelled']}", flush=True); time.sleep(PAUSE)

            def kill_gyro():
                time.sleep(3.0)
                pid = [int(p) for p in subprocess.run(["pgrep", "-g", str(s.pgid), "-f", "gyro_zero"], capture_output=True, text=True).stdout.split()]
                assert pid, "gyro_zero not found in this run"
                t = time.time(); [os.kill(p, signal.SIGKILL) for p in pid]; return t
            lost = drive(1.8, kill_gyro); time.sleep(3.0); pubs = len(n.get_publishers_info_by_topic("/odometry/filtered"))
            tf_nodes = sorted({i.node_name for i in n.get_publishers_info_by_topic("/tf")})
        finally:
            for sig in (signal.SIGINT, signal.SIGKILL):
                try: os.killpg(base.pid, sig); base.wait(timeout=8); break
                except ProcessLookupError: break
                except subprocess.TimeoutExpired: pass
            R.save(os.path.join(s.dir, "rec.npz")); cmd = np.array(R.cmd, dtype=float).reshape(-1, 3); R.close()
        np.savez_compressed(os.path.join(s.dir, "ekf.npz"), est=np.array(est), odo=np.array(odo), bias=np.array(bias), tf=np.array(tf)); meta = s.meta()
    meta["V4"] = D.v4(meta["rtf_series"]); meta["valid"] = D.validity(s.dir)
    json.dump(dict(meta=meta, t_park=t_park, segs=segs, lost=lost, est_publishers=pubs, tf_nodes=tf_nodes), open(os.path.join(s.dir, "segments.json"), "w"), indent=1, default=lambda o: o.item() if hasattr(o, "item") else o.tolist())
    print(f"[{kind}] V4 {meta['V4']['PASS']} V6 {meta['valid']['V6']['PASS']} V7 {meta['valid']['V7']['PASS']} est {len(est)} bias {len(bias)} tf {len(tf)}", flush=True)


def pose(a, t0, t1, c):
    """mean x, y, yaw over [t0, t1]; columns c = (time, x, y, yaw)"""
    w = a[(a[:, c[0]] >= t0) & (a[:, c[0]] < t1)]; return np.array([w[:, c[1]].mean(), w[:, c[2]].mean(), w[:, c[3]].mean()])


def rel(p, q):
    """q seen from p: along, sideways [m], heading [deg]"""
    d = q[:2] - p[:2]; c, s = math.cos(p[2]), math.sin(p[2]); return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], math.degrees(q[2] - p[2])])


def analyze():
    rows = []; add = lambda r, k, what, v, lim, ok: rows.append(dict(rule=r, run=k, what=what, value=v, limit=lim, PASS=None if ok is None else bool(ok))); info = None
    for k in RUNS:
        d = os.path.join(OUT, "runs", f"ekf_{k}"); j = json.load(open(os.path.join(d, "segments.json"))); z = np.load(os.path.join(d, "ekf.npz")); g = np.load(os.path.join(d, "rec.npz"))["gt"]; m = j["meta"]; info = info or m
        q = g[:, 4:8]; gt = np.c_[g[:, 0], g[:, 1], g[:, 2], np.unwrap(np.arctan2(2 * (q[:, 3] * q[:, 2] + q[:, 0] * q[:, 1]), 1 - 2 * (q[:, 1] ** 2 + q[:, 2] ** 2)))]
        est, odo = (np.c_[a[:, 0], a[:, 2], a[:, 3], np.unwrap(a[:, 4])] for a in (z["est"], z["odo"])); c = (0, 1, 2, 3)
        v = m["valid"]; add("V", k, "real time, link, clock", f"speed min {m['V4']['rtf_min']:.3f}", "V4, V6, V7", m["V4"]["PASS"] and v["V6"]["PASS"] and v["V7"]["PASS"])
        T = [[rel(pose(a, s["t0"] - 1.5, s["t0"] - 0.2, c), pose(a, s["t1"] + 3, s["t1"] + 6, c)) for s in j["segs"]] for a in (gt, est, odo)]; T = np.array(T)         # (truth, fused, wheel-only) x segment x (along, side, heading)
        stop = 1e3 * (T[0, :, 0] - np.array(DIST)) * np.sign(DIST); e = T[1] - T[0]; w = T[2] - T[0]; f = lambda x, n=1: " / ".join(f"{y:+.{n}f}" for y in x)
        add("E1", k, "stop error along the row, 4 segments [mm]", f(stop), "20", all(s["code"] == 0 for s in j["segs"]) and np.abs(stop).max() <= 20)
        add("E2", k, "estimate - truth, sideways [mm]", f(1e3 * e[:, 1]), "20", np.abs(e[:, 1]).max() <= 0.020)
        add("E3", k, "estimate - truth, heading [deg]", f(e[:, 2], 2), "0.5", np.abs(e[:, 2]).max() <= 0.5)
        t1 = j["segs"][0]["t0"]; p = est[(est[:, 0] >= t1 - 50) & (est[:, 0] < t1 - 0.2)]; dy, dp = math.degrees(np.ptp(p[:, 3])), 1e3 * max(np.ptp(p[:, 1]), np.ptp(p[:, 2]))
        add("E4", k, "parked 50 s: heading [deg], position [mm] range of the estimate", f"{dy:.4f}, {dp:.3f}", "0.05, 1", dy <= 0.05 and dp <= 1)
        L = j["lost"]; a = z["est"]; a = a[(a[:, 1] >= j["t_park"]) & (a[:, 1] < L["t_fault"])]; hz, gap = (len(a) - 1) / (a[-1, 1] - a[0, 1]), 1e3 * np.diff(a[:, 1]).max()
        tfhz = float(((z["tf"] >= j["t_park"]) & (z["tf"] < L["t_fault"])).sum() / (L["t_fault"] - j["t_park"]))
        add("E5", k, "estimate rate [Hz], longest gap [ms], TF odom->base rate [Hz], publishers of the estimate", f"{hz:.1f}, {gap:.0f}, {tfhz:.1f}, {j['est_publishers']}", ">= 45, <= 100, one source", hz >= 45 and gap <= 100 and tfhz <= 1.1 * hz and j["est_publishers"] == 1)
        dt = L["t1"] - L["t_fault"]; mv = gt[(gt[:, 0] >= L["t1"] + 1.5) & (gt[:, 0] < L["t1"] + 2.8)]; still = 1e3 * max(np.ptp(mv[:, 1]), np.ptp(mv[:, 2]))
        add("E6", k, "gyro program killed while driving: end code, after [s], movement afterwards [mm]", f"{L['code']}, {dt:.2f}, {still:.2f}", "4 (ODOM_LOST), 0.8, 1", L["code"] == 4 and dt <= 0.8 and still <= 1)
        if k != "zero": add("PC1", k, "wheel-only heading error [deg] (must be too large)", f(w[:, 2], 2), "> 0.5 somewhere", np.abs(w[:, 2]).max() > 0.5)
        else: add("reported", k, "wheel-only heading error [deg]", f(w[:, 2], 2), "-", None)
        add("reported", k, "true sideways drift per segment [mm]", f(1e3 * T[0, :, 1], 0), "-", None); add("reported", k, "true heading change per segment [deg]", f(T[0, :, 2], 2), "-", None)
        s0, s1 = j["segs"][0]["t0"], j["segs"][-1]["t1"]; A = [rel(pose(a, s0 - 1.5, s0 - 0.2, c), pose(a, s1 + 3, s1 + 6, c)) for a in (gt, est, odo)]
        for nme, a in (("fused", A[1]), ("wheel-only", A[2])): x = a - A[0]; add("reported", k, f"after all 4 segments (7.2 m), {nme} minus truth: position [mm], heading [deg]", f"{1e3 * math.hypot(x[0], x[1]):.0f}, {x[2]:+.2f}", "-", None)
        add("reported", k, "learned gyro bias at the end [deg/s]", f"{math.degrees(z['bias'][-1, 1]):.3f}", "-", None)
    jd = [r for r in rows if r["PASS"] is not None]; n = sum(r["PASS"] for r in jd)
    json.dump(dict(git=info["git"], dirty=info["git_dirty"], date=info["date"], rows=rows), open(os.path.join(OUT, "results.json"), "w"), indent=1)
    S = ["# Step 6b, stop on the fused position estimate: results (generated by `tools/base_ekf/base_ekf_live.py analyze`)", "", f"Commit {info['git']}, first run {info['date']}. **{n} of {len(jd)} checks pass.**", "",
         "Simulation only, flat floor. IMU errors and the 1 deg steering zero error are ASSUMED. No real IMU or encoder has been connected.", "", "| Rule | Run | Check | Result | Limit | Verdict |", "|---|---|---|---|---|---|"]
    S += [f"| {r['rule']} | {r['run']} | {r['what']} | {r['value']} | {r['limit']} | {'reported' if r['PASS'] is None else 'PASS' if r['PASS'] else '**FAIL**'} |" for r in rows]
    open(os.path.join(OUT, "SUMMARY.md"), "w").write("\n".join(S) + "\n"); print("\n".join(S))


if __name__ == "__main__":
    run(sys.argv[2]) if sys.argv[1] == "run" else analyze()
