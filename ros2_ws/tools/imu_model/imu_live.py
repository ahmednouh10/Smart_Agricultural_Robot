#!/usr/bin/env python3
"""Roadmap step 4, live test of the IMU path (rules: sim_results/imu_model/RULES.md). MuJoCo -> error model -> base ESP32 -> serial -> /imu/data.

  python3 imu_live.py run ideal | run noisy      one simulation each (ideal = every sensor error off; noisy = motors.yaml values)
  python3 imu_live.py analyze                    results.json + SUMMARY.md from the recordings, no hand-typed number

ideal: stand, left turn, right turn, drive up the 5 deg ramp, stand. noisy: 65 s parked, one left turn, parked arm motion."""
import json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
os.environ["GH_CAMPAIGN"] = "imu_model"
sys.path[:0] = [os.path.join(TOOLS, "mujoco_deployable"), os.path.join(TOOLS, "mujoco_base")]
import dcommon as D
import run_base as RB
OUT = os.path.join(WS, "sim_results", "imu_model"); DEG = math.pi / 180
IDEAL = ";".join("imu." + s for s in ("mount_error=0", "lowpass=0", "scale_error=0", "gyro_range=1e6", "gyro_counts_per_dps=1e9", "gyro_noise=0", "gyro_bias=0",
                                      "gyro_bias_walk=0", "accel_range=1e6", "accel_counts_per_g=1e9", "accel_noise=0", "accel_bias=0"))
RB.SCEN["imu_ideal"] = [("rest", "hold", (8.0, 0.0, 0.0)), ("left", "hold", (7.0, 0.2, 15.0)), ("left_stop", "hold", (3.0, 0.0, 0.0)), ("right", "hold", (7.0, 0.2, -15.0)),
                        ("right_stop", "hold", (3.0, 0.0, 0.0)), ("climb", "until_x", (0.2, 5.0, 60.0)), ("ramp_rest", "hold", (8.0, 0.0, 0.0))]
RB.SCEN["imu_noisy"] = [("rest", "hold", (65.0, 0.0, 0.0)), ("left", "hold", (7.0, 0.2, 15.0)), ("left_stop", "hold", (3.0, 0.0, 0.0))]


def arm_motion(R):
    """lift +50 mm and shoulder +0.1 rad and back, 4 s, smooth (1 - cos) profile: what the IMU feels while the arm works"""
    q0 = R.q(); T, A = 4.0, np.array([0.05, 0.1, 0.0, 0.0]); w = 2 * math.pi / T; pts = []
    for t in np.arange(0.05, T + 1e-9, 0.05):
        pts.append((t, q0 + A * (1 - math.cos(w * t)) / 2, A * w * math.sin(w * t) / 2, A * w * w * math.cos(w * t) / 2))
    pts[-1] = (T, q0, np.zeros(4), np.zeros(4)); t0 = time.time(); r = R.send(pts); return dict(name="arm", t0=t0, t1=t0 + T, code=r["code"])


def run(kind):
    from sensor_msgs.msg import Imu
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    import tf2_ros, rclpy
    with D.SimRun(f"imu_{kind}", world="greenhouse", sets=IDEAL if kind == "ideal" else "", out=os.path.join(OUT, "runs")) as s:
        R = D.Rec(base=True); imu = []; info = {}
        def cb(m):
            w, a = m.angular_velocity, m.linear_acceleration; R._count += 1
            imu.append((R.st(m.header), time.time(), w.x, w.y, w.z, a.x, a.y, a.z))
            if not info: info.update(frame=m.header.frame_id, cov0=m.orientation_covariance[0], q_nan=all(math.isnan(v) for v in (m.orientation.x, m.orientation.y, m.orientation.z, m.orientation.w)))
        R.n.create_subscription(Imu, "/imu/data", cb, QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))
        buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, R.n); time.sleep(1.0)
        try:
            segs = RB.run_scenario(R, f"imu_{kind}", s.pgid)
            if kind == "noisy": segs.append(arm_motion(R))
            info["tf"] = bool(buf.can_transform("base_link", info.get("frame", "?"), rclpy.time.Time()))
        finally:
            R.save(os.path.join(s.dir, "rec.npz")); R.close()
        np.save(os.path.join(s.dir, "imu.npy"), np.array(imu)); meta = s.meta()
    meta["V4"] = D.v4(meta["rtf_series"]); meta["valid"] = D.validity(s.dir)
    json.dump(dict(meta=meta, segments=segs, info=info), open(os.path.join(s.dir, "segments.json"), "w"), indent=1, default=RB._js)
    print(f"[imu_{kind}] V4 {meta['V4']['PASS']} V6 {meta['valid']['V6']['PASS']} V7 {meta['valid']['V7']['PASS']} imu samples {len(imu)} {info}", flush=True)


class Run:
    def __init__(self, kind):
        self.dir = os.path.join(OUT, "runs", f"imu_{kind}"); j = json.load(open(os.path.join(self.dir, "segments.json")))
        self.meta, self.info, self.seg = j["meta"], j["info"], {s["name"]: s for s in j["segments"]}
        self.imu = np.load(os.path.join(self.dir, "imu.npy")); z = np.load(os.path.join(self.dir, "rec.npz")); self.gt = z["gt"]
        self.tr = D.Truth(self.dir, z["diag"], z["clock_ref"])
    def w(self, a, t0, t1): return a[(a[:, 0] >= t0) & (a[:, 0] < t1)]
    def euler(self):                                                  # true roll, pitch, yaw (unwrapped) over gt
        x, y, z, w = self.gt[:, 4:8].T
        return np.c_[self.gt[:, 0], np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)), np.arcsin(np.clip(2 * (w * y - z * x), -1, 1)),
                     np.unwrap(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))]
    def yaw(self, t0, t1, sign=1.0):
        i = self.w(self.imu, t0, t1); e = self.euler(); tr = np.interp([i[0, 0], i[-1, 0]], e[:, 0], e[:, 3])
        return float(np.trapz(sign * i[:, 4], i[:, 0])) / DEG, float(tr[1] - tr[0]) / DEG
    def delay_ms(self, t0, t1):
        i = self.w(self.imu, t0, t1); T = self.tr; s = np.arange(0, 80.1, 0.5) * 1e-3; y = i[:, 4] - i[:, 4].mean(); c = []
        for d in s: x = np.interp(i[:, 0] - d, T.t, T["true_gz"]); c.append(float(np.corrcoef(x, y)[0, 1]))
        k = int(np.argmax(c)); return s[k] * 1e3, c[k]


def analyze():
    rows = []; add = lambda r, what, val, lim, ok: rows.append(dict(rule=r, what=what, value=val, limit=lim, PASS=None if ok is None else bool(ok)))
    A, B = Run("ideal"), Run("noisy")
    for n, r in (("ideal", A), ("noisy", B)):
        v = r.meta["valid"]; ok = r.meta["V4"]["PASS"] and v["V6"]["PASS"] and v["V7"]["PASS"]
        add("valid", f"{n} run: real time, link, clock", f"speed min {r.meta['V4']['rtf_min']:.4f}", "V4, V6, V7 of step 3", ok)
    s = A.seg["rest"]; t0, t1 = s["t1"] - 5.0, s["t1"]; i = A.w(A.imu, t0, t1); e = A.w(A.euler(), t0, t1).mean(0); r_, p_ = e[1], e[2]
    up = np.array([-math.sin(p_), math.sin(r_) * math.cos(p_), math.cos(r_) * math.cos(p_)]); f = float(i[:, 5:8].mean(0) @ up)
    add("I1", "standing: specific force along world-up", f"{f:.4f} m/s2", "9.81 +- 0.5 %", abs(f / 9.81 - 1) <= 0.005)
    g = np.abs(i[:, 2:5].mean(0)).max() / DEG; add("I1", "standing: largest mean rate", f"{g:.4f} deg/s", "< 0.02", g < 0.02)
    def turn(sign):
        out = []
        for a, want in (("left", 1), ("right", -1)):
            m, t = A.yaw(A.seg[a]["t0"], A.seg[a + "_stop"]["t1"], sign); out.append((a, m, t, m * want > 0 and abs(m - t) <= max(0.2, 0.01 * abs(t))))
        return out
    for a, m, t, ok in turn(1.0): add("I2", f"{a} turn: integrated rate z / true yaw change", f"{m:+.3f} / {t:+.3f} deg", "sign, 1 % or 0.2 deg", ok)
    add("PC1", "z axis flipped: I2 must fail", "fails" if not any(x[3] for x in turn(-1.0)) else "NOT DETECTED", "both turns fail", not any(x[3] for x in turn(-1.0)))
    s = A.seg["ramp_rest"]; i = A.w(A.imu, s["t1"] - 4, s["t1"]); a = i[:, 5:8].mean(0); pm = math.atan2(-a[0], math.hypot(a[1], a[2])) / DEG; pt = A.w(A.euler(), s["t1"] - 4, s["t1"])[:, 2].mean() / DEG
    add("I3", "on the ramp: pitch from accelerometer / true", f"{pm:+.3f} / {pt:+.3f} deg", "0.3 deg", abs(pm - pt) <= 0.3)
    s = B.seg["rest"]; i = B.w(B.imu, s["t1"] - 60, s["t1"]); dt = np.diff(i[:, 0]); hz = len(dt) / (i[-1, 0] - i[0, 0]); gap = 1e3 * max(dt.max(), np.diff(i[:, 1]).max())
    add("I8", "rate over 60 s", f"{hz:.2f} Hz", "95 to 105", 95 <= hz <= 105); add("I8", "longest gap (stamp and arrival)", f"{gap:.1f} ms", "<= 50", gap <= 50)
    f = B.info; add("I8", "frame, known to TF, orientation unavailable", f"{f['frame']}, {f['tf']}, cov {f['cov0']:.0f}, NaN {f['q_nan']}", "imu_link, True, -1, True", f["frame"] == "imu_link" and f["tf"] and f["cov0"] == -1 and f["q_nan"])
    for n, r in (("ideal", A), ("configured filter", B)):
        d, c = r.delay_ms(r.seg["left"]["t0"], r.seg["left_stop"]["t1"]); add("I10", f"delay of rate z, {n} (correlation {c:.4f})", f"{d:.1f} ms", "<= 30", d <= 30)
    z = i[:, 4]; raw = float(np.trapz(z, i[:, 0])) / DEG; k = i[:, 0] < i[0, 0] + 5; t = i[~k]; cor = float(np.trapz(t[:, 4] - z[k].mean(), t[:, 0])) / DEG
    add("reported", "heading drift, 60 s parked, raw gyro", f"{raw:+.2f} deg", "-", None); add("reported", "same, bias measured in the first 5 s removed (55 s)", f"{cor:+.3f} deg", "-", None)
    s = B.seg["arm"]; m = B.w(B.imu, s["t0"], s["t1"]); add("reported", "accelerometer spread x / y / z, arm moving", " / ".join(f"{v:.3f}" for v in m[:, 5:8].std(0)) + " m/s2", "-", None)
    add("reported", "the same, parked", " / ".join(f"{v:.3f}" for v in i[:, 5:8].std(0)) + " m/s2", "-", None)
    add("reported", "gyro spread z, arm moving / parked", f"{m[:, 4].std() / DEG:.3f} / {i[:, 4].std() / DEG:.3f} deg/s", "-", None)
    judged = [r for r in rows if r["PASS"] is not None]; n = sum(r["PASS"] for r in judged)
    json.dump(dict(git=A.meta["git"], dirty=A.meta["git_dirty"], date=A.meta["date"], rows=rows), open(os.path.join(OUT, "results.json"), "w"), indent=1)
    L = ["# Step 4, IMU path: live results (generated by `tools/imu_model/imu_live.py analyze`)", "", f"Commit {A.meta['git']}, runs {A.meta['date']} and {B.meta['date']}. **{n} of {len(judged)} checks pass.**", "",
         "Simulation only: no real IMU has been connected. All sensor errors are ASSUMED values (`motors.yaml`, `sim_plant.imu`).", "I4 to I7 and PC2 are unit tests (`test_imu_model.cpp`), I9 is `TwoEsp32.I9_*` in `test_system.cpp`.", "",
         "| Rule | Check | Result | Limit | Verdict |", "|---|---|---|---|---|"]
    L += [f"| {r['rule']} | {r['what']} | {r['value']} | {r['limit']} | {'reported' if r['PASS'] is None else 'PASS' if r['PASS'] else '**FAIL**'} |" for r in rows]
    open(os.path.join(OUT, "SUMMARY.md"), "w").write("\n".join(L) + "\n"); print("\n".join(L))


if __name__ == "__main__":
    run(sys.argv[2]) if sys.argv[1] == "run" else analyze()
