#!/usr/bin/env python3
"""Diagnosis of the idle wheel-speed bias (reviewer item 1, 2026-11-27): the Pi reports about -0.08 rad/s at standstill, truth 0.
Parked 25 s on the flat world, drive axis held by the firmware position PI; compares the reported speed, the truth speed, the duty
and the wheel encoder counts (rebuilt from the truth wheel angles with the same floor() the simulated encoder uses)."""
import json, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import dcommon as C
tag = sys.argv[1] if len(sys.argv) > 1 else "diag_idle"; extra = ""
with C.SimRun(tag, sets=extra) as s:
    R = C.Rec(); drive = "--drive" in sys.argv
    if drive:                                    # drive 4 s (0.15 m/s, yaw 0.1 rad/s) as in the gate-M demo, then a zero command, then 25 s of rest
        time.sleep(2.0); t_end = time.time() + 4.0
        while time.time() < t_end: R.cmd_vel(0.15, 0.1); time.sleep(0.05)
        for _ in range(20): R.cmd_vel(0.0, 0.0); time.sleep(0.05)
        t_rest = time.time()
    time.sleep(25.0); R.save(os.path.join(s.dir, "rec.npz")); R.close(); m = s.meta()
globals().setdefault('t_rest', 0)
T = C.Truth(s.dir, np.load(os.path.join(s.dir, "rec.npz"))["diag"], np.load(os.path.join(s.dir, "rec.npz"))["clock_ref"])
z = np.load(os.path.join(s.dir, "rec.npz")); js, names = z["js"], json.loads(str(z["js_names"]))
nj = len(names); wl, wr = names.index("rear_left_wheel_joint"), names.index("rear_right_wheel_joint")
tj = js[:, 0]; vrep = 0.5 * (js[:, 1 + nj + wl] + js[:, 1 + nj + wr]); sel = tj > (t_rest + 3.0 if drive else tj[0] + 3.0)
vt = 0.5 * (T["w_wheel_r"] + T["w_wheel_l"]); st = T.t > (t_rest + 3.0 if drive else T.t[0] + 3.0)
cpr = 2048 / (2 * np.pi)
# encoder counts as the simulated encoder makes them: floor(wheel angle * counts per rad); the log has the wheel SPEEDS, so integrate
th_r = np.cumsum(T["w_wheel_r"]) * 1e-3; th_l = np.cumsum(T["w_wheel_l"]) * 1e-3
res = dict(reported_mean=float(vrep[sel].mean()), reported_std=float(vrep[sel].std()), reported_nonzero_frac=float(np.mean(np.abs(vrep[sel]) > 1e-6)),
           reported_values=sorted({round(float(x), 4) for x in vrep[sel]})[:10],
           truth_mean=float(vt[st].mean()), truth_std=float(vt[st].std()), truth_peak=float(np.abs(vt[st]).max()),
           duty_rms=float(np.sqrt(np.mean(T["duty"][st] ** 2))), duty_mean=float(T["duty"][st].mean()),
           duty_sign_changes_per_s=float(np.sum(np.diff(np.sign(T["duty"][st])) != 0) / (T.t[-1] - (t_rest if drive else T.t[0]) - 3.0)),
           carrier_err_mean_counts=float(np.mean(T["carrier_err"][st]) * cpr), carrier_err_std_counts=float(np.std(T["carrier_err"][st]) * cpr),
           wheel_travel_rad=float(np.ptp(th_r[st]) + np.ptp(th_l[st])), one_count_in_20ms_rad_s=1.0 / (0.02 * cpr), cpr_per_rad=cpr)
print(json.dumps(res, indent=1)); json.dump(dict(res=res, meta=m), open(os.path.join(s.dir, "diag.json"), "w"), indent=1)
