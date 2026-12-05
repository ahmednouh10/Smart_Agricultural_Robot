#!/usr/bin/env python3
"""A5 analysis 2: latency budget of the camera -> arm loop, why servoing while moving hunts, and what a static standoff alignment needs.

Everything is a pure-Python model (numpy). Each delay item is labelled VERIFIED (read from a repo file), MEASURED (timed here on synthetic data, this laptop) or
ASSUMED (no source in the repo: replace from the bench). Writes docs/rnd/2026-12-05/drafts/servo/analysis/latency_budget.json.

Model of the alignment loop (one lateral axis, i.e. tcp y or tcp x; the two are independent for this arm):
    e(t)   = petiole position - TCP position along that axis [m]   (the quantity the 1.5 mm exit rule and the 2.39 mm capture region look at)
    camera measures e(t - tau_m) every 1/f_m s with noise sigma_m, aligner turns the estimate into a velocity v = clip(K * e_est, +-v_max) (30 Hz timer),
    the arm executes v after tau_a seconds with a first-order lag T_a:  d(TCP)/dt = lag(v(t - tau_a)).
    "compensated" = the aligner adds the TCP displacement since the image stamp (known from /joint_states + forward kinematics, stale by s_js): e_est sees
    the TCP position at t - s_js instead of t - tau_m.  "uncompensated" = the raw (stale) measurement is used."""
import math
import os
import sys
import time

import numpy as np

from _common import CFG_BRINGUP, REPO, WS, git_show, joint_limits_moveit, load_arm_ik, load_json, load_yaml, write_json, ARM

SIGMA_M_MM = 0.3            # ASSUMED depth-fit noise of the petiole axis [mm]; PERCEPTION_DESIGN 15.4 quotes 0.1-0.5 mm depth noise at 10-15 cm; sensitivity 0.1 / 0.5 below
E0_MM = 4.0                 # ASSUMED start error at the pre-cut pose [mm] (B4 refined estimate: median 1.33 mm, A4 results; look-pose estimate up to 15 mm)
EXIT_MM = 1.5               # exit threshold of the architecture (05_cut_sequence.mmd, student Q3)
CAPTURE_HALF_MM = 2.39      # jaw capture half-width (jaw_capture.json)
N_FRAMES = 3                # ASSUMED number of consecutive frames below the exit threshold


def delays():
    """Delay items [s] as (min, typ, max, label, source)."""
    hw = load_yaml(os.path.join(CFG_BRINGUP, "motors.yaml"))["hardware"]
    lead = float(hw["link"]["lead_time"]); rate = float(hw["link"]["rate_hz"]); baud = float(hw["link"]["baud"])
    t_serial = 100 * 10.0 / baud                                       # COMMAND ~100 B (PROTOCOL.md), 10 bit per byte on the line
    yolo = 0.057                                                       # PERCEPTION_DESIGN.md amendment A2: 57 ms on the RTX 3050 (measured there)
    return dict(
        measure=[("camera exposure + sensor + USB", 0.017, 0.033, 0.050, "ASSUMED (one 30 fps frame period); D405 latency not in the repo"),
                 ("aligned depth + colour handling on the laptop", 0.005, 0.010, 0.020, "ASSUMED"),
                 ("petiole refit_local()", None, None, None, "MEASURED here (synthetic cloud, this laptop CPU)"),
                 ("DDS laptop -> Pi (CycloneDDS)", 0.002, 0.005, 0.030, "ASSUMED (LAN 2 ms ... Wi-Fi 30 ms); to measure on the real link"),
                 ("aligner publish timer (30 Hz)", 0.0, 0.017, 0.033, "ASSUMED design value")],
        yolo=("YOLO26-L inference (only when YOLO is run on the frame)", yolo, yolo, yolo, "VERIFIED PERCEPTION_DESIGN.md A2: 57 ms"),
        act=[("Servo publish period (waits for the next cycle)", 0.0, 0.017, 0.034, "VERIFIED moveit_servo share config: publish_period 0.034"),
             ("Servo Butterworth filter (butterworth_filter_coeff 1.5)", 0.020, 0.040, 0.060, "ASSUMED group delay of the 2nd-order low-pass at 29 Hz"),
             ("JTC update tick (100 Hz)", 0.0, 0.005, 1.0 / 100, "VERIFIED controllers.yaml update_rate 100"),
             ("first trajectory segment (time_from_start = publish_period)", 0.017, 0.034, 0.034, "VERIFIED Servo composeJointTrajMessage (upstream humble)"),
             ("serial link + ESP32 lead time (t_exec = now + 30 ms)", lead + t_serial, lead + t_serial, lead + t_serial, "VERIFIED motors.yaml hardware.link.lead_time + 100 B at 921.6 kbaud"),
             ("stepper + belt load mode (a quarter period of 15 ... 8 Hz)", 1 / (4 * 15.0), 1 / (4 * 11.0), 1 / (4 * 8.0), "INFERRED A_arm_control_optimization.md: shoulder ~8 Hz, elbow ~15 Hz")],
        joint_state_stale=("/joint_states staleness seen by the aligner (50 Hz)", 0.0, 0.010, 0.020, "VERIFIED SYSTEM_OVERVIEW 2.2: 50 Hz"),
        rate_hz=rate)


def time_refit(n_trials=12, sigma=0.0003, seed=0, stride=3, phi_deg=61.0):
    """Time and accuracy of optionb_core.refit_local() on a synthetic 5 mm petiole at 150 mm depth seen by the simulated D405 (pinhole, ray-cast pixels,
    every `stride`-th pixel like petiole_estimator). The petiole crosses the image at phi_deg from the jaw-gap axis (manifest: 61 deg). Errors are the two
    components of the fitted axis position perpendicular to the true axis: along the optical axis (approach) and in the image plane."""
    sys.path.insert(0, os.path.join(WS, "src", "greenhouse_perception"))
    from greenhouse_perception.optionb_core import refit_local
    W, H, hf, vf = 640, 360, 87.0, 58.0
    fx = (W / 2) / math.tan(math.radians(hf / 2)); fy = (H / 2) / math.tan(math.radians(vf / 2)); rng = np.random.default_rng(seed)
    R = 0.0025; C = np.array([0.1498, 0.0, -0.0608]); ph = math.radians(phi_deg)
    ax = np.array([0.0, math.cos(ph), math.sin(ph)]); nimg = np.array([0.0, -math.sin(ph), math.cos(ph)]); times = []; errs = []
    uu, vv = np.meshgrid(np.arange(100, 540, stride), np.arange(150, 340, stride)); uu = uu.ravel(); vv = vv.ravel()
    rays = np.c_[np.ones(len(uu)), (uu - W / 2) / fx, -(vv - H / 2) / fy]; rays /= np.linalg.norm(rays, axis=1)[:, None]
    o = -C; o_p = o - (o @ ax) * ax; r_p = rays - np.outer(rays @ ax, ax); a = np.einsum("ij,ij->i", r_p, r_p); b = 2 * r_p @ o_p; c = o_p @ o_p - R * R
    disc = b * b - 4 * a * c; hit = (disc > 0) & (a > 1e-12); t = (-b[hit] - np.sqrt(disc[hit])) / (2 * a[hit]); P0 = rays[hit] * t[:, None]
    for _ in range(n_trials):
        P = P0 + np.outer(rng.normal(0, sigma, len(P0)), np.array([1.0, 0, 0]))                     # depth noise along the optical axis
        P = np.vstack([P, np.c_[rng.uniform(0.12, 0.2, 150), rng.uniform(-0.1, 0.1, 150), rng.uniform(-0.1, -0.03, 150)]])   # clutter points
        p0 = C - ax * 0.03; t0 = time.perf_counter(); fit = refit_local(P, p0, ax, r_prior=R); times.append(time.perf_counter() - t0)
        if fit is not None:
            d = fit["d"]; rel = fit["p0"] - C; lat = rel - (rel @ d) * d; errs.append([lat @ np.array([1.0, 0, 0]), lat @ nimg])
    errs = np.array(errs) if errs else np.zeros((1, 2))
    return dict(n_trials=n_trials, depth_noise_mm=sigma * 1e3, n_points=int(len(P)), fit_ok=int(len(errs)), time_ms_median=1e3 * float(np.median(times)), time_ms_p95=1e3 * float(np.percentile(times, 95)),
                err_std_mm_depth_and_image_plane=[float(1e3 * errs[:, 0].std()), float(1e3 * errs[:, 1].std())], err_mean_mm_depth_and_image_plane=[float(1e3 * errs[:, 0].mean()), float(1e3 * errs[:, 1].mean())],
                note="depth noise only: no extrinsic / hand-eye calibration error, ideal ray-cast surface, no leaflets nearby")


def sum_chain(items):
    return tuple(float(sum(i[k] for i in items)) for k in (1, 2, 3))


def simulate(K, tau_m, tau_a, T_a, f_m, s_js, v_max, sigma, compensated, e0=E0_MM * 1e-3, seed=0, T=4.0, dt=0.004):
    """One run of the alignment loop. tcp[] = TCP position along the axis, target = e0 (fixed in the world).
    raw:         e_est = the last camera measurement of (target - tcp) taken tau_m ago, held until the next frame.
    compensated: the camera frame gives the target point as a world-fixed point (target + noise, converted with the arm pose at the image stamp);
                 e_est(t) = target_est - tcp(t - s_js), i.e. the arm motion since the image is subtracted (position-based servoing).
    Returns dict(t_exit, overshoot_mm, zero_crossings, max_abs_after_exit_mm)."""
    rng = np.random.default_rng(seed); n = int(T / dt) + 1; tcp = np.zeros(n); vcmd = np.zeros(n); target = e0
    vlag = 0.0; next_m = rng.uniform(0, 1 / f_m); held = None; target_est = None; ok = 0; t_exit = None; step_al = max(1, int(round(1 / 30.0 / dt))); v_now = 0.0
    for k in range(n - 1):
        t = k * dt
        if t >= next_m:
            kk = max(0, k - int(round(tau_m / dt))); noise = rng.normal(0, sigma)
            held = target - tcp[kk] + noise; target_est = tcp[kk] + held; next_m += 1 / f_m
            ok = ok + 1 if abs(held) <= EXIT_MM * 1e-3 else 0
            if ok >= N_FRAMES and t_exit is None: t_exit = t
        if k % step_al == 0:
            if held is None or t_exit is not None: v_now = 0.0
            else:
                e_est = (target_est - tcp[max(0, k - int(round(s_js / dt)))]) if compensated else held
                v_now = float(np.clip(K * e_est, -v_max, v_max))
        vcmd[k] = v_now
        ka = k - int(round(tau_a / dt)); u = vcmd[ka] if ka >= 0 else 0.0
        vlag += dt / max(T_a, dt) * (u - vlag); tcp[k + 1] = tcp[k] + vlag * dt
    e_true = target - tcp; i0 = int(round((t_exit if t_exit is not None else T) / dt))
    after = e_true[min(i0, n - 1):]; cross = int(np.sum(np.sign(e_true[:-1]) * np.sign(e_true[1:]) < 0))
    return dict(t_exit=t_exit, overshoot_mm=float(1e3 * max(0.0, -e_true.min())), zero_crossings=cross, max_abs_after_exit_mm=float(1e3 * np.abs(after).max()))


def loop_study(d):
    """Gain / delay sweep for the compensated and uncompensated loop."""
    meas_chain = [i for i in d["measure"] if i[1] is not None]
    fit_ms = d["fit"]["time_ms_median"] / 1e3
    m_min = sum(i[1] for i in meas_chain) + 0.8 * fit_ms; m_typ = sum(i[2] for i in meas_chain) + fit_ms; m_max = sum(i[3] for i in meas_chain) + 1.5 * fit_ms
    a_min, a_typ, a_max = sum_chain(d["act"])
    cases = dict(min=(m_min, a_min), typ=(m_typ, a_typ), max=(m_max, a_max)); out = dict(chain=dict(measure_s=[m_min, m_typ, m_max], act_s=[a_min, a_typ, a_max]), table=[])
    for case, (tm, ta) in cases.items():
        for comp in (False, True):
            for K in (1.0, 2.0, 4.0, 8.0, 12.0):
                rs = [simulate(K, tm, ta - 0.03, 0.03, 10.0, d["joint_state_stale"][2], 0.010, SIGMA_M_MM * 1e-3, comp, seed=s) for s in range(15)]
                te = [r["t_exit"] for r in rs if r["t_exit"] is not None]
                out["table"].append(dict(case=case, compensated=comp, K_per_s=K, loop_delay_s=tm + ta, exit_fraction=len(te) / len(rs), t_exit_median=float(np.median(te)) if te else None,
                                         t_exit_p95=float(np.percentile(te, 95)) if te else None, overshoot_mm_median=float(np.median([r["overshoot_mm"] for r in rs])),
                                         zero_crossings_median=float(np.median([r["zero_crossings"] for r in rs])), max_after_exit_mm_p95=float(np.percentile([r["max_abs_after_exit_mm"] for r in rs if r["max_abs_after_exit_mm"] is not None], 95))))
    return out


def moving_case(d):
    """Staleness error of a measurement taken while the TCP moves toward the target at speed v (no compensation vs compensation with s_js jitter)."""
    m_typ = sum(i[2] for i in d["measure"] if i[1] is not None) + d["fit"]["time_ms_median"] / 1e3; m_max = sum(i[3] for i in d["measure"] if i[1] is not None) + 1.5 * d["fit"]["time_ms_median"] / 1e3
    s_js = d["joint_state_stale"]; res = []
    for label, v in (("stroke mean speed (measured in mujoco_integrated: 30 mm in about 1.26 s)", 0.030 / 1.26), ("Pilz LIN limit max_trans_vel", 0.10), ("alignment cap (CANDIDATE)", 0.006)):
        res.append(dict(label=label, v_mm_s=v * 1e3, stale_err_uncompensated_mm_typ=v * m_typ * 1e3, stale_err_uncompensated_mm_max=v * m_max * 1e3,
                        stale_err_compensated_mm_max=v * s_js[3] * 1e3, over_capture_uncompensated=bool(v * m_typ * 1e3 > CAPTURE_HALF_MM), over_capture_compensated=bool(v * s_js[3] * 1e3 > CAPTURE_HALF_MM)))
    return res


def quantisation():
    """Smallest TCP step each actuator can make (lever arms from cut_tolerances.yaml header: shoulder 0.559, elbow 0.361, pitch 0.157, lift 1:1)."""
    m = load_yaml(os.path.join(CFG_BRINGUP, "motors.yaml")); hw = m["hardware"]["axes"]; full = m["hardware"]["stepper_full_steps"]
    lev = dict(shoulder_joint=0.559, elbow_joint=0.361, wrist_pitch_joint=0.157)
    out = {}
    lead = m["lift_joint"]["lead"]; ms = hw["lift_joint"]["microsteps"]; out["lift_microstep_mm"] = 1e3 * lead / (full * ms)
    out["lift_encoder_count_mm"] = 1e3 * lead / hw["lift_joint"]["encoder"]["cpr"]
    for j in ("shoulder_joint", "elbow_joint"):
        ratio = m[j]["ratio"]; ms = hw[j]["microsteps"]; rad = 2 * math.pi / (full * ms * ratio)
        out[j + "_microstep_mrad"] = rad * 1e3; out[j + "_microstep_at_tcp_mm"] = rad * lev[j] * 1e3
        enc = 2 * math.pi / (hw[j]["encoder"]["cpr"] * ratio); out[j + "_encoder_count_mrad"] = enc * 1e3; out[j + "_encoder_count_at_tcp_mm"] = enc * lev[j] * 1e3
    plant = git_show("step3-mujoco-actuators:ros2_ws/src/greenhouse_robot_bringup/config/motors.yaml")
    db = None
    if plant:
        import yaml as _y; db = float(_y.safe_load(plant)["sim_plant"]["servo"]["deadband_us"])
    us = hw["wrist_pitch_joint"]["pwm_us_per_rad"]
    out["wrist_pitch"] = dict(pwm_us_per_rad=us, deadband_us_sim_plant=db, deadband_mrad=None if db is None else db / us * 1e3,
                              deadband_at_tcp_mm=None if db is None else db / us * lev["wrist_pitch_joint"] * 1e3,
                              deadband_at_tcp_mm_if_double=None if db is None else 2 * db / us * lev["wrist_pitch_joint"] * 1e3,
                              source="deadband: motors.yaml sim_plant.servo on branch step3-mujoco-actuators (ASSUMED: MG995 sheet 'dead band 5 us' read as total width; +-5 us is sensitivity S4)")
    return out


def servo_step_limits():
    """Largest TCP lateral speed whose velocity step stays inside the firmware's acceleration clamp (limit_margin x a_max per 10 ms tick) and the
    size of the load-mode ringing a velocity step excites (A = v / omega)."""
    ik = load_arm_ik(); man = load_json(os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "tomato_aisle_manifest.json")); lim = joint_limits_moveit()
    margin = float(load_yaml(os.path.join(CFG_BRINGUP, "motors.yaml"))["hardware"]["link"]["limit_margin"]); dt = 1.0 / 100
    rows = []
    for ar in man["areas"]:
        for side in ("left", "right"):
            for t in ar["sides"][side]:
                q = np.array(t["ik_at_stop"]["precut"], float); p, R = ik.fk(q)
                h = 1e-6; J = np.zeros((4, 4))
                for k in range(4):
                    e = np.zeros(4); e[k] = h; pp, Rp = ik.fk(q + e); pm, Rm = ik.fk(q - e)
                    th = lambda RR: math.atan2(-RR[2, 2], math.hypot(RR[0, 2], RR[1, 2]))
                    J[:, k] = np.r_[(pp - pm) / (2 * h), (th(Rp) - th(Rm)) / (2 * h)]
                Ji = np.linalg.inv(J)
                for name, ax in (("tcp_x", R[:, 0]), ("tcp_y", R[:, 1]), ("tcp_z", R[:, 2])):
                    dq = Ji @ np.r_[ax, 0.0]                              # joint rates [m/s or rad/s] per 1 m/s of TCP speed along ax, pitch held
                    vmax_clamp = min(margin * lim[j][1] * dt / abs(dq[k]) for k, j in enumerate(ARM) if abs(dq[k]) > 1e-9)
                    rows.append(dict(target=t["id"], axis=name, dq_per_mps=[float(x) for x in dq], v_step_limit_mm_s=1e3 * float(vmax_clamp)))
    res = dict(rows=rows, margin=margin, tick_s=dt)
    for name in ("tcp_x", "tcp_y", "tcp_z"):
        v = [r["v_step_limit_mm_s"] for r in rows if r["axis"] == name]; res[name + "_min_limit_mm_s"] = float(min(v)); res[name + "_median_limit_mm_s"] = float(np.median(v))
    res["ring_amplitude_mm_per_mm_s"] = {f: 1e3 * (1.0 / (2 * math.pi * f)) / 1e3 for f in (8, 15)}      # A = v/omega: mm of ringing per mm/s of speed step
    return res


def error_budget():
    """Does exit threshold + noise + stroke end error fit into the 2.39 mm capture half-width?"""
    t5 = git_show("HEAD:ros2_ws/sim_results/mujoco_arm_tuned/tables/T5_summary.csv")
    import csv, io
    rows = {r["method"]: r for r in csv.DictReader(io.StringIO(t5))} if t5 else {}
    stroke_end = float(rows["M3d-cal"]["max TCP err [mm]"]) if rows else None; line_dev = float(rows["M3d-cal"]["max line dev [mm]"]) if rows else None
    out = dict(capture_half_mm=CAPTURE_HALF_MM, stroke_end_err_max_mm=stroke_end, stroke_line_dev_max_mm=line_dev, source="sim_results/mujoco_arm_tuned/tables/T5_summary.csv (M3d-cal row)", rows=[])
    for sigma in (0.1, 0.3, 0.5):
        allowed = CAPTURE_HALF_MM - 2 * sigma - (stroke_end or 0.0)
        out["rows"].append(dict(sigma_mm=sigma, exit_allowed_mm=allowed, exit_1p5_fits=bool(EXIT_MM <= allowed), margin_mm=allowed - EXIT_MM))
    return out


def main():
    d = delays(); d["fit"] = time_refit(); d["fit_noise_sweep"] = [time_refit(n_trials=8, sigma=s * 1e-3, seed=3) for s in (0.1, 0.3, 0.5)]
    res = dict(inputs=dict(sigma_m_mm=SIGMA_M_MM, e0_mm=E0_MM, exit_mm=EXIT_MM, capture_half_mm=CAPTURE_HALF_MM, n_frames=N_FRAMES, f_m_hz=10.0, v_max_mm_s=10.0), delays=d)
    res["loop"] = loop_study(d); res["moving"] = moving_case(d); res["quantisation"] = quantisation(); res["servo_step_limits"] = servo_step_limits(); res["error_budget"] = error_budget()
    m = res["loop"]["chain"]; yolo = d["yolo"]
    res["totals"] = dict(measure_no_yolo_s=m["measure_s"], measure_with_yolo_s=[x + yolo[1] for x in m["measure_s"]], actuation_s=m["act_s"],
                         loop_delay_no_yolo_s=[a + b for a, b in zip(m["measure_s"], m["act_s"])], loop_delay_with_yolo_s=[a + b + yolo[1] for a, b in zip(m["measure_s"], m["act_s"])])
    write_json(res, "latency_budget.json")
    return res


if __name__ == "__main__":
    r = main(); t = r["totals"]
    print("measure chain (min/typ/max) %s s, actuation %s s, loop %s s (no YOLO)" % tuple(["%.3f/%.3f/%.3f" % tuple(x) for x in (t["measure_no_yolo_s"], t["actuation_s"], t["loop_delay_no_yolo_s"])]))
    print("refit_local: median %.1f ms, p95 %.1f ms; err std (depth, image plane) %s mm" % (r["delays"]["fit"]["time_ms_median"], r["delays"]["fit"]["time_ms_p95"], r["delays"]["fit"]["err_std_mm_depth_and_image_plane"]))
    for row in r["loop"]["table"]:
        if row["case"] in ("typ", "max"):
            print(row["case"], "comp" if row["compensated"] else "raw ", "K=%4.1f" % row["K_per_s"], "exit %.2f" % row["exit_fraction"], "t50", row["t_exit_median"], "overshoot %.2f" % row["overshoot_mm_median"], "cross %.0f" % row["zero_crossings_median"], "maxafter %.2f" % row["max_after_exit_mm_p95"])
    for m_ in r["moving"]: print(m_)
    print(r["quantisation"]); print({k: v for k, v in r["servo_step_limits"].items() if k != "rows"}); print(r["error_budget"])
