#!/usr/bin/env python3
"""Metrics of the MuJoCo arm tests from the raw traces -> sim_results/mujoco_arm/results.json (RULES.md §2-§4).

  python3 tools/mujoco_arm/analyze.py          (system Python 3.10, ROS sourced: KDL model + xacro for the IK geometry)

Every number in the tables, figures and SUMMARY.md comes from results.json (report.py)."""
import hashlib, json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import mjarm as M
import run_stage_a as S
import common as C
import arm_model as A
import validate as V
from arm_ik import ArmIK

RAW = M.RAW; OUT = M.OUT
ARM = M.ARM; K = {j: k for k, j in enumerate(ARM)}
EFF = S.EFF; MOT = S.MOT; RULE = A.RULE
SCALE = {j: (1e3 if j == "lift_joint" else 180 / math.pi) for j in ARM}          # mm / deg for reports
UNIT = {j: ("mm" if j == "lift_joint" else "deg") for j in ARM}
IK = S.IK


def load(group):
    p = os.path.join(RAW, f"{group}.npz")
    if not os.path.exists(p): return None
    d = np.load(p); seg = json.load(open(os.path.join(RAW, f"{group}.json")))
    return dict(js=d["js"], cs=d["cs"], gt=d["gt"], **seg)


class Tr:
    """Time-indexed access to one group's traces."""
    def __init__(self, D):
        self.js, self.cs, self.gt = D["js"], D["cs"], D["gt"]
        self.t = self.js[:, 0]; self.q = self.js[:, 1:5]; self.qd = self.js[:, 5:9]; self.tau = self.js[:, 9:13]
        self.tc = self.cs[:, 0]; self.ref = self.cs[:, 1:5]; self.refv = self.cs[:, 5:9]; self.out = self.cs[:, 13:17]
        fs = 1.0 / np.median(np.diff(self.t))
        self.tau_f = np.column_stack([V.lowpass(self.tau[:, k], fs, 20.0) for k in range(4)])   # 20 Hz (Stage A)

    def win(self, t0, t1): return (self.t >= t0) & (self.t <= t1)

    def ref_at(self, t): return np.column_stack([np.interp(t, self.tc, self.ref[:, k]) for k in range(4)])

    def q_mean(self, t0, t1): return self.q[self.win(t0, t1)].mean(axis=0)

    def base(self, t):
        """base_link pose in the world at time t (nearest ground-truth sample): p, R."""
        i = int(np.clip(np.searchsorted(self.gt[:, 0], t), 0, len(self.gt) - 1)); g = self.gt[i]
        w, x, y, z = g[4:8]
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return g[1:4], R


def pitch_of(q): return math.atan2(-IK.fk(q)[1][2, 2], math.hypot(IK.fk(q)[1][0, 2], IK.fk(q)[1][1, 2]))


def motor_load(T, t0, t1, traj=None, t_acc=None):
    """Per joint over [t0, t1]: peak motor-side torque (Stage A rule; filtered effort + rotor inertia x commanded qdd),
    % holding (stepper) or % stall (servo), % rated, commanded rpm, saturation time, peak |command| / limit."""
    m = T.win(t0, t1); t = T.t[m]; out = {}
    if traj is not None:
        tc = np.array(traj["T"]) + t_acc; Qd = np.array(traj["V"]); Qdd = np.array(traj["A"])
    for j in ARM:
        k = K[j]; tau = T.tau_f[m, k]; raw = T.tau[m, k]
        qdd = np.interp(t, tc, Qdd[:, k], left=0, right=0) if traj is not None else np.zeros_like(t)
        rpm = float(S.motor_rpm(j, Qd[:, k]).max()) if traj is not None else 0.0
        dt = np.diff(T.t[m], append=T.t[m][-1] if m.any() else 0)
        sat = float(np.sum(dt[np.abs(raw) >= 0.999 * EFF[j]]))
        mc = (T.tc >= t0) & (T.tc <= t1); cmd = float(np.nanmax(np.abs(T.out[mc, k])) / EFF[j]) if mc.any() else math.nan
        if j == "wrist_pitch_joint":
            pk = float(np.abs(tau).max()); pct = 100 * pk / MOT[j]["torque"]; ok = pk <= RULE["servo_peak"] * MOT[j]["torque"]
            pct_rated = 100 * pk / MOT[j]["rated"]
        else:
            tm = S.motor_side(j, tau, qdd); pct = 100 * float(tm.max()) / MOT[j]["torque"]; pct_rated = 100 * float(tm.max()) / MOT[j]["rated"]
            ok = pct <= 100 * RULE["stepper"] and rpm <= RULE["stepper_rpm"] + 1e-6
        out[j] = dict(pct=pct, pct_rated=pct_rated, rpm_cmd=rpm, sat_time_s=sat, cmd_over_limit=cmd,
                      peak_effort=float(np.abs(raw).max()), ok=bool(ok))
    return out


def static_load_pct(j, tau):                       # live_demo.load_pct (Gazebo singularity checks): no filter, no rotor
    m = MOT[j]
    if j == "wrist_pitch_joint": return 100 * np.abs(tau) / m["torque"]
    if j == "lift_joint": return 100 * np.abs(tau) * m["lead"] / (2 * math.pi * m["efficiency"]) / m["torque"]
    return 100 * np.abs(tau) / (m["ratio"] * m["efficiency"]) / m["torque"]


# ------------------------------------------------------------------ V checks
def v_checks(groups):
    out = {}
    v1 = json.load(open(os.path.join(RAW, "v1_fk_identity.json")))
    # the analysis uses ArmIK() (xacro, sim_mode mock); V1 used the model's URDF: same FK?
    ik2 = ArmIK(os.path.expanduser("~/.ros/greenhouse_mujoco_arm/robot_arm.urdf")); rng = np.random.default_rng(1)
    d = max(float(np.linalg.norm(IK.fk(q)[0] - ik2.fk(q)[0])) for q in (IK.limits[:, 0] + np.ptp(IK.limits, axis=1) * rng.random(4) for _ in range(500)))
    v1["analysis_fk_vs_model_urdf_max_m"] = d; v1["PASS"] = bool(v1["PASS"] and d <= 1e-12); out["V1"] = v1
    out["V2"] = json.load(open(os.path.join(RAW, "v2_generator_identity.json")))
    rates = {}
    for g, D in groups.items():
        t = D["js"][:, 0]; dt = np.diff(t); r = {}
        for name in ("js", "cs", "gt"):
            s = set(np.round(D[name][:, 0] * 1000).astype(np.int64)); r[name] = s
        full = set(range(min(r["js"]), max(r["js"]) + 1))
        miss = {n: full - s for n, s in r.items()}
        rates[g] = dict(rate_hz=float(len(t) / (t[-1] - t[0])), frac_dt_1ms=float(np.mean(np.abs(dt - 1e-3) < 1e-4)),
                        max_gap_ms=float(dt.max() * 1e3), sim_s=float(t[-1] - t[0]),
                        missing_js=len(miss["js"]), missing_cs=len(miss["cs"]), missing_gt=len(miss["gt"]),
                        missing_js_and_cs=len(miss["js"] & miss["cs"]), n_steps=len(full),
                        rt_factor=float(D["meta"]["sim_time_s"] / D["meta"]["wall_time_s"]))
    n_all = sum(v["n_steps"] for v in rates.values()); n_js = sum(v["n_steps"] - v["missing_js"] for v in rates.values())
    miss = sum(v["missing_js"] for v in rates.values())
    out["V4"] = dict(per_group=rates, mean_rate_hz=float(1000.0 * n_js / n_all), PASS=bool(1000.0 * n_js / n_all >= 990.0),
                     upper_bound_missed_updates_pct=float(100 * miss / n_all),
                     note="every controller update publishes one joint_states sample stamped with the simulation time "
                          "(1 ms steps); a missing 1 ms stamp is either a missed update or a dropped message, so the "
                          "share of missing stamps is an upper bound of missed controller updates.")
    return out


# ------------------------------------------------------------------ T1 steps
def t1(D):
    T = Tr(D); res = []
    for s in D["segments"]:
        j = s["joint"]; k = K[j]; t0 = s["t_accept"]; m = T.win(t0, t0 + M_STEP)
        t = T.t[m] - t0; y = T.q[m, k]; y0 = float(s["q0"][k]); y1 = float(s["q1"][k]); dq = y1 - y0
        sn = (y - y0) / dq
        def first(th):
            i = np.where(sn >= th)[0]; return float(t[i[0]]) if len(i) else math.nan
        rise = first(0.9) - first(0.1)
        out_band = np.where(np.abs(sn - 1) > 0.02)[0]
        settle = float(t[out_band[-1] + 1]) if len(out_band) and out_band[-1] + 1 < len(t) else (0.0 if not len(out_band) else math.nan)
        tol = M.GOAL_TOL[j]; out_tol = np.where(np.abs(y - y1) > tol)[0]
        t_tol = float(t[out_tol[-1] + 1]) if len(out_tol) and out_tol[-1] + 1 < len(t) else (0.0 if not len(out_tol) else math.nan)
        ss = float(np.mean(y[t >= M_STEP - 0.5] - y1))
        others = {o: float(np.abs(T.q[m, K[o]] - T.q[m, K[o]][0]).max() * SCALE[o]) for o in ARM if o != j}
        ml = motor_load(T, t0, t0 + M_STEP)[j]
        res.append(dict(joint=j, size=s["size"], direction=s["direction"], step=dq, step_disp=dq * SCALE[j], unit=UNIT[j],
                        rise_s=rise, overshoot_pct=float(max(0.0, (sn.max() - 1) * 100)), settle_2pct_s=settle,
                        t_in_goal_tol_s=t_tol, ss_err=ss, ss_err_disp=ss * SCALE[j], goal_tol=tol, code=s["code"],
                        peak_effort_over_limit=ml["peak_effort"] / EFF[j], sat_time_s=ml["sat_time_s"], cmd_over_limit=ml["cmd_over_limit"],
                        coupling_max=others,
                        PASS=bool(abs(ss) <= tol and s["code"] == 0)))
    return res


M_STEP = 4.0


# ------------------------------------------------------------------ T2 smooth tracking (A2)
def t2(D):
    T = Tr(D); res = {}
    for s in D["segments"]:
        ta, te, tend = s["t_accept"], s["t_traj_end"], s["t_end"]; qa, qb = np.array(s["qa"]), np.array(s["qb"])
        tr = s["traj"]; tc = np.array([0.0] + tr["T"]); Qc = np.vstack([qa, tr["Q"]]); Qd = np.vstack([np.zeros(4), tr["V"]])
        Qdd = np.vstack([np.zeros(4), tr["A"]])
        mw = T.win(ta, te); ref = T.ref_at(T.t[mw]); ml = motor_load(T, ta, te, tr, ta); r = {}
        for j in ARM:
            k = K[j]; moving = abs(qb[k] - qa[k]) > 1e-9
            err = T.q[mw, k] - ref[:, k]
            tm = np.array([A.inverse_dynamics(Qc[i], Qd[i], Qdd[i], (0, 0, -A.g))[k] for i in range(len(tc))]) + S.DAMP[j] * Qd[:, k]
            tm_peak = float(np.abs(tm).max()); ts_peak = float(np.abs(T.tau_f[mw, k]).max())
            # Gazebo A2 definition (run_stage_a.run_a2): error vs the LINEAR interpolation of the 20 ms command points
            e_cmd = T.q[mw, k] - np.interp(T.t[mw] - ta, tc, Qc[:, k], right=qb[k])
            d = dict(moving=moving, err_peak=float(np.abs(err).max()), err_rms=float(np.sqrt(np.mean(err ** 2))),
                     err_peak_cmd=float(np.abs(e_cmd).max()),
                     err_final=float(abs(np.mean(T.q[T.win(tend - 0.5, tend), k] - qb[k]))), goal_tol=M.GOAL_TOL[j],
                     tau_sim_peak=ts_peak, tau_model_peak=tm_peak,
                     model_ok=bool(abs(ts_peak - tm_peak) <= max(0.10 * tm_peak, 0.02 * EFF[j])), **ml[j])
            if moving:
                dq = qb[k] - qa[k]; post = T.win(te, tend); over = (T.q[post, k] - qb[k]) * np.sign(dq)
                d["overshoot"] = float(max(0.0, over.max())) if post.any() else 0.0
                band = 0.02 * abs(dq); mm = T.win(ta, tend); outside = np.where(np.abs(T.q[mm, k] - qb[k]) > band)[0]
                d["settle_2pct_after_end"] = float(max(0.0, T.t[mm][outside[-1]] - te)) if len(outside) else 0.0
                d["final_ok"] = bool(d["err_final"] <= M.GOAL_TOL[j])
            d["PASS"] = bool(d["ok"] and d.get("final_ok", True))
            r[j] = d
        res[s["name"]] = dict(profile=s["profile"], duration=float(tr["T"][-1]), code=s["code"], joints=r,
                              PASS=bool(all(v["PASS"] for v in r.values())))
    return res


# ------------------------------------------------------------------ T3 static (A1 level)
def t3(D):
    T = Tr(D); res = []
    for s in D["segments"]:
        m = T.win(s["t0"], s["t1"]); q = T.q[m].mean(axis=0); tau = T.tau[m].mean(axis=0)
        _, Rb = T.base(0.5 * (s["t0"] + s["t1"])); gb = Rb.T @ np.array([0, 0, -A.g])
        tm = A.inverse_dynamics(q, np.zeros(4), np.zeros(4), tuple(gb))
        rows = {j: dict(sim=float(tau[K[j]]), model=float(tm[K[j]]), tol=float(S.tol(tm[K[j]], j)),
                        ok=bool(abs(tau[K[j]] - tm[K[j]]) <= S.tol(tm[K[j]], j))) for j in ARM}
        res.append(dict(q=q.tolist(), q_cmd=s["q_cmd"], joints=rows, servo_hold_pct=float(100 * abs(tau[3]) / MOT["wrist_pitch_joint"]["torque"]),
                        PASS=bool(all(r["ok"] for r in rows.values()))))
    return res


# ------------------------------------------------------------------ T4 tool to a point (A3)
def t4(D):
    T = Tr(D); res = []
    for s in D["segments"]:
        tg = s["target"]; q = T.q_mean(s["t_meas"] - 0.1, s["t_meas"]); p, R = IK.fk(q)
        pitch = math.atan2(-R[2, 2], math.hypot(R[0, 2], R[1, 2]))
        e = float(np.linalg.norm(p - np.array(tg["xyz"]))); ep = math.degrees(abs(pitch - tg["pitch"]))
        jerr = q - np.array(s["q_goal"])
        pb0, Rb0 = T.base(s["t_send"]); pb1, Rb1 = T.base(s["t_meas"])
        ew = float(np.linalg.norm((pb1 + Rb1 @ p) - (pb0 + Rb0 @ np.array(tg["xyz"]))))
        ml = motor_load(T, s["t_accept"], s["t_traj_end"])
        res.append(dict(i=s["i"], target=tg, err_mm=1e3 * e, pitch_err_deg=ep, err_world_mm=1e3 * ew,
                        base_disp_mm=1e3 * float(np.linalg.norm(pb1 - pb0)), code=s["code"],
                        joint_err=jerr.tolist(), joints_in_goal_tol=bool(all(abs(jerr[K[j]]) <= M.GOAL_TOL[j] for j in ARM)),
                        PASS=bool(e <= 0.002 and ep <= 1.0)))
    return res


# ------------------------------------------------------------------ T5 task set
def tcp_path_err(T, t0, t1):
    m = T.win(t0, t1); t = T.t[m]; ref = T.ref_at(t)
    e = np.array([np.linalg.norm(IK.fk(a)[0] - IK.fk(b)[0]) for a, b in zip(ref[::5], T.q[m][::5])])   # every 5 ms
    return float(e.max()) * 1e3, float(np.sqrt(np.mean(e ** 2))) * 1e3


def t5(D):
    T = Tr(D); res = []
    for s in D["segments"]:
        tg = s["target"]; mv, ap = s["move"], s["approach"]; cut = np.array(tg["cut"]); pre = np.array(tg["pre"])
        tf = ap["t_end"]; q = T.q_mean(tf - 0.1, tf); p_bf, a = C.tcp_bf(q)
        pitch = math.atan2(-a[2], math.hypot(a[0], a[1]))
        e = float(np.linalg.norm(p_bf - cut)); ep = math.degrees(abs(pitch - tg["pitch"]))
        q_goal = np.array(s["approach_traj"]["Q"][-1]); jerr = q - q_goal
        # line deviation over the approach (as tools/singularity/gazebo_m1_target.py: send -> result + 1 s)
        w = T.win(ap["t_accept"], ap["t_result"] + 1.0); u = (cut - pre) / np.linalg.norm(cut - pre)
        P = np.array([C.tcp_bf(x)[0] for x in T.q[w][::2]]); dv = np.linalg.norm((P - pre) - np.outer((P - pre) @ u, u), axis=1)
        pe_m = tcp_path_err(T, mv["t_accept"], mv["t_traj_end"]); pe_a = tcp_path_err(T, ap["t_accept"], ap["t_traj_end"])
        l1 = motor_load(T, mv["t_accept"], mv["t_traj_end"], s["move_traj"], mv["t_accept"])
        l2 = motor_load(T, ap["t_accept"], ap["t_traj_end"], s["approach_traj"], ap["t_accept"])
        pb0, Rb0 = T.base(mv["t_send"]); pb1, Rb1 = T.base(tf)
        cut_bl = cut - C.BF_BL; p_bl = p_bf - C.BF_BL
        ew = float(np.linalg.norm((pb1 + Rb1 @ p_bl) - (pb0 + Rb0 @ cut_bl)))
        gw = T.gt[(T.gt[:, 0] >= mv["t_send"]) & (T.gt[:, 0] <= tf)]
        bmax = float(np.linalg.norm(gw[:, 1:4] - gw[0, 1:4], axis=1).max()) if len(gw) else math.nan
        ld = static_load_pct("elbow_joint", T.tau[w, K["elbow_joint"]])
        load = max(v["pct"] for v in {**{f"m{k}": v for k, v in l1.items()}, **{f"a{k}": v for k, v in l2.items()}}.values())
        motors_ok = all(v["ok"] for v in l1.values()) and all(v["ok"] for v in l2.values())
        jt_ok = all(abs(jerr[K[j]]) <= M.GOAL_TOL[j] for j in ARM)
        R4 = e <= 0.002 and ep <= 1.0
        res.append(dict(label=s["kind"], method=s["method"], i=s["i"], code_move=mv["code"], code_approach=ap["code"],
                        tcp_err_mm=1e3 * e, pitch_err_deg=ep, joint_err=jerr.tolist(), joints_in_goal_tol=bool(jt_ok),
                        joint_err_over_tol={j: float(abs(jerr[K[j]]) / M.GOAL_TOL[j]) for j in ARM},
                        line_dev_max_mm=1e3 * float(dv.max()), line_dev_rms_mm=1e3 * float(np.sqrt(np.mean(dv ** 2))),
                        R3=bool(dv.max() <= 1e-3), path_err_move_max_mm=pe_m[0], path_err_move_rms_mm=pe_m[1],
                        path_err_approach_max_mm=pe_a[0], path_err_approach_rms_mm=pe_a[1],
                        max_load_pct=load, motors_ok=bool(motors_ok), loads=dict(move=l1, approach=l2),
                        elbow_static_load_max_pct=float(ld.max()),
                        tcp_err_world_mm=1e3 * ew, base_disp_final_mm=1e3 * float(np.linalg.norm(pb1 - pb0)), base_disp_max_mm=1e3 * bmax,
                        base_yaw_change_deg=math.degrees(math.atan2(Rb1[1, 0], Rb1[0, 0]) - math.atan2(Rb0[1, 0], Rb0[0, 0])),
                        duration=float(s["move_traj"]["T"][-1] + s["approach_traj"]["T"][-1]),
                        R4=bool(R4), R4_world=bool(ew <= 0.002 and ep <= 1.0),
                        PASS=bool(mv["code"] == 0 and ap["code"] == 0 and R4 and jt_ok and motors_ok)))
    return res


# ------------------------------------------------------------------ T6 sequential transit
def t6(D):
    T = Tr(D); res = []
    for s in D["segments"]:
        if s["kind"] != "s2": res.append(dict(i=s["i"], bridged=True)); continue
        q = T.q_mean(s["t_end"] - 0.1, s["t_end"]); qg = np.array(s["q_goal"]); jerr = q - qg
        e = float(np.linalg.norm(IK.fk(q)[0] - IK.fk(qg)[0]))
        ml = motor_load(T, s["t_accept"], s["t_traj_end"], s["traj"], s["t_accept"])
        pe = tcp_path_err(T, s["t_accept"], s["t_traj_end"])
        mw = T.win(s["t_accept"], s["t_traj_end"]); ref = T.ref_at(T.t[mw])
        jt_ok = all(abs(jerr[K[j]]) <= M.GOAL_TOL[j] for j in ARM); mok = all(v["ok"] for v in ml.values())
        res.append(dict(i=s["i"], bridged=False, code=s["code"], duration=float(s["traj"]["T"][-1]), tcp_err_mm=1e3 * e,
                        joint_err=jerr.tolist(), joints_in_goal_tol=bool(jt_ok),
                        track_err_peak={j: float(np.abs(T.q[mw, K[j]] - ref[:, K[j]]).max() * SCALE[j]) for j in ARM},
                        path_err_max_mm=pe[0], path_err_rms_mm=pe[1], max_load_pct=max(v["pct"] for v in ml.values()),
                        motors_ok=bool(mok), loads=ml, PASS=bool(s["code"] == 0 and jt_ok and mok)))
    return res


# ------------------------------------------------------------------ T7 torque summary
def t7(R):
    rows = {}
    def acc(test, j, d):
        r = rows.setdefault(test, {}).setdefault(j, dict(pct=0.0, pct_rated=0.0, sat_time_s=0.0, cmd_over_limit=0.0, rpm_cmd=0.0))
        r["pct"] = max(r["pct"], d["pct"]); r["pct_rated"] = max(r["pct_rated"], d["pct_rated"]); r["sat_time_s"] += d["sat_time_s"]
        r["cmd_over_limit"] = max(r["cmd_over_limit"], d["cmd_over_limit"]); r["rpm_cmd"] = max(r["rpm_cmd"], d["rpm_cmd"])
    for name, mv in R.get("T2", {}).items():
        for j in ARM: acc("T2 tracking (A2)", j, mv["joints"][j])
    for x in R.get("T5", []):
        if x["label"] != "T5": continue
        for seg in ("move", "approach"):
            for j in ARM: acc(f"T5 {x['method']}", j, x["loads"][seg][j])
    for x in R.get("T6", []):
        if not x.get("bridged"):
            for j in ARM: acc("T6 transit (S2)", j, x["loads"][j])
    steps = {}
    for x in R.get("T1", []):
        r = steps.setdefault(x["joint"], dict(peak_effort_over_limit=0.0, sat_time_s=0.0, cmd_over_limit=0.0))
        r["peak_effort_over_limit"] = max(r["peak_effort_over_limit"], x["peak_effort_over_limit"]); r["sat_time_s"] += x["sat_time_s"]
        r["cmd_over_limit"] = max(r["cmd_over_limit"], x["cmd_over_limit"])
    design_sat = sum(r["sat_time_s"] for t in rows.values() for r in t.values())
    return dict(design=rows, steps=steps, design_sat_time_s=design_sat, PASS=bool(design_sat == 0.0))


# ------------------------------------------------------------------ T8 Gazebo comparison
def t8(R):
    G = os.path.join(M.WS, "sim_results"); out = {}
    sa = json.load(open(os.path.join(G, "stage_a", "stage_a.json")))
    out["A1"] = [dict(case=k, joint=j, gazebo_sim=ga["joints"][j]["sim"], gazebo_model=ga["joints"][j]["model"],
                      mujoco_sim=mj["joints"][j]["sim"], mujoco_model=mj["joints"][j]["model"],
                      gazebo_ok=ga["joints"][j]["ok"], mujoco_ok=mj["joints"][j]["ok"])
                 for k, (ga, mj) in enumerate(zip([x for x in sa["A1"] if x["case"] == "level"], R.get("T3", []))) for j in ARM]
    out["A2"] = []
    for mv, g in sa["A2"].items():
        if mv not in R.get("T2", {}): continue
        for j in ARM:
            gj, mj = g[j], R["T2"][mv]["joints"][j]
            if not gj["moving"]: continue
            pct_g = gj.get("pct_hold", gj.get("pct_stall_peak"))
            out["A2"].append(dict(move=mv, joint=j, unit=UNIT[j],
                                  gazebo_err_peak=gj["err_peak"] * SCALE[j], mujoco_err_peak=mj["err_peak_cmd"] * SCALE[j],
                                  mujoco_err_peak_jtc_ref=mj["err_peak"] * SCALE[j],
                                  gazebo_err_final=gj["err_final"] * SCALE[j], mujoco_err_final=mj["err_final"] * SCALE[j],
                                  gazebo_overshoot=gj["overshoot"] * SCALE[j], mujoco_overshoot=mj["overshoot"] * SCALE[j],
                                  gazebo_tau_peak=gj["tau_sim_peak"], mujoco_tau_peak=mj["tau_sim_peak"], model_tau_peak=mj["tau_model_peak"],
                                  gazebo_pct=pct_g, mujoco_pct=mj["pct"], gazebo_model_ok=gj["model_ok"], mujoco_model_ok=mj["model_ok"]))
    out["A3"] = [dict(i=g["i"], gazebo_err_mm=g["err_mm"], mujoco_err_mm=m["err_mm"], gazebo_pitch_deg=g["pitch_err_deg"],
                      mujoco_pitch_deg=m["pitch_err_deg"], gazebo_ok=g["ok"], mujoco_ok=m["PASS"])
                 for g, m in zip(sa["A3"], R.get("T4", []))]
    ex = json.load(open(os.path.join(G, "comparison", "exec.json"))); out["S3"] = []
    for g in ex:
        if g.get("skipped") or g["method"] not in ("M2b.2", "M3d-cal"): continue
        m = next((x for x in R.get("T5", []) if x["label"] == "T5" and x["method"] == g["method"] and x["i"] == g["i"]), None)
        if m is None: continue
        out["S3"].append(dict(method=g["method"], i=g["i"], gazebo_tcp_err_mm=g["tcp_err_mm"], mujoco_tcp_err_mm=m["tcp_err_mm"],
                              gazebo_pitch_err_deg=g["pitch_err_deg"], mujoco_pitch_err_deg=m["pitch_err_deg"],
                              # exec_compare.py merged {**move, **approach} by joint name, so its max_load_pct kept only
                              # the approach loads; the max over BOTH segments is recomputed from its saved per-joint loads
                              gazebo_max_load_pct=max(v["pct"] for sg in g["loads"].values() for v in sg.values()),
                              gazebo_max_load_pct_as_reported=g["max_load_pct"], mujoco_max_load_pct=m["max_load_pct"],
                              gazebo_loads=g["loads"],
                              gazebo_R4=g["R4"], mujoco_R4=m["R4"], gazebo_motors_ok=g["motors_ok"], mujoco_motors_ok=m["motors_ok"]))
    out["S3_gazebo_load_underreported"] = sum(1 for x in out["S3"] if x["gazebo_max_load_pct"] > x["gazebo_max_load_pct_as_reported"] + 1e-9)
    out["S3_load_diff_pct_points"] = [min(x["mujoco_max_load_pct"] - x["gazebo_max_load_pct"] for x in out["S3"]),
                                      max(x["mujoco_max_load_pct"] - x["gazebo_max_load_pct"] for x in out["S3"])] if out["S3"] else None
    sg = json.load(open(os.path.join(G, "singularity", "gazebo_M3d-cal_targets.json"))); out["line"] = []
    for k, g in sg.items():
        m = next((x for x in R.get("T5", []) if x["label"] == "T5" and x["method"] == "M3d-cal" and x["i"] == int(k)), None)
        if m is None: continue
        out["line"].append(dict(i=int(k), gazebo_line_dev_max_mm=g["line_dev_max_mm"], mujoco_line_dev_max_mm=m["line_dev_max_mm"],
                                gazebo_end_err_mm=g["end_err_mm"], mujoco_end_err_mm=m["tcp_err_mm"],
                                gazebo_elbow_load_pct=g["elbow_load_max_pct"], mujoco_elbow_load_pct=m["elbow_static_load_max_pct"]))
    out["line"].sort(key=lambda x: x["i"])
    return out


def main():
    names = ["a1", "steps", "a2", "a3", "s2", "task_M2b.2", "task_M3d-cal"]
    groups = {g: D for g in names if (D := load(g)) is not None}
    R = dict(date=None, rules="sim_results/mujoco_arm/RULES.md", mujoco="4.0.1 (mujoco_ros2_control, Track A)",
             goal_tol=M.GOAL_TOL, cut_tolerances=M.CUT, effort_limits=EFF,
             groups={g: D["meta"] for g, D in groups.items()})
    R["date"] = max(D["meta"]["date"] for D in groups.values())
    R["V"] = v_checks(groups)
    if "steps" in groups: R["T1"] = t1(groups["steps"])
    if "a2" in groups: R["T2"] = t2(groups["a2"])
    if "a1" in groups: R["T3"] = t3(groups["a1"])
    if "a3" in groups: R["T4"] = t4(groups["a3"])
    T5 = []
    for g in ("task_M2b.2", "task_M3d-cal"):
        if g in groups: T5 += t5(groups[g])
    if T5: R["T5"] = T5
    v3 = {x["label"]: x["code_approach"] for x in T5 if x["label"].startswith("V3")}
    if v3: R["V"]["V3"] = dict(codes=v3, PASS=bool(v3.get("V3_real") == 0 and v3.get("V3_impossible") == -4))
    if "s2" in groups: R["T6"] = t6(groups["s2"])
    R["T7"] = t7(R); R["T8"] = t8(R)
    ld = os.path.join(RAW, "loop_damping.json")                 # tools/mujoco_arm/loop_damping.py (gain PROPOSAL basis)
    if os.path.exists(ld):
        L = json.load(open(ld))
        for x in R.get("T1", []):
            if x["size"] == "small" and x["direction"] == "out": L[x["joint"]]["overshoot_measured_small_step_pct"] = x["overshoot_pct"]
        R["loop_damping"] = L
    json.dump(R, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=M._js_default)
    print("wrote results.json")


if __name__ == "__main__":
    main()
