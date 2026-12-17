#!/usr/bin/env python3
"""Metrics of one arm run (RULES §4) from runs/<tag>/{rec.npz, segments.json, truth.bin}: reported (the Pi) vs truth (the simulator).

  analyze_arm.analyze_run(run_dir) -> dict   (T1..T7, P1..P5, P3a/P3b, R3, parked-base hunting, reported-vs-truth)

Conventions: all times are wall-clock; the firmware executes every setpoint LEAD (30 ms) after its stamp, so truth is compared with the
JTC reference delayed by LEAD [P]. Joint order: lift, shoulder, elbow, pitch. Units: m, rad (reports convert to mm / deg)."""
import json, math, os, sys
import numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE)
sys.path.insert(0, HERE)
import dcommon as D
for p in (os.path.join(TOOLS, "stage_b"), os.path.join(TOOLS, "stage_a"), TOOLS):
    if p not in sys.path: sys.path.insert(0, p)
import run_stage_a as S
import common as C0
import arm_model as A

ARM = D.ARM; K = {j: k for k, j in enumerate(ARM)}
LEAD = D.LEAD
MOT = yaml.safe_load(open(os.path.join(D.CFG, "motors.yaml")))
T_H = float(MOT["steering"]["torque"])                        # N m, holding torque of the 17HS8401 (every stepper)
STALL = {"wrist_pitch_joint": float(MOT["wrist_pitch_joint"]["torque"])}
CLAMP_LIM = np.array([0.04, 2.0, 2.0, 3.0]) * 0  # placeholder replaced below
ALLOWED_ACC = 1.10 * np.array([0.10, 2.0, 2.0, 3.0])          # firmware clamp = 1.10 x the sized envelope (lift m/s^2, rad/s^2)
SCALE = {j: (1e3 if j == "lift_joint" else 180 / math.pi) for j in ARM}
UNIT = {j: ("mm" if j == "lift_joint" else "deg") for j in ARM}
STEPPERS = ("lift", "shoulder", "elbow")
GOAL = None; CUT = None


def cfg():
    global GOAL, CUT
    if GOAL is None:
        c = yaml.safe_load(open(os.path.join(D.CFG, "controllers.yaml")))["arm_controller"]["ros__parameters"]["constraints"]
        GOAL = {j: float(c[j]["goal"]) for j in ARM}; CUT = yaml.safe_load(open(os.path.join(D.CFG, "cut_tolerances.yaml")))["approach"]
    return GOAL, CUT


class Run:
    def __init__(self, d):
        cfg()
        self.d = d; z = np.load(os.path.join(d, "rec.npz")); J = json.load(open(os.path.join(d, "segments.json"))); self.meta, self.seg = J["meta"], J["segments"]
        names = json.loads(str(z["js_names"])); nj = len(names); js = z["js"]; i = [names.index(j) for j in ARM]
        self.tj = js[:, 0]; self.rep = js[:, [1 + k for k in i]]; self.repv = js[:, [1 + nj + k for k in i]]
        cs = z["cs"]; self.tc = cs[:, 0]; self.ref = cs[:, 1:5]; self.refv = cs[:, 5:9]
        self.gt = z["gt"]; self.diag = z["diag"]; self.dyn = z["dyn"]
        self.T = D.Truth(d, self.diag, z["clock_ref"]); T = self.T; self.t = T.t
        self.tq = np.column_stack([T["q_lift"], T["q_shoulder"], T["q_elbow"], T["q_pitch"]])
        self.status = T["status"].astype(int)
        ix = {k: i + 1 for i, k in enumerate(json.loads(str(z["esp_names"])))}; self.off_t = self.dyn[:, 0]
        self.off_est = self.dyn[:, ix.get("esp32_arm/clock_offset_us", ix["clock_offset_us"])] * 1e-6         # the arm board executes the arm (A10)
        # the Pi stamps setpoints with its own clock-offset estimate: the real execution delay is LEAD + (estimate - true offset), 25-30 ms in these runs
        self.valid = D.validity(d)

    def delay(self, t):
        """effective delay [s] between the JTC reference at Pi time t and the firmware executing it: LEAD + (Pi offset estimate - true offset)"""
        return LEAD + (np.interp(t, self.off_t, self.off_est) - D.ESP_OFFSET_S)

    # ---- time helpers
    def win(self, t0, t1): return self.T.win(t0, t1)

    def qmean(self, t0, t1, rep=False):
        if rep:
            m = (self.tj >= t0) & (self.tj <= t1); return self.rep[m].mean(axis=0)
        return self.tq[self.win(t0, t1)].mean(axis=0)

    def ref_at(self, t): return np.column_stack([np.interp(t, self.tc, self.ref[:, k]) for k in range(4)])

    def base_pose(self, t):
        i = int(np.clip(np.searchsorted(self.gt[:, 0], t), 0, len(self.gt) - 1)); g = self.gt[i]; x, y, z, w = g[4:8]
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        return g[1:4], R

    # ---- firmware counters in a window
    def counters(self, t0, t1):
        sl = self.win(t0, t1); T = self.T
        slips = [float(np.abs(np.diff(T[f"slip_{a}"][sl])).sum()) for a in ("lift", "shoulder", "elbow", "nut")] if sl.stop - sl.start > 1 else [0.0] * 4
        d = lambda k: float(T[k][sl][-1] - T[k][sl][0]) if sl.stop - sl.start > 1 else 0.0
        return dict(clamp=D.wrapped_total(T["clamp_count"][sl]), resync=d("resync_count"), slips=slips, slips_total=float(sum(slips)),
                    fault=bool(np.any(T["fault"][sl] != 0)), watchdog=bool(np.any((self.status[sl] & 4) != 0)))

    # ---- motor load in a window (truth): % of T_po(w) and of T_h, saturation, speed rule, servo
    def loads(self, t0, t1, vcmd=None):
        """vcmd: the commanded joint velocities (N x 4, the trajectory's V): the rpm rule is evaluated on the command as in the record; the truth-derived rpm is reported too"""
        sl = self.win(t0, t1); T = self.T; out = {}
        for a, j in zip(STEPPERS, ARM):
            tau, tpo = np.abs(T[f"tau_el_{a}"][sl]), T[f"T_po_{a}"][sl]; r = tau / np.maximum(tpo, 1e-9)
            q = self.tq[sl, K[j]]; qd = (q[20:] - q[:-20]) / 0.02 if len(q) > 40 else np.zeros(2)
            rpm_truth = float(S.motor_rpm(j, qd).max()); rpm = float(S.motor_rpm(j, np.asarray(vcmd)[:, K[j]]).max()) if vcmd is not None else rpm_truth
            out[j] = dict(pct_Tpo=100 * float(r.max()), pct_Th=100 * float(tau.max() / T_H), tau_p99_pct_Th=100 * float(np.percentile(tau, 99) / T_H), sat_time_s=float(np.sum(r >= 0.999) * 1e-3), rpm=rpm, rpm_truth=rpm_truth,
                          ok=bool(r.max() <= 0.5 and rpm <= 300.0 + 1e-6))
        tp = np.abs(T["servo_T_pitch"][sl]); pk = float(tp.max()) if len(tp) else 0.0
        out["wrist_pitch_joint"] = dict(pct_stall=100 * pk / STALL["wrist_pitch_joint"], ok=bool(pk <= 0.8 * STALL["wrist_pitch_joint"]))
        return out

    def demanded_acc(self, t0, t1):
        """peak |a| of the commanded stream (JTC reference velocities, numerical derivative over 3 samples) / allowed (1.10 x envelope)"""
        m = (self.tc >= t0) & (self.tc <= t1)
        if m.sum() < 5: return [math.nan] * 4
        t, v = self.tc[m], self.refv[m]; a = (v[4:] - v[:-4]) / (t[4:] - t[:-4])[:, None]
        return [float(np.nanmax(np.abs(a[:, k])) / ALLOWED_ACC[k]) for k in range(4)]

    def tcp_err(self, q, tg_cut, tg_pitch):
        p, a = C0.tcp_bf(q); pitch = math.atan2(-a[2], math.hypot(a[0], a[1]))
        return float(np.linalg.norm(p - np.asarray(tg_cut))), math.degrees(abs(pitch - tg_pitch)), p, pitch

    def tcp_path(self, t0, t1, ref_shift=LEAD):
        """TCP error [mm] max / rms between truth and the delayed reference over [t0, t1] (every 5 ms)"""
        sl = self.win(t0, t1); idx = np.arange(sl.start, sl.stop, 5)
        if len(idx) < 2: return math.nan, math.nan
        ref = self.ref_at(self.t[idx] - self.delay(self.t[idx]))
        e = np.array([np.linalg.norm(S.IK.fk(a)[0] - S.IK.fk(b)[0]) for a, b in zip(ref, self.tq[idx])]); return 1e3 * float(e.max()), 1e3 * float(np.sqrt(np.mean(e ** 2)))

    def joint_track(self, t0, t1):
        sl = self.win(t0, t1); idx = np.arange(sl.start, sl.stop); ref = self.ref_at(self.t[idx] - self.delay(self.t[idx]))
        return np.abs(self.tq[idx] - ref)

    def parked(self):
        """parked-base hunting over the whole run (RULES A3 / R2): drive duty RMS, wheel-count and duty reversals per second, max base displacement (truth)"""
        T = self.T; dur = T.t[-1] - T.t[0]; dg = self.diag; has = dg.shape[1] > 1 + 29
        d = dict(duty_rms=float(np.sqrt(np.mean(T["duty"] ** 2))), duration_s=float(dur))
        if has:
            d.update(wheel_count_reversals_per_s=float(dg[-1, 1 + 27] / dur), duty_reversals_per_s=float(dg[-1, 1 + 26] / dur), base_disp_max_mm=1e3 * float(dg[-1, 1 + 29]))
        bx, by = T["bx"], T["by"]; d["base_disp_max_mm_log"] = 1e3 * float(np.hypot(bx - bx[0], by - by[0]).max())
        return d


# ------------------------------------------------------------------ groups
def t5(r):
    GOAL, CUT = cfg(); res = []
    for s in r.seg:
        if not (s["kind"].startswith("T5") or s["kind"].startswith("V5")): continue
        tg = s["target"]; mv, ap = s["move"], s["approach"]; cut = np.array(tg["cut"]); pre = np.array(tg["pre"]); tf = ap["t_end"]
        qt, qr = r.qmean(tf - 0.1, tf), r.qmean(tf - 0.1, tf, rep=True); qg = np.array(s["approach_traj"]["Q"][-1])
        e, ep, p_t, pitch_t = r.tcp_err(qt, cut, tg["pitch"]); er, epr, p_r, _ = r.tcp_err(qr, cut, tg["pitch"])
        jerr = qt - qg; jerr_r = qr - qg; jt_ok = bool(all(abs(jerr[K[j]]) <= GOAL[j] for j in ARM))
        # line deviation over the approach (truth)
        sl = r.win(ap["t_accept"], ap["t_result"] + 1.0); u = (cut - pre) / np.linalg.norm(cut - pre)
        P = np.array([C0.tcp_bf(x)[0] for x in r.tq[sl][::10]]); dv = np.linalg.norm((P - pre) - np.outer((P - pre) @ u, u), axis=1) if len(P) else np.zeros(1)
        # P4: truth vs the delayed reference during the approach, per joint against its path tolerance
        tr = r.joint_track(ap["t_accept"] + LEAD, ap["t_traj_end"] + LEAD); ptol = np.array([s["approach_path_tol"][j] for j in ARM])
        p4_ratio = (tr.max(axis=0) / ptol).tolist() if len(tr) else [math.nan] * 4
        # firmware counters over the whole target (home move excluded)
        c = r.counters(mv["t_send"], tf); acc = r.demanded_acc(mv["t_send"], tf)
        l1 = r.loads(mv["t_accept"], mv["t_traj_end"] + LEAD, s["move_traj"]["V"]); l2 = r.loads(ap["t_accept"], ap["t_traj_end"] + LEAD, s["approach_traj"]["V"])
        motors_ok = all(v["ok"] for v in l1.values()) and all(v["ok"] for v in l2.values())
        pe_m, pe_a = r.tcp_path(mv["t_accept"], mv["t_traj_end"] + LEAD), r.tcp_path(ap["t_accept"], ap["t_traj_end"] + LEAD)
        pb0, Rb0 = r.base_pose(mv["t_send"]); pb1, Rb1 = r.base_pose(tf); bl = C0.BF_BL
        ew = float(np.linalg.norm((pb1 + Rb1 @ (p_t - bl)) - (pb0 + Rb0 @ (cut - bl))))
        P1 = bool(mv["code"] == 0 and ap["code"] == 0); P2 = bool(e <= 0.002 and ep <= 1.0 and jt_ok)
        P3a = bool(c["resync"] == 0 and c["slips_total"] == 0 and not c["fault"] and not c["watchdog"]); P3b_clamp = c["clamp"]
        P4 = bool(all(x <= 1.0 for x in p4_ratio)); P5 = bool(motors_ok)
        res.append(dict(label=s["kind"], method=s["method"], i=s["i"], code_move=mv["code"], code_approach=ap["code"],
                        tcp_err_mm=1e3 * e, pitch_err_deg=ep, tcp_err_reported_mm=1e3 * er, pitch_err_reported_deg=epr,
                        joint_err=jerr.tolist(), joint_err_reported=jerr_r.tolist(), rep_minus_truth=(qr - qt).tolist(),
                        wrist_truth_minus_cmd_deg=math.degrees(jerr[3]), wrist_reported_minus_truth_deg=math.degrees(jerr_r[3] - jerr[3]),
                        joints_in_goal_tol=jt_ok, joint_err_over_tol={j: float(abs(jerr[K[j]]) / GOAL[j]) for j in ARM},
                        line_dev_max_mm=1e3 * float(dv.max()), R3=bool(dv.max() <= 1e-3), p4_ratio=p4_ratio,
                        path_err_move_max_mm=pe_m[0], path_err_approach_max_mm=pe_a[0], approach_tcp_track_rms_mm=pe_a[1],
                        clamp_count=c["clamp"], resync=c["resync"], slips=c["slips"], fault=c["fault"], watchdog=c["watchdog"],
                        peak_acc_ratio=acc, peak_acc_ratio_max=float(np.nanmax(acc)), loads=dict(move=l1, approach=l2),
                        max_pct_Tpo=max(v.get("pct_Tpo", 0) for sg in (l1, l2) for v in sg.values()), max_rpm=max(v.get("rpm", 0) for sg in (l1, l2) for v in sg.values()),
                        servo_pct_stall=max(l1["wrist_pitch_joint"]["pct_stall"], l2["wrist_pitch_joint"]["pct_stall"]),
                        tcp_err_world_mm=1e3 * ew, base_disp_final_mm=1e3 * float(np.linalg.norm(pb1 - pb0)),
                        P1=P1, P2=P2, P3a=P3a, P3b_clamp_count=P3b_clamp, P4=P4, P5=P5, R4=bool(e <= 0.002 and ep <= 1.0),
                        PASS_with_P3b=bool(P1 and P2 and P3a and P4 and P5 and P3b_clamp == 0), PASS_without_P3b=bool(P1 and P2 and P3a and P4 and P5),
                        t_start=mv["t_send"], t_end=tf))
    return res


def t1(r):
    GOAL, _ = cfg(); res = []
    for s in r.seg:
        if s["kind"] != "step": continue
        j = s["joint"]; k = K[j]; t0 = s["t_accept"]; sl = r.win(t0, t0 + 4.0); t = r.t[sl] - t0; y = r.tq[sl, k]
        y0, y1 = float(s["q0"][k]), float(s["q1"][k]); dq = y1 - y0; sn = (y - y0) / dq
        first = lambda th: (float(t[np.argmax(sn >= th)]) if np.any(sn >= th) else math.nan)
        out = np.where(np.abs(y - y1) > GOAL[j])[0]; t_tol = float(t[out[-1] + 1]) if len(out) and out[-1] + 1 < len(t) else (0.0 if not len(out) else math.nan)
        c = r.counters(t0, t0 + 4.0)
        res.append(dict(joint=j, size=s["size"], direction=s["direction"], step_disp=dq * SCALE[j], unit=UNIT[j], rise_s=first(0.9) - first(0.1),
                        overshoot_pct=float(max(0.0, (sn.max() - 1) * 100)), t_in_goal_tol_s=t_tol, ss_err_disp=float(np.mean(y[t >= 3.5] - y1) * SCALE[j]), code=s["code"],
                        clamp_count=c["clamp"], slips=c["slips_total"], fault=c["fault"],
                        PASS=bool(c["slips_total"] == 0 and not c["fault"] and t_tol == t_tol and t_tol <= 4.0 and c["resync"] == 0)))
    return res


def t2(r):
    GOAL, _ = cfg(); res = {}
    for s in r.seg:
        if s["kind"] != "a2": continue
        ta, te, tend = s["t_accept"], s["t_traj_end"] + LEAD, s["t_end"]; qa, qb = np.array(s["qa"]), np.array(s["qb"]); tr = s["traj"]
        tc = np.array([0.0] + tr["T"]); Qc = np.vstack([qa, tr["Q"]]); Qd = np.vstack([np.zeros(4), tr["V"]]); Qdd = np.vstack([np.zeros(4), tr["A"]])
        sl = r.win(ta, te); idx = np.arange(sl.start, sl.stop); ref = r.ref_at(r.t[idx] - r.delay(r.t[idx])); ld = r.loads(ta, te, tr["V"]); c = r.counters(ta, tend); joints = {}
        for j in ARM:
            k = K[j]; moving = abs(qb[k] - qa[k]) > 1e-9; err = r.tq[idx, k] - ref[:, k]
            d = dict(moving=moving, err_peak=float(np.abs(err).max()), err_rms=float(np.sqrt(np.mean(err ** 2))), err_final=float(abs(np.mean(r.tq[r.win(tend - 0.5, tend), k] - qb[k]))),
                     goal_tol=GOAL[j], **ld[j])
            if j != "wrist_pitch_joint" and moving:
                tm = np.array([A.inverse_dynamics(Qc[i], Qd[i], Qdd[i], (0, 0, -A.g))[k] for i in range(len(tc))]) + S.DAMP[j] * Qd[:, k]
                model_peak = float(S.motor_side(j, tm, Qdd[:, k]).max()); a = {"lift_joint": "lift", "shoulder_joint": "shoulder", "elbow_joint": "elbow"}[j]
                sim_peak = float(np.abs(r.T[f"tau_el_{a}"][sl]).max()); d.update(tau_sim_peak=sim_peak, tau_sim_p99=float(np.percentile(np.abs(r.T[f"tau_el_{a}"][sl]), 99)), tau_model_peak=model_peak,
                                                                                     model_ok=bool(abs(sim_peak - model_peak) <= max(0.10 * model_peak, 0.02 * T_H)))
            if moving:
                dq = qb[k] - qa[k]; post = r.win(te, tend); over = (r.tq[post, k] - qb[k]) * np.sign(dq); d["overshoot"] = float(max(0.0, over.max())) if len(over) else 0.0
                band = 0.02 * abs(dq); mm = r.win(ta, tend); outs = np.where(np.abs(r.tq[mm, k] - qb[k]) > band)[0]
                d["settle_2pct_after_end_s"] = float(max(0.0, r.t[mm][outs[-1]] - te)) if len(outs) else 0.0; d["final_ok"] = bool(d["err_final"] <= GOAL[j])
            d["wrist_droop_deg"] = math.degrees(float(np.mean(r.tq[r.win(tend - 0.5, tend), 3] - qb[3]))) if j == "wrist_pitch_joint" else None
            d["PASS"] = bool(d.get("ok", True) and d.get("final_ok", True)); joints[j] = d
        res[s["name"]] = dict(profile=s["profile"], duration=float(tr["T"][-1]), code=s["code"], joints=joints, counters=c,
                              P3a=bool(c["resync"] == 0 and c["slips_total"] == 0 and not c["fault"] and not c["watchdog"]),
                              model_rule=bool(all(v.get("model_ok", True) for v in joints.values())),
                              PASS=bool(all(v["PASS"] for v in joints.values()) and c["resync"] == 0 and c["slips_total"] == 0 and not c["fault"] and not c["watchdog"]))
    return res


def t3(r):
    GOAL, _ = cfg(); res = []
    for s in r.seg:
        if s["kind"] != "a1": continue
        t0, t1 = s["t0"], s["t1"]; qc = np.array(s["q_cmd"]); qm = r.qmean(t0, t1); qrep = r.qmean(t0, t1, rep=True)
        a, b = r.qmean(t0, t0 + 0.3), r.qmean(t1 - 0.3, t1); drift = 1e3 * float(np.linalg.norm(S.IK.fk(b)[0] - S.IK.fk(a)[0])) / (t1 - t0 - 0.3)   # mm/s, centre of the first/last 0.3 s
        sl = r.win(t0, t1); gb = np.array([0, 0, -A.g]); tm = A.inverse_dynamics(qm, np.zeros(4), np.zeros(4), tuple(gb)); rows = {}
        for a_, j in zip(STEPPERS, ARM):
            k = K[j]; sim = float(np.mean(np.abs(r.T[f"tau_el_{a_}"][sl]))); model = float(S.motor_side(j, tm[k], 0.0)); tol = max(0.05 * model, 0.01 * T_H)
            ce = 0.0
            if j == "lift_joint":      # the model divides by eta (conservative); at standstill the sim's smoothed Coulomb friction is zero: F/K = model x eta
                ce = model * float(MOT["lift_joint"]["efficiency"])
            rows[j] = dict(sim=sim, model=model, model_times_eta_expectation=ce, tol=tol, ok=bool(abs(sim - model) <= tol), err_deg=float((qm[k] - qc[k]) * SCALE[j]), err_ok=bool(abs(qm[k] - qc[k]) <= GOAL[j]))
        servo = float(np.mean(np.abs(r.T["servo_T_pitch"][sl]))); dr = qm[3] - qc[3]
        rows["wrist_pitch_joint"] = dict(sim=servo, pct_stall=100 * servo / STALL["wrist_pitch_joint"], ok=bool(servo <= 0.5 * STALL["wrist_pitch_joint"]),
                                         err_deg=math.degrees(dr), err_ok=bool(abs(dr) <= GOAL["wrist_pitch_joint"]), droop_plus_deadband_deg=math.degrees(dr),
                                         gate_deg=1.0, margin_to_gate_pct=100 * (1.0 - abs(math.degrees(dr)) / 1.0), reported_err_deg=math.degrees(qrep[3] - qc[3]))
        res.append(dict(q_cmd=qc.tolist(), q_truth=qm.tolist(), drift_mm_s=drift, joints=rows, wrist_truth_minus_cmd_deg=math.degrees(dr),
                        PASS=bool(drift <= 0.05 and all(v["ok"] and v["err_ok"] for v in rows.values()))))
    return res


def t4(r):
    GOAL, _ = cfg(); res = []
    for s in r.seg:
        if s["kind"] != "a3": continue
        tg = s["target"]; qm = r.qmean(s["t_meas"] - 0.1, s["t_meas"]); qr = r.qmean(s["t_meas"] - 0.1, s["t_meas"], rep=True)
        def err(q):
            p, R = S.IK.fk(q); pitch = math.atan2(-R[2, 2], math.hypot(R[0, 2], R[1, 2])); return float(np.linalg.norm(p - np.array(tg["xyz"]))), math.degrees(abs(pitch - tg["pitch"]))
        e, ep = err(qm); er, epr = err(qr); c = r.counters(s["t_send"], s["t_meas"])
        res.append(dict(i=s["i"], err_mm=1e3 * e, pitch_err_deg=ep, err_reported_mm=1e3 * er, pitch_err_reported_deg=epr, code=s["code"],
                        wrist_truth_minus_cmd_deg=math.degrees(qm[3] - np.array(s["q_goal"])[3]), joint_err=(qm - np.array(s["q_goal"])).tolist(),
                        resync=c["resync"], slips=c["slips_total"], PASS=bool(e <= 0.002 and ep <= 1.0)))
    return res


def t6(r):
    GOAL, _ = cfg(); res = []
    for s in r.seg:
        if s["kind"] == "s2_bridge": res.append(dict(i=s["i"], bridged=True)); continue
        if s["kind"] != "s2": continue
        qm = r.qmean(s["t_end"] - 0.1, s["t_end"]); qg = np.array(s["q_goal"]); jerr = qm - qg; jt_ok = all(abs(jerr[K[j]]) <= GOAL[j] for j in ARM)
        e = float(np.linalg.norm(S.IK.fk(qm)[0] - S.IK.fk(qg)[0])); c = r.counters(s["t_accept"], s["t_end"]); ld = r.loads(s["t_accept"], s["t_traj_end"] + LEAD, s["traj"]["V"])
        pe = r.tcp_path(s["t_accept"], s["t_traj_end"] + LEAD); acc = r.demanded_acc(s["t_accept"], s["t_traj_end"] + LEAD)
        P3a = bool(c["resync"] == 0 and c["slips_total"] == 0 and not c["fault"] and not c["watchdog"]); P5 = all(v["ok"] for v in ld.values())
        res.append(dict(i=s["i"], bridged=False, code=s["code"], duration=float(s["traj"]["T"][-1]), tcp_err_mm=1e3 * e, joint_err=jerr.tolist(), joints_in_goal_tol=bool(jt_ok),
                        path_err_max_mm=pe[0], clamp_count=c["clamp"], peak_acc_ratio_max=float(np.nanmax(acc)), P3a=P3a, P5=bool(P5), loads=ld,
                        wrist_truth_minus_cmd_deg=math.degrees(jerr[3]),
                        PASS_with_P3b=bool(s["code"] == 0 and jt_ok and P3a and P5 and c["clamp"] == 0), PASS_without_P3b=bool(s["code"] == 0 and jt_ok and P3a and P5)))
    return res


def t7(blocks):
    """peak motor load by test group: % of T_po(w) and % of T_h of the steppers (truth), servo % of stall, saturation time"""
    rows = {}
    def acc(test, j, d):
        x = rows.setdefault(test, {}).setdefault(j, dict(pct_Tpo=0.0, pct_Th=0.0, sat_time_s=0.0, pct_stall=0.0, rpm=0.0))
        for k in x:
            if k in d: x[k] = max(x[k], d[k]) if k != "sat_time_s" else x[k] + d[k]
    for x in blocks.get("T5", []):
        if x["label"] != "T5": continue
        for sg in ("move", "approach"):
            for j, d in x["loads"][sg].items(): acc(f"T5 {x['method']}", j, d)
    for name, mv in blocks.get("T2", {}).items():
        for j, d in mv["joints"].items(): acc("T2 tracking", j, d)
    for x in blocks.get("T6", []):
        if not x.get("bridged"):
            for j, d in x["loads"].items(): acc("T6 transit", j, d)
    sat = sum(v["sat_time_s"] for t in rows.values() for v in t.values())
    return dict(rows=rows, design_sat_time_s=sat, PASS=bool(sat == 0.0))


def analyze_run(d):
    r = Run(d); out = dict(tag=r.meta["tag"], group=r.meta["group"], meta={k: r.meta[k] for k in ("git", "config_hash", "date", "wall_s", "V4", "temp_max", "thermal", "heat_abort", "sets", "brake", "cmd") if k in r.meta},
                           truth_time_check_ms=r.T.check_ms, clock_ref_drift_ms=r.T.clock_ref_drift_ms, parked=r.parked())
    g = r.meta["group"]
    if g.startswith("task"): out["T5"] = t5(r)   # includes the T5np diagnostic rows (label T5np)
    if g == "steps": out["T1"] = t1(r)
    if g == "a2": out["T2"] = t2(r)
    if g == "a1": out["T3"] = t3(r)
    if g == "a3": out["T4"] = t4(r)
    if g == "s2": out["T6"] = t6(r)
    out["meta"]["valid"] = r.valid; out["meta"]["delay_ms_range"] = [1e3 * float(np.min(r.delay(r.off_t))), 1e3 * float(np.max(r.delay(r.off_t)))]
    out["T7"] = t7(out)
    out["F2_resync_total"] = out["meta"]["valid"]["resync_total"]
    return out


def t5_verdict(rows):
    tt = [x for x in rows if x["label"] == "T5"]
    return dict(n=len(tt), pass_with_P3b=sum(1 for x in tt if x["PASS_with_P3b"]), pass_without_P3b=sum(1 for x in tt if x["PASS_without_P3b"]),
                verdict_with_P3b=bool(tt and all(x["PASS_with_P3b"] for x in tt)), verdict_without_P3b=bool(tt and all(x["PASS_without_P3b"] for x in tt)),
                P1=sum(x["P1"] for x in tt), P2=sum(x["P2"] for x in tt), P3a=sum(x["P3a"] for x in tt), P4=sum(x["P4"] for x in tt), P5=sum(x["P5"] for x in tt),
                R3=sum(x["R3"] for x in tt), clamp_targets=sum(1 for x in tt if x["clamp_count"] > 0))


if __name__ == "__main__":
    o = analyze_run(sys.argv[1]); print(json.dumps(o, indent=1, default=lambda x: x.item() if hasattr(x, "item") else str(x))[:6000])
