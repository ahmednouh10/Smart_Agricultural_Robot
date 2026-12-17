#!/usr/bin/env python3
"""Metrics of one base run (RULES §5) from runs/<tag>/{rec.npz, segments.json, truth.bin}.

The drive scenario is analysed with the functions of tools/mujoco_base/analyse.py (same rules A-C, E1, F: the effort-PID record's checks), fed from the
deployable stack: truth from the simulator's 1 kHz log (base pose, wheel speeds, motor torque -> axle torque through the DC model's own
formula), odometry from the Pi side (/odom). Not measurable in the firmware plant (no force sensors): rear axle load (A7, B9): reported as 'not measured'.
The steer scenario has its own analysis here (kingpins from the TRUE kingpin angles, the nut from the truth log, the executed nut from the
kingpin angles the Pi believes through the CAD table inverse, stepper torque from the truth log)."""
import json, math, os, sys
import numpy as np, yaml
HERE = os.path.dirname(os.path.abspath(__file__)); TOOLS = os.path.dirname(HERE); WS = os.path.dirname(TOOLS)
sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(TOOLS, "mujoco_base"))
import dcommon as D
import analyse as AB                                   # the record's rules and helpers (imports its configs; no simulation)

MOT = AB.MOT; DRV = AB.DRV; STM = AB.STM
GEAR = DRV["gearbox_ratio"] * DRV["ratio"]; ETA_TOT = DRV["gearbox_efficiency"] * DRV["efficiency"]; CF = 1.0 / ETA_TOT - 1.0
W_EPS = 5.0
STEADY = AB.STEADY


class BRun:
    def __init__(self, d, linkage_path=None):
        z = np.load(os.path.join(d, "rec.npz")); J = json.load(open(os.path.join(d, "segments.json"))); self.meta, seg = J["meta"], J["segments"]
        self.dir = d; self.T = T = D.Truth(d, z["diag"], z["clock_ref"]); self.t = T.t; self.tank, self.scen = self.meta["tank"], self.meta["scen"]
        self.seg = {s["name"]: s for s in seg}; self.meta_rtf = self.meta["V4"].get("rtf_mean", 1.0)
        n = len(self.t); sm = 10                                     # +-10 ms central difference (the log is float32 at 1 kHz)
        def der(y):
            o = np.zeros_like(y); o[sm:-sm] = (y[2 * sm:] - y[:-2 * sm]) / (2 * sm * 1e-3); o[:sm] = o[sm]; o[-sm:] = o[-sm - 1]; return o
        p = np.column_stack([T["bx"], T["by"], T["bz"]]); qw, qx, qy, qz = T["bqw"], T["bqx"], T["bqy"], T["bqz"]
        Rm = AB.quat_R(np.column_stack([qx, qy, qz, qw]) / np.linalg.norm(np.column_stack([qx, qy, qz, qw]), axis=1, keepdims=True))
        rr = np.einsum("nij,j->ni", Rm, np.array([AB.REAR_X, 0.0, 0.0]))
        self.p_base = p; self.p_rear = p + rr; self.v_rear = np.column_stack([der(self.p_rear[:, k]) for k in range(3)])
        self.fwd = Rm[:, :, 0]; self.yaw = np.arctan2(Rm[:, 1, 0], Rm[:, 0, 0]); self.pitch = -np.arcsin(np.clip(Rm[:, 2, 0], -1, 1))
        self.v = np.einsum("ni,ni->n", self.v_rear, self.fwd); self.vh = np.hypot(self.v_rear[:, 0], self.v_rear[:, 1]); self.wz = der(np.unwrap(self.yaw)); self.x = p[:, 0]
        self.wr, self.wl = T["w_wheel_r"], T["w_wheel_l"]; self.wbar = 0.5 * (self.wl + self.wr)
        Tm_b = T["wheel_T"]; wm = GEAR * self.wbar; sigma = np.tanh(np.where(Tm_b >= 0, wm, -wm) / W_EPS + 3.0)
        self.axle = GEAR * Tm_b / (1.0 + CF * sigma)                  # total wheel-side torque of the DC model (the plant's own formula)
        self.Tm = self.axle / (AB.N_FD * AB.ETA); self.wm = AB.N_FD * self.wbar          # gearbox-output equivalent of the record
        self.Nr = np.full(n, np.nan)                                  # no force sensors in the firmware-mode model
        od = z["odom"]; to, od = AB.uniq(od[:, 0], od)
        self.od_xy = np.stack([np.interp(self.t, to, od[:, 1]), np.interp(self.t, to, od[:, 2])], 1)
        self.od_yaw = np.unwrap(np.interp(self.t, to, np.unwrap(2 * np.arctan2(od[:, 3], od[:, 4])))); self.od_valid = (self.t >= to[0]) & (self.t <= to[-1])
        cm = z["cmd"]; self.cmd_t, self.cmd = cm[:, 0], cm[:, 1:]
        self.meta_ = {"rtf": self.meta_rtf}
        # steering: true nut (log), true kingpins (diag, exact sim-time stamps), Pi-reported kingpins (js)
        self.nut = T["q_nut"]; dg = z["diag"]; ts = dg[:, 1 + 14] - D.ESP_OFFSET_S + float(np.mean(z["clock_ref"]))
        self.kr = np.interp(self.t, ts, dg[:, 1 + 24]); self.kl = np.interp(self.t, ts, dg[:, 1 + 25])
        names = json.loads(str(z["js_names"])); nj = len(names); js = z["js"]; tj = js[:, 0]
        self.kr_pi = np.interp(self.t, tj, js[:, 1 + names.index("front_right_steering_joint")]); self.kl_pi = np.interp(self.t, tj, js[:, 1 + names.index("front_left_steering_joint")])
        self.wr_pi = js[:, 1 + nj + names.index("rear_right_wheel_joint")]; self.wl_pi = js[:, 1 + nj + names.index("rear_left_wheel_joint")]; self.tj = tj
        lk = linkage_path or os.path.join(d, "robot_deployable.linkage.json"); self.lkj = json.load(open(lk)) if os.path.exists(lk) else None
        self.status = T["status"].astype(int)

    @property
    def meta_dict(self): return self.meta_

    def win(self, t0, t1): return (self.t >= t0) & (self.t <= t1)

    def segw(self, name, lead=0.0, tail=0.0):
        s = self.seg[name]; return self.win(s["t0"] + lead, s["t1"] - tail)


class _Shim:
    """what analyse_drive expects of its Run, over a BRun"""
    def __init__(self, b):
        self.__dict__.update({k: getattr(b, k) for k in ("t", "tank", "scen", "seg", "v", "vh", "x", "p_rear", "fwd", "yaw", "pitch", "axle", "Tm", "wm", "wbar", "Nr",
                                                        "od_xy", "od_yaw", "cmd_t", "cmd")})
        self.meta = {"rtf": b.meta_rtf}; self.win = b.win; self.segw = b.segw


def analyze_drive(b):
    AB.CHECKS.clear(); F = {}
    out = AB.analyse_drive(_Shim(b), F)
    checks = [dict(c) for c in AB.CHECKS]; AB.CHECKS.clear()
    nm = [c for c in checks if not math.isfinite(c["sim"])]            # A7 / B9: rear axle load, not measurable here
    checks = [c for c in checks if math.isfinite(c["sim"])]
    for c in nm: c["result"] = "not measured"
    out = {k: v for k, v in out.items() if k not in ("Nr_series",)}
    return dict(run=b.meta["tag"], out=json.loads(json.dumps(out, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))), checks=checks, not_measured=nm)


# ------------------------------------------------------------------ steer
def table(b):
    ta, ts = np.array(b.lkj["table_angle"]), np.array(b.lkj["table_position"]); return ta, ts


def bicycle_arr(kl, kr):
    return np.array([AB.bicycle(x, y) for x, y in zip(kl, kr)])


def analyze_steer(b, dirs=(5, -5, 10, -10, 15, -15, 20, -20, 30, -30)):
    AB.CHECKS.clear(); tk = b.tank; ta, ts = table(b); s0 = b.lkj["nut_straight_y"]; dead = b.lkj["dead_point_rel"]
    sub = slice(None, None, 10); idx = np.arange(0, len(b.t), 10)
    db_true = bicycle_arr(b.kl[sub], b.kr[sub]); db_pi = bicycle_arr(b.kl_pi[sub], b.kr_pi[sub]); tt = b.t[sub]
    nut_exec = np.interp(db_pi, ta, ts)                                 # executed nut position the Pi's kingpin table implies (rel. straight)
    nut_true = b.nut[sub]; lag = nut_true - nut_exec
    full = AB.FULL_STEP_M; out = dict(turns={}, run=b.meta["tag"])
    # RULES A12: true and executed nut at the same instant. delta = commanded - true rotor angle, the true one taken at the start of the last physics step of the tick
    q = b.T["q_nut"]; q_before = np.r_[q[0], 0.5 * (q[1:] + q[:-1])]; lag_now = b.T["delta_nut"] / (2 * math.pi / (200 * full)) + q_before - q
    prev = AB.LK.pose(s0)
    dl_a, dr_a = np.full(len(idx), np.nan), np.full(len(idx), np.nan)
    for j, i in enumerate(idx):
        q = AB.LK.pose(s0 + b.nut[i], prev)
        if q is None: continue
        dl_a[j], dr_a[j] = q["delta"]["left"], q["delta"]["right"]; prev = q
    dev = np.degrees(np.maximum(np.abs(dl_a - b.kl[sub]), np.abs(dr_a - b.kr[sub])))
    T = b.T; tau, tpo = np.abs(T["tau_el_nut"]), T["T_po_nut"]; slip = T["slip_nut"]
    seg_of = lambda t: next((k for k, v in b.seg.items() if v["t0"] <= t <= v["t1"]), "?")
    for d in dirs:
        if f"turn_fwd_{d:+d}" not in b.seg: continue
        res = {}
        for dirn in ("fwd", "rev"):
            seg = b.seg[f"turn_{dirn}_{d:+d}"]; w = b.win(seg["t1"] - STEADY, seg["t1"]); ws = (tt >= seg["t1"] - STEADY) & (tt <= seg["t1"])
            R_gt = float(np.mean(b.vh[w]) / abs(np.mean(b.wz[w]))); dbm = float(np.mean(db_true[ws])); dpi = float(np.mean(db_pi[ws]))
            R_kp, R_pi = AB.L / math.tan(abs(dbm)), AB.L / math.tan(abs(dpi)); R_c = AB.L / math.tan(math.radians(abs(d)))
            kl, kr = float(np.mean(b.kl[w])), float(np.mean(b.kr[w])); inner, outer = (kl, kr) if d > 0 else (-kr, -kl)
            ideal_outer = math.atan(1 / (1 / math.tan(inner) + AB.W_TRACK / AB.L))
            res[dirn] = dict(R_gt=R_gt, R_cmd=R_c, R_kp_true=R_kp, R_kp_pi=R_pi, delta_true_deg=math.degrees(dbm), delta_pi_deg=math.degrees(dpi), nut_mm=1e3 * float(np.mean(b.nut[w])),
                             inner_deg=math.degrees(inner), outer_deg=math.degrees(outer), ack_err_deg=math.degrees(outer - ideal_outer), v=float(np.mean(b.vh[w])))
            case = f"{tk}, {d:+d} deg, {dirn}"
            if (abs(d) <= 17.8 if d < 0 else d <= 20):                         # D1 range: right <= 17.8 deg (soft limit), left <= 20
                AB.check("D1", case, "turn radius vs L/tan(delta_cmd)", R_gt, R_c, ("pct", 10), "m", source="[ACK]")
            if abs(d) <= 20:
                AB.check("D2", case, "turn radius vs L/tan(true kingpins) [Pi-believed in the extra row]", R_gt, R_kp, None, "m", "reported")
                AB.check("D2", case + " (Pi kingpins)", "turn radius vs L/tan(kingpins the Pi believes)", R_gt, R_pi, None, "m", "reported")
                AB.check("D4", case, "outer-wheel error vs ideal Ackermann (true kingpins)", abs(res[dirn]["ack_err_deg"]), None, ("le", 1.0), "deg", source="[P]")
        # D5 step response of the single-track angle from the command (segment start), true kingpins
        seg = b.seg[f"turn_fwd_{d:+d}"]; wm = (tt >= seg["t0"]) & (tt <= seg["t1"]); t = tt[wm] - seg["t0"]; y = db_true[wm] * np.sign(d)
        yf = float(np.mean(y[t >= t[-1] - STEADY])); y0 = float(y[0]); i10 = np.argmax(y >= y0 + 0.1 * (yf - y0)); i90 = np.argmax(y >= y0 + 0.9 * (yf - y0))
        band = max(0.02 * abs(yf), math.radians(0.2)); bad = np.nonzero(np.abs(y - yf) > band)[0]; ts_ = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else float(t[-1])
        os_ = max(0.0, (y.max() - yf) / abs(yf - y0)); travel = abs(float(np.mean(nut_true[wm][t >= t[-1] - STEADY]) - nut_true[wm][0]))
        v_clamp = 9.17e-3; t_prof = travel / v_clamp
        res["step"] = dict(rise=float(t[i90] - t[i10]), overshoot=100 * os_, settle=ts_, final_deg=math.degrees(yf), travel_mm=1e3 * travel, t_profile=t_prof)
        case = f"{tk}, {d:+d} deg"
        AB.check("D5", case, "steering step overshoot", 100 * os_, None, ("le", 5.0), "%", source="[P]")
        AB.check("D5", case, "steering step settling time (from the command)", ts_, None, ("le", t_prof + 0.3), "s", source="[P] travel / 9.17 mm/s + 0.3 s")
        AB.check("D5", case, "steering step rise time 10-90 %", res["step"]["rise"], None, None, "s", "reported")
        # D6 / D6b over the block pre .. stop_b
        wb = (tt >= b.seg[f"pre_{d:+d}"]["t0"]) & (tt <= b.seg[f"stop_b_{d:+d}"]["t1"]); lg = np.abs(lag[wb])
        res["nut_lag_max_mm"] = 1e3 * float(lg.max()); res["nut_lag_max_steps"] = float(lg.max() / full)
        sb = (b.t >= b.seg[f"pre_{d:+d}"]["t0"]) & (b.t <= b.seg[f"stop_b_{d:+d}"]["t1"]); res["slip_cycles_in_block"] = float(np.abs(np.diff(slip[sb])).sum())
        res["stepper"] = dict(tau_max=float(tau[sb].max()), ratio_Tpo_max=float((tau[sb] / np.maximum(tpo[sb], 1e-9)).max()))
        AB.check("D6", case, "true nut minus executed nut, max", res["nut_lag_max_mm"], None, None, "mm", "reported")
        res["nut_lag_now_steps"] = float(np.abs(lag_now[sb]).max() / full)
        AB.check("D6b", case, "steering slip: |true - executed nut| max in full steps", res["nut_lag_now_steps"], None, ("le", 1.0), "full steps", "independent", source="new, A12")
        AB.check("D6b", case, "the same seen by the Pi, with its timing offset (the measurement before A12)", res["nut_lag_max_steps"], None, None, "full steps", "reported")
        AB.check("D6b", case, "slipped electrical cycles in the block", res["slip_cycles_in_block"], None, ("le", 0.0), "cycles", "independent", source="new")
        jb = np.nonzero((b.t[idx] >= b.seg[f"pre_{d:+d}"]["t0"]) & (b.t[idx] <= b.seg[f"stop_b_{d:+d}"]["t1"]))[0]
        res["kingpin_vs_analytic_max_deg"] = float(np.nanmax(dev[jb])) if np.isfinite(dev[jb]).any() else math.nan
        AB.check("D3", case, "true kingpins vs the linkage table at the TRUE nut (max)", res["kingpin_vs_analytic_max_deg"], None, ("le", 0.5), "deg", source="[P]")
        out["turns"][d] = res
    allm = np.ones(len(b.t), bool); ratio = tau / np.maximum(tpo, 1e-9); i_pk = int(np.argmax(tau))
    AB.check("D7", tk, "stepper torque peak (truth)", float(tau.max()), None, ("le", 0.5 * STM["torque"]), "N m", source="[T4]")
    AB.check("D7", tk, "stepper torque / T_po(w) at the same instant, max", float(ratio.max()), None, ("le", 0.5), "-", source="[T4] with the real pull-out curve")
    in20 = max(v["stepper"]["tau_max"] for d, v in out["turns"].items() if abs(d) <= 20) if any(abs(d) <= 20 for d in out["turns"]) else math.nan
    AB.check("D7", f"{tk}, |delta| <= 20 deg", "stepper torque peak (truth)", in20, None, None, "N m", "reported")
    out["stepper"] = dict(tau_max=float(tau.max()), ratio_max=float(ratio.max()), holding=STM["torque"], peak_t=float(b.t[i_pk]), peak_segment=seg_of(b.t[i_pk]),
                          time_above_50pct_Th_s=float(np.sum(tau > 0.5 * STM["torque"]) * 1e-3), time_above_50pct_Tpo_s=float(np.sum(ratio > 0.5) * 1e-3))
    # D8 soft limit and dead point
    if "pre_-30" in b.seg:
        wr = (b.t >= b.seg["pre_-30"]["t0"]) & (b.t <= b.seg["stop_b_-30"]["t1"]); nmin = float(b.nut[wr].min())
        sw = (tt >= b.seg["pre_-30"]["t0"]) & (tt <= b.seg["stop_b_-30"]["t1"]); nexec = float(nut_exec[sw].min())
        AB.check("D8", f"{tk}, -30 deg", "executed nut minimum (rel. straight) vs soft limit -13.0 mm", 1e3 * nexec, -13.0, None, "mm", "independent", ok=bool(1e3 * nexec >= -13.0 - 1e-6), source="student 2026-11-26")
        AB.check("D8", f"{tk}, -30 deg", "TRUE nut minimum vs -13.5 mm", 1e3 * nmin, -13.5, None, "mm", "independent", ok=bool(1e3 * nmin >= -13.5), source="student 2026-11-26")
        AB.check("D8", f"{tk}, -30 deg", "TRUE nut never past the dead point", 1e3 * nmin, 1e3 * dead, None, "mm", "independent", ok=bool(nmin > dead), source="[LK]")
        AB.check("D8", f"{tk}, -30 deg", "true kingpins on the start branch (max vs table)", out["turns"][-30]["kingpin_vs_analytic_max_deg"], None, ("le", 0.5), "deg", source="[LK]")
        q_end = AB.LK.pose(s0 - 0.013, AB.LK.pose(s0)); d_end = AB.bicycle(q_end["delta"]["left"], q_end["delta"]["right"])
        for dirn in ("fwd", "rev"):
            AB.check("D8", f"{tk}, -30 deg, {dirn}", "right-turn radius at the soft limit vs linkage radius at -13 mm", out["turns"][-30][dirn]["R_gt"], AB.L / math.tan(abs(d_end)), ("pct", 10), "m", source="[LK]")
        out["dead_point"] = dict(nut_min_true_mm=1e3 * nmin, nut_min_exec_mm=1e3 * nexec, dead_mm=1e3 * dead, soft_limit_mm=-13.0)
    if "turn_fwd_+30" in b.seg:
        for dirn in ("fwd", "rev"):
            AB.check("D8", f"{tk}, +30 deg, {dirn}", "left-turn radius at +30 deg vs L/tan(30 deg)", out["turns"][30][dirn]["R_gt"], AB.L / math.tan(math.radians(30)), ("pct", 10), "m", source="[ACK]")
    # E2 odometry over the turn sequence, E1 reverse straight
    first, last = (f"pre_{dirs[0]:+d}", f"stop_b_{dirs[-1]:+d}")
    if first in b.seg and last in b.seg:
        e = AB.odom_err(_Shim(b), b.seg[first]["t0"], b.seg[last]["t1"])
        AB.check("E2", tk, "odometry position error / path, turn sequence", 100 * e["pos_err"] / e["path"], None, ("le", 5.0), "%", source="[P]")
        AB.check("E2", tk, "odometry heading error, turn sequence", e["yaw_err_deg"], None, None, "deg", "reported"); out["odom_turns"] = e
    e1 = AB.odom_err(_Shim(b), b.seg["rev_room"]["t0"], b.seg["stop_rev_room"]["t1"])
    AB.check("E1", f"{tk}, -0.2 m/s (steer run)", "odometry position error / distance, straight", 100 * e1["pos_err"] / e1["path"], None, ("le", 2.0), "%", source="[P]")
    checks = [dict(c) for c in AB.CHECKS]; AB.CHECKS.clear()
    out["parked"] = parked(b)
    return dict(run=b.meta["tag"], out=json.loads(json.dumps(out, default=lambda x: x.tolist() if hasattr(x, "tolist") else str(x))), checks=checks)


def parked(b):
    """hunting of the parked hold during the settle segment(s) of a base run (drive duty RMS, reversals); the whole-run values are in the arm runs"""
    s = b.seg.get("settle"); T = b.T
    if s is None: return {}
    sl = b.win(s["t0"], s["t1"]); return dict(duty_rms_settle=float(np.sqrt(np.mean(T["duty"][sl] ** 2))), carrier_err_counts_std=float(np.std(T["carrier_err"][sl]) * 2048 / (2 * math.pi)))


def analyze_watchdog(b):
    """F2b: the ros2_control process is stopped 0.5 s at 0.2 m/s. Pass: after the firmware watchdog (200 ms) the carrier decelerates at the clamp (0.44 m/s^2 +10 %),
    the speed never exceeds the cruise speed +5 % and no fault is raised; stops within 0.2 s + v/0.44 + 0.5 s of the freeze start."""
    fz = b.seg["freeze"]; cr = b.seg["cruise"]; vc = float(np.mean(b.v[b.win(cr["t1"] - 2.0, cr["t1"])]))
    w = b.win(fz["t0"], fz["t1"] + 3.0); t, v = b.t[w] - fz["t0"], b.v[w]; i0 = int(np.argmax(t >= 0.25)); i1 = int(np.argmax(t >= 0.65))
    a = (v[i1] - v[i0]) / (t[i1] - t[i0]); vmax = float(v.max()); stop = np.nonzero(np.abs(v) < 0.01)[0]
    k9, k1 = int(np.argmax((t > 0) & (v < 0.9 * vc))), int(np.argmax((t > 0) & (v < 0.1 * vc))); slope = float((v[k1] - v[k9]) / (t[k1] - t[k9]))
    t_stop = float(t[stop[0]]) if len(stop) else math.nan; lim = 0.2 + vc / 0.44 + 0.5
    dyn = D.Rec.ESP.index("watchdog") + 1; z = np.load(os.path.join(b.dir, "rec.npz")); wd = bool(np.nanmax(z["dyn"][:, dyn]) > 0)
    chk = [dict(id="F2b", case=b.tank, quantity="deceleration after the watchdog (0.25-0.65 s after the freeze start)", sim=float(a), ref=-0.44, rule=["abs", 0.044], result="PASS" if abs(a + 0.44) <= 0.044 + 0.2 * 0.0 else "FAIL", unit="m/s^2", label="new", source="clamp 0.44"),
           dict(id="F2b", case=b.tank, quantity="deceleration from 90 % to 10 % of the cruise speed (it starts when the setpoints run out, before the watchdog)", sim=slope, ref=-0.44, rule=None, result="reported", unit="m/s^2", label="new", source="A13"),
           dict(id="F2b", case=b.tank, quantity="largest backward speed after the Pi is back", sim=float(v.min()), ref=0.0, rule=None, result="reported", unit="m/s", label="new", source="A13"),
           dict(id="F2b", case=b.tank, quantity="speed never above cruise +5 %", sim=vmax, ref=vc, rule=["le", 1.05 * vc], result="PASS" if vmax <= 1.05 * vc else "FAIL", unit="m/s", label="new", source=""),
           dict(id="F2b", case=b.tank, quantity="time to |v| < 0.01 from the freeze start", sim=t_stop, ref=lim, rule=["le", lim], result="PASS" if t_stop == t_stop and t_stop <= lim else "FAIL", unit="s", label="new", source=""),
           dict(id="F2b", case=b.tank, quantity="firmware watchdog flag seen by the Pi", sim=float(wd), ref=1.0, rule=None, result="reported", unit="-", label="new", source="")]
    return dict(run=b.meta["tag"], out=dict(cruise_v=vc, decel=float(a), vmax=vmax, t_stop=t_stop, limit_s=lim, watchdog_seen=wd), checks=chk)


def analyze_run(d):
    b = BRun(d); sc = b.scen
    if sc == "drive": r = analyze_drive(b)
    elif sc in ("steer", "steer15"):
        r = analyze_steer(b, (5, -5, 10, -10, 15, -15, 20, -20, 30, -30) if sc == "steer" else (15, -15))
    elif sc == "watchdog": r = analyze_watchdog(b)
    else: raise ValueError(sc)
    r["meta"] = {k: b.meta[k] for k in ("git", "config_hash", "date", "wall_s", "V4", "temp_max", "thermal", "heat_abort", "sets", "cmd") if k in b.meta}
    r["meta"]["valid"] = D.validity(d, induced=("watchdog",) if sc == "watchdog" else ())
    r["scen"], r["tank"] = sc, b.tank; r["truth_time_check_ms"] = b.T.check_ms
    return r


if __name__ == "__main__":
    o = analyze_run(sys.argv[1]); print(json.dumps(o, indent=1, default=str)[:5000])
