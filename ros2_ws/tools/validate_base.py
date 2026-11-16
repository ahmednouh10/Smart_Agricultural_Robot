#!/usr/bin/env python3
"""Mobile base with the student's motors (32GP-31ZY drive, 17HS8401 steering) vs the math model.

Run in a sourced shell (ROS 2 + workspace + /usr/share/gazebo/setup.sh):
    python3 tools/validate_base.py            # simulations (headless, tilted gravity for the 5 deg cases) + report
    python3 tools/validate_base.py --report   # report only
Motor data come from src/greenhouse_robot_bringup/config/motors.yaml; every drive case is run for each final drive
in FINAL_DRIVES (sim.launch.py final_drive:=...).
Output: sim_results/base_motors/ (results.json, table.md, PNGs)
"""
import json, math, os, sys
import numpy as np
import yaml
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import validate as V                 # simulation helpers + math-model formulas (same parameters as the PDF)

OUT = os.path.join(V.WS, "sim_results", "base_motors"); os.makedirs(OUT, exist_ok=True)
RES = os.path.join(OUT, "results.json")
MOT = yaml.safe_load(open(os.path.join(V.WS, "src", "greenhouse_robot_bringup", "config", "motors.yaml")))
D_, S_ = MOT["drive_options"]["32gp31zy_30rpm"], MOT["steering"]   # SUPERSEDED study: the 32GP-31ZY drive
g, r, eta = 9.81, V.MM["r"], D_["efficiency"]
DRIVE = dict(stall=D_["torque"], rated=D_["rated"], w0=D_["max_speed"])  # gearmotor output shaft (32GP-31ZY 30 rpm)
STEER = dict(hold=S_["torque"], wmax=S_["max_speed"], ratio=S_["ratio"], eta=S_["efficiency"],
             step=math.radians(S_["step_deg"]) / S_["ratio"])
FINAL_DRIVES = (1.0, 3.0)


def t_max_drive(w_m):                 # DC motor curve (driving quadrant)
    return DRIVE["stall"] * np.clip(1 - np.abs(w_m) / DRIVE["w0"], 0, 1)


def pull_out(w_m):                    # stepper pull-out curve
    return STEER["hold"] * np.clip(1 - np.abs(w_m) / STEER["wmax"], 0, 1)


# ---------------------------------------------------------------- math model predictions
def predict(fill, slope, n):
    M, X, H = V.mm_case(fill); th = math.radians(slope)
    T_start, T_steady = V.mm_T_required(M, th, V.MM["a"]), V.mm_T_required(M, th, 0)
    Tm_start, Tm_steady = T_start / (n * eta), T_steady / (n * eta)
    v_max = (1 - Tm_steady / DRIVE["stall"]) * DRIVE["w0"] / n * r if Tm_steady < DRIVE["stall"] else 0.0
    return dict(Tm_start=Tm_start, Tm_steady=Tm_steady, v=min(0.2, v_max), v_max=v_max,
                mu_need=T_start / (V.mm_axle_loads(M, X, H, th, V.MM["a"])[1] * r))


# ---------------------------------------------------------------- simulation cases
def drive_case(P, fill, mu, slope, res, n):
    key = f"fd{n:g}_{'flat' if slope == 0 else 'slope'}_fill{fill}_mu{mu}"
    V.gravity(slope, 0); P.spin(4.0, v=0.0)
    P.clear(); P.spin(0.5, v=0.0); ts = P.now(); P.spin(12.0, v=0.2); te = P.now()
    t, el = P.joint("rear_left_wheel_joint", "effort"); _, er = P.joint("rear_right_wheel_joint", "effort")
    _, wl = P.joint("rear_left_wheel_joint", "velocity"); _, wr = P.joint("rear_right_wheel_joint", "velocity")
    fs = 1 / np.median(np.diff(t))
    Tm = V.lowpass((el + er) / (n * eta), fs); wm = V.lowpass(0.5 * (wl + wr) * n, fs)
    tg, xg, vg = P.ground(); v = np.interp(t, tg, V.lowpass(vg, 1 / np.median(np.diff(tg))))
    tn, a = P.normal("rear_left", slope); _, b = P.normal("rear_right", slope)
    m_ = min(len(tn), len(a), len(b)); tn, a, b = tn[:m_], a[:m_], b[:m_]     # the two FT streams can differ by a sample
    st = (t > te - 4)
    wr_s = (wm[st] / n * r).mean(); v_s = v[st].mean()
    run = t > ts
    res[key] = dict(v_steady=float(v_s), climbed=float(xg[-1] - xg[0]), Tm_steady=float(Tm[st].mean()),
                    Tm_peak=float(np.abs(Tm[run]).max()), rpm_steady=float(wm[st].mean() * 60 / (2 * math.pi)),
                    over_rated=float(100 * np.mean(np.abs(Tm[run]) > DRIVE["rated"])),
                    at_limit=float(100 * np.mean(np.abs(Tm[st]) >= 0.97 * t_max_drive(wm[st]))),
                    slip=float((wr_s - v_s) / wr_s) if wr_s > 0.01 else (1.0 if v_s < 0.005 and wr_s > 0.005 else 0.0),
                    wheel_speed=float(wr_s), N_rear=float(V.lowpass(a + b, 100)[tn > te - 4].mean()))
    np.savez(os.path.join(OUT, f"{key}.npz"), t=t - ts, Tm=Tm, wm=wm, v=v, vw=wm / n * r)
    V.gravity(0, 0); P.spin(3.0, v=0.0)


def steer_case(P, res):
    """S1: sweep the inner wheel 0 -> +20 -> -20 -> 0 deg standing (5 mm/s creep) and rolling at 0.2 m/s."""
    from control_msgs.msg import SteeringControllerStatus
    cmd = []
    P.n.create_subscription(SteeringControllerStatus, "/ackermann_steering_controller/controller_state",
                            lambda m: cmd.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, list(m.steering_angle_command))), 50)
    V.gravity(0, 0)
    for name, v in (("standing", 0.005), ("rolling", 0.2)):
        P.spin(2.0, v=0.0); P.clear(); cmd.clear()
        for d in list(np.linspace(0, 20, 20)) + list(np.linspace(20, -20, 40)) + list(np.linspace(-20, 0, 20)):
            P.spin(0.1, v=v, w=v * math.tan(math.radians(17.84 * d / 20)) / V.MM["L"])   # 17.84 deg bicycle = 20 deg inner
        P.spin(1.0, v=0.0)
        t, el = P.joint("front_left_steering_joint", "effort"); _, er = P.joint("front_right_steering_joint", "effort")
        _, ql = P.joint("front_left_steering_joint", "position"); _, qr = P.joint("front_right_steering_joint", "position")
        _, vl = P.joint("front_left_steering_joint", "velocity"); _, vr = P.joint("front_right_steering_joint", "velocity")
        Tm = V.lowpass((el + er) / (STEER["ratio"] * STEER["eta"]), 1 / np.median(np.diff(t)))   # one motor for both kingpins
        wm = STEER["ratio"] * 0.5 * (vl + vr)
        tc = np.array([c[0] for c in cmd]); cr = np.array([c[1][0] for c in cmd]); cl = np.array([c[1][1] for c in cmd])
        lag = np.maximum(np.abs(np.interp(t, tc, cl) - ql), np.abs(np.interp(t, tc, cr) - qr))
        missed = (lag > STEER["step"]) & (np.abs(Tm) >= 0.97 * pull_out(wm))       # needs more than the pull-out torque
        res[f"S1_{name}"] = dict(kingpin_peak=float(max(np.abs(el).max(), np.abs(er).max())), Tm_peak=float(np.abs(Tm).max()),
                                 po_at_peak=float(pull_out(wm[np.argmax(np.abs(Tm))])), missed_pct=float(100 * missed.mean()),
                                 max_lag_deg=float(np.degrees(lag.max())), steer_max_deg=float(np.degrees(np.abs(ql).max())))
        np.savez(os.path.join(OUT, f"S1_{name}.npz"), t=t - t[0], Tm=Tm, wm=wm, ql=ql, cl=np.interp(t, tc, cl), po=pull_out(wm))


# ---------------------------------------------------------------- report
def report(res):
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    rows = []
    def row(case, mm, sim, diff, lim, ok, why):
        rows.append((case, mm, sim, diff, lim, "PASS" if ok else "FAIL", why))
    for n in FINAL_DRIVES:
      for fill in (0, 1):
        tag = f"{n:g}:1, {'empty' if fill == 0 else 'full'}"
        p = predict(fill, 0.0, n); s = res.get(f"fd{n:g}_flat_fill{fill}_mu0.5")
        if s:
            row(f"D1 flat 0.2 m/s, {tag}: motor torque", f"{p['Tm_steady']:.2f} N·m", f"{s['Tm_steady']:.2f} N·m", f"{100*(s['Tm_steady']-p['Tm_steady'])/p['Tm_steady']:+.0f} %",
                f"rated {DRIVE['rated']}, stall {DRIVE['stall']}", s["Tm_steady"] <= DRIVE["rated"],
                f"{100*s['Tm_steady']/DRIVE['rated']:.0f} % of rated (thermal overload)" if s["Tm_steady"] > DRIVE["rated"] else f"{100*s['Tm_steady']/DRIVE['rated']:.0f} % of rated")
            row(f"D1 flat, {tag}: speed reached (cmd 0.2)", f"{p['v']:.3f} m/s (motor limit {p['v_max']:.3f})", f"{s['v_steady']:.3f} m/s @ {s['rpm_steady']:.1f} rpm",
                f"{100*(s['v_steady']-p['v'])/p['v']:+.0f} %", f"{DRIVE['w0']*60/(2*math.pi):.0f} rpm no-load", s["v_steady"] >= 0.19,
                "holds 0.2 m/s" if s["v_steady"] >= 0.19 else f"motor torque-speed limit ({s['at_limit']:.0f} % of time at the limit)")
        p5 = predict(fill, 5.0, n)
        for mu in (0.5, 0.4, 0.3):
            s = res.get(f"fd{n:g}_slope_fill{fill}_mu{mu}")
            if not s: continue
            climbs = s["v_steady"] > 0.02 and s["climbed"] > 0.2
            if climbs and s["v_steady"] >= 0.19: why = "climbs at 0.2 m/s"
            elif climbs: why = f"climbs at {s['v_steady']:.3f} m/s (below 0.2: motor at its torque-speed limit {s['at_limit']:.0f} % of time)"
            elif s["slip"] > 0.5: why = f"WHEEL SLIP (slip {100*s['slip']:.0f} %)"
            else: why = f"MOTOR STALL (torque {s['Tm_steady']:.2f} N·m at the curve limit, slip {100*s['slip']:.0f} %)"
            mm = (f"start {p5['Tm_start']:.2f} N·m, steady {p5['Tm_steady']:.2f} N·m → "
                  + (f"motor allows {p5['v_max']:.3f} m/s" if p5["Tm_steady"] < DRIVE["stall"] else "stalls") + f"; traction needs μ≥{p5['mu_need']:.2f}")
            row(f"D2 5° from rest, {tag}, μ {mu}", mm, f"v {s['v_steady']:.3f} m/s, {s['climbed']:.2f} m in 12 s, T_m {s['Tm_steady']:.2f} N·m, slip {100*s['slip']:.0f} %",
                f"{100*(s['v_steady']-p5['v'])/p5['v']:+.0f} % (speed)" if p5["v"] > 0.005 else "-", f"stall {DRIVE['stall']} N·m", climbs, why)
    Nf = V.mm_axle_loads(V.MM["M_e"], V.MM["X_e"], V.MM["H_e"])[0]
    Ms = 0.5 * Nf / 2 * math.sqrt(V.MM["b"] ** 2 / 8 + V.MM["e_s"] ** 2); Tm_eq11 = 2 * Ms / (STEER["ratio"] * STEER["eta"])
    for name in ("standing", "rolling"):
        s = res.get(f"S1_{name}")
        if not s: continue
        row(f"S1 steering ±20° {name}: kingpin torque per wheel", f"{Ms:.2f} N·m (Eq. 11, standing)" if name == "standing" else "-",
            f"{s['kingpin_peak']:.2f} N·m", f"{100*(s['kingpin_peak']-Ms)/Ms:+.0f} %" if name == "standing" else "-", "-", True,
            "torsional patch friction only (patch r 0.02 m); Eq. 11 also counts sliding over the 79 mm scrub radius" if name == "standing" else "")
        row(f"S1 steering ±20° {name}: stepper torque / missed steps", f"{Tm_eq11:.3f} N·m" if name == "standing" else "-",
            f"{s['Tm_peak']:.3f} N·m (pull-out {s['po_at_peak']:.2f}), missed steps {s['missed_pct']:.1f} % of time",
            f"{100*(s['Tm_peak']-Tm_eq11)/Tm_eq11:+.0f} %" if name == "standing" else "-", "0.52 N·m holding, ≤ 50 %",
            s["missed_pct"] == 0 and s["Tm_peak"] <= 0.5 * s["po_at_peak"] + 1e-9, f"{100*s['Tm_peak']/max(s['po_at_peak'],1e-6):.0f} % of pull-out")
    with open(os.path.join(OUT, "table.md"), "w") as f:
        f.write("| case | math model | Gazebo | diff | motor limit | result | reason |\n|---|---|---|---|---|---|---|\n")
        for r_ in rows: f.write("| " + " | ".join(r_) + " |\n")
    print(open(os.path.join(OUT, "table.md")).read())

    # plots: operating points on the motor curve, and speeds
    w = np.linspace(0, DRIVE["w0"], 50)
    fig, ax = plt.subplots(1, 2, figsize=(13, 5))
    ax[0].plot(w * 60 / (2 * math.pi), t_max_drive(w), "k", label="32GP-31ZY torque limit"); ax[0].axhline(DRIVE["rated"], color="orange", ls="--", label=f"rated {DRIVE['rated']} N·m")
    for k in sorted(res):
        f = os.path.join(OUT, f"{k}.npz")
        if k.startswith("fd") and os.path.exists(f):
            d = np.load(f); m = d["t"] > 0
            ax[0].scatter(d["wm"][m][::40] * 60 / (2 * math.pi), d["Tm"][m][::40], s=4, label=k)
            ax[1].plot(d["t"], d["v"], label=k)
    for n in FINAL_DRIVES:
        for fill in (0, 1):
            for sl in (0.0, 5.0):
                p = predict(fill, sl, n); ax[0].plot(n * 0.2 / r * 60 / (2 * math.pi), p["Tm_steady"], "kx", ms=9)
    ax[0].set_xlabel("motor speed [rpm]"); ax[0].set_ylabel("motor torque [N·m]"); ax[0].set_title("Drive motor operating points (x = math model at 0.2 m/s)")
    ax[1].axhline(0.2, color="k", ls=":"); ax[1].set_xlabel("time [s]"); ax[1].set_ylabel("true speed [m/s]"); ax[1].set_title("D1 / D2 speed (cmd 0.2 m/s)")
    for a in ax: a.grid(lw=0.3); a.legend(fontsize=6)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, "drive_motor.png"), dpi=80); plt.close()
    fig, ax = plt.subplots(2, 2, figsize=(12, 7))
    for c, name in enumerate(("standing", "rolling")):
        f = os.path.join(OUT, f"S1_{name}.npz")
        if not os.path.exists(f): continue
        d = np.load(f)
        ax[0, c].plot(d["t"], np.degrees(d["cl"]), "k--", label="command"); ax[0, c].plot(d["t"], np.degrees(d["ql"]), label="left kingpin")
        ax[1, c].plot(d["t"], np.abs(d["Tm"]), label="|stepper torque|"); ax[1, c].plot(d["t"], d["po"], "r", label="pull-out")
        ax[0, c].set_title(f"S1 steering {name}"); ax[0, c].set_ylabel("deg"); ax[1, c].set_ylabel("N·m"); ax[1, c].set_xlabel("time [s]")
        for a in ax[:, c]: a.grid(lw=0.3); a.legend(fontsize=7)
    plt.tight_layout(); plt.savefig(os.path.join(OUT, "steering.png"), dpi=80); plt.close()


def main():
    res = json.load(open(RES)) if os.path.exists(RES) else {}
    if "--report" not in sys.argv:
        for n in FINAL_DRIVES:
            for fill, mu, cases in ((0, 0.5, ["flat", "slope"] + (["steer"] if n == 3.0 else [])), (0, 0.4, ["slope"]),
                                    (0, 0.3, ["slope"]), (1, 0.5, ["flat", "slope"]), (1, 0.4, ["slope"]), (1, 0.3, ["slope"])):
                todo = [c for c in cases if ("S1_standing" if c == "steer" else
                        f"fd{n:g}_{'flat' if c == 'flat' else 'slope'}_fill{fill}_mu{mu}") not in res]
                if not todo: continue
                p = V.start_sim(float(fill), mu, extra=["drive:=32gp31zy_30rpm", f"final_drive:={n}"]); P = V.Probe()
                try:
                    for c in cases:
                        done = "S1_standing" if c == "steer" else f"fd{n:g}_{'flat' if c == 'flat' else 'slope'}_fill{fill}_mu{mu}"
                        if done in res: continue                    # already simulated (resume after an interruption)
                        print(f"== final drive {n:g}:1, fill {fill}, mu {mu}: {c}", flush=True)
                        if c == "steer": steer_case(P, res)
                        else: drive_case(P, fill, mu, 0.0 if c == "flat" else 5.0, res, n)
                        json.dump(res, open(RES, "w"), indent=1)
                finally:
                    P.close(); V.stop_sim(p)
    report(res)


if __name__ == "__main__":
    main()
