#!/usr/bin/env python3
"""B3: execute planned trajectories in Gazebo (effort mode): hybrid pipeline (plan) and CHOMP (labelled extra), each followed
by the Pilz LIN approach. Motor rules as A2; final TCP error from Gazebo ground truth. Needs b2_plan.json."""
import json, math, os, sys
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE); sys.path.insert(0, os.path.join(os.path.dirname(HERE), "stage_a"))
import common as C
import run_stage_a as S
import validate as V

N_EXEC = 10


def traj_points(tr, t_off=0.0):
    T, Q, Vv, A = (np.array(tr[k]) for k in ("T", "Q", "V", "A"))
    return [(float(t + t_off), q, v, a) for t, q, v, a in zip(T, Q, Vv, A) if t + t_off > 1e-6]


def execute(P, pts, extra=2.5):
    t0 = P.now(); P.clear(); S.send(P, pts, extra=extra); out = {}
    for k, j in enumerate(S.ARM):
        t, tau = P.joint(j, "effort"); t = t - t0; tau = V.lowpass(tau, 1 / np.median(np.diff(t)), 20.0)
        tc = np.array([p[0] for p in pts]); qdd = np.interp(t, tc, np.array([p[3][k] for p in pts]))
        win = (t >= 0) & (t <= tc[-1]); rpm = float(S.motor_rpm(j, np.array([p[2][k] for p in pts])).max())
        if j == "wrist_pitch_joint":
            pk = float(np.abs(tau[win]).max()); pct = 100 * pk / S.MOT[j]["torque"]; ok = pk <= S.A.RULE["servo_peak"] * S.MOT[j]["torque"]
        else:
            tm = S.motor_side(j, tau, qdd)[win]; pct = 100 * float(tm.max()) / S.MOT[j]["torque"]
            ok = pct <= 100 * S.A.RULE["stepper"] and rpm <= S.A.RULE["stepper_rpm"] + 1e-6
        out[j] = dict(pct=pct, rpm_cmd=rpm, ok=bool(ok))
    return out


def main():
    B = json.load(open(os.path.join(C.OUT, "b2_plan.json"))); tg = B["targets"][:N_EXEC]
    lin = B["LIN"].get("kinematics_kdl_pitchlock.yaml") or next(iter(B["LIN"].values()))
    res = []; p = V.start_sim(0.0, 0.5, extra=[f"world:={S.bench_world()}"])
    try:
        P = V.Probe(); truth = S.Truth(P); P.spin(2.0)
        for i, t in enumerate(tg):
            for label, name in (("hybrid", B["hybrid"][i]), ("CHOMP (extra)", "CHOMP")):
                pl = B["B2"][name][i] if name else None; ln = lin[i]
                if not pl or not pl["ok"] or not ln["ok"]: res.append(dict(i=i, label=label, skipped=True)); continue
                S.move(P, C.HOME, settle=2.0)
                m1 = execute(P, traj_points(pl["traj"]), extra=1.5); m2 = execute(P, traj_points(ln["traj"]), extra=3.0)
                p_tcp, pitch, _ = truth.tcp_in_base_link(); e = 1e3 * float(np.linalg.norm(p_tcp + C.BF_BL - np.array(t["cut"])))
                r = dict(i=i, label=label, planner=name, approach=m1, lin=m2, tcp_err_mm=e,
                         pitch_err_deg=float(math.degrees(abs(pitch - t["pitch"]))),
                         duration=float(pl["duration"] + ln["duration"]),
                         ok=bool(all(v["ok"] for v in m1.values()) and all(v["ok"] for v in m2.values()) and e <= 2.0))
                res.append(r)
                print(f"B3 {i} {label} ({name}): dur {r['duration']:.1f} s, tcp err {e:.2f} mm, max load "
                      f"{max(v['pct'] for v in {**m1, **m2}.values()):.0f} %, ok {r['ok']}", flush=True)
        P.close()
    finally:
        V.stop_sim(p)
    json.dump(C.jsonable(res), open(os.path.join(C.OUT, "b3_exec.json"), "w"), indent=1); print("saved b3_exec.json")


if __name__ == "__main__":
    main()
