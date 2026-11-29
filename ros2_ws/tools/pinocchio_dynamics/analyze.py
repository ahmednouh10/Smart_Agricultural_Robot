#!/usr/bin/env python3
"""Pinocchio arm dynamics from the MJCF (RULES: sim_results/pinocchio_dynamics/RULES.md).

RNEA (required torques), ABA (forward dynamics) and CRBA (inertia matrix) on the arm-sim MJCF, for the 30 cut targets
reached from HOME in an average of 4 s; validity checks V0-V6 against MuJoCo and KDL; actuator check per RULES §5.

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    python3 tools/pinocchio_dynamics/analyze.py          # -> results.json, trajectories.npz, then run report.py
"""
import datetime
import json
import math
import os
import subprocess
import sys
import xml.etree.ElementTree as ET

import numpy as np
import pinocchio as pin

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import common as C                                                    # noqa: E402

VENV_PY = os.path.expanduser("~/venvs/mujoco4/bin/python")
SWEEP_T = [2.0, 3.0, 4.0, 5.0, 6.0]
N_RANDOM = 2000
TOL = dict(V0=1e-4, V1=1e-6, V2=1e-9, V3a=1e-8, V3b=1e-6, V4=1e-9)   # RULES §4 [P]
PHIS = [k * math.pi / 4 for k in range(8)]                            # RULES §2 G5 downhill directions


def rnea_parts(model, data, q, qd, qdd):
    """Per-sample RNEA plus its split: tau = inertial + coriolis + gravity (gravity = current model.gravity)."""
    n = len(q); tau = np.zeros((n, 4)); nle = np.zeros((n, 4)); g = np.zeros((n, 4))
    for k in range(n):
        tau[k] = pin.rnea(model, data, q[k], qd[k], qdd[k])
        nle[k] = pin.nonLinearEffects(model, data, q[k], qd[k])
        g[k] = pin.computeGeneralizedGravity(model, data, q[k])
    return tau, tau - nle, nle - g, g


def gravity_basis(model, data, q):
    """Generalised gravity torque for unit gravity along base x, y, z (gravity torque is linear in the gravity vector)."""
    g0 = model.gravity.linear.copy(); B = np.zeros((len(q), 3, 4))
    for ax in range(3):
        e = np.zeros(3); e[ax] = 1.0; model.gravity.linear = e
        for k in range(len(q)):
            B[k, ax] = pin.computeGeneralizedGravity(model, data, q[k])
    model.gravity.linear = g0
    return B


class Actuators:
    """Motor-side load per RULES §5, from motors.yaml (shoulder/elbow: belt; lift: T8 screw; wrist: servo direct)."""

    def __init__(self, mot, rotor_j):
        self.m = mot; self.Jr = rotor_j
        self.r = np.array([2 * math.pi / mot["lift_joint"]["lead"], mot["shoulder_joint"]["ratio"], mot["elbow_joint"]["ratio"], 1.0])
        self.eta = np.array([mot["lift_joint"]["efficiency"], mot["shoulder_joint"]["efficiency"], mot["elbow_joint"]["efficiency"], 1.0])
        self.rated = np.array([mot[n]["rated"] for n in C.ARM])          # 50 % holding (steppers) / 50 % stall (servo)
        self.hold = np.array([mot[n]["torque"] for n in C.ARM])
        self.w0 = float(mot["steering"]["max_speed"])                     # PLACEHOLDER pull-out zero speed (same 17HS8401)

    def motor(self, tau_joint, qd, qdd):
        """Motor torque [N m] and motor speed [rad/s]. Efficiency always divides (conservative when braking)."""
        tm = tau_joint / (self.r * self.eta)
        tm[:, :3] += self.Jr * self.r[:3] * qdd[:, :3]                   # stepper rotor inertia (servo: inside the MJCF)
        return tm, self.r * qd

    def pullout_ratio(self, tm, wm):
        po = self.hold[:3] * np.clip(1.0 - np.abs(wm[:, :3]) / self.w0, 1e-9, None)
        return np.abs(tm[:, :3]) / po


def peaks(x):
    return np.abs(x).max(axis=0)


def main():
    os.makedirs(C.OUT, exist_ok=True)
    C.generate_mjcf()
    full, red = C.load_arm(); d = red.createData(); dfull = full.createData()
    vmax, amax = C.limits(); mot = C.motors()
    sys.path.insert(0, C.TOOLS)
    import arm_model as AM                                            # KDL-URDF model: V6 cross-check and ASSUMED rotor/friction values
    act = Actuators(mot, AM.ROTOR_J)
    fric = np.array([0.0, AM.TAU_FRICTION["shoulder"], AM.TAU_FRICTION["elbow"], AM.TAU_FRICTION["pitch"]])
    targets = C.load_targets()
    res = dict(meta=dict(date=datetime.date.today().isoformat(), pinocchio=pin.__version__, mjcf=os.path.relpath(C.MJCF, C.WS),
                         mjcf_sha256=C.sha256(C.MJCF), generator_args=C.GEN_ARGS,
                         git=subprocess.run(["git", "-C", C.WS, "rev-parse", "--short", "HEAD"], capture_output=True, text=True).stdout.strip(),
                         home=C.HOME.tolist(), reach_T=C.REACH_T, dt=C.DT, slope_deg=C.SLOPE_DEG, joints=C.ARM, units=C.UNIT,
                         vmax=vmax.tolist(), amax=amax.tolist(), damping=red.damping.tolist(), armature=red.armature.tolist(),
                         link_mass=[float(red.inertias[j].mass) for j in range(1, red.njoints)],
                         actuator=dict(r=act.r.tolist(), eta=act.eta.tolist(), rated=act.rated.tolist(), holding=act.hold.tolist(),
                                       rotor_J=AM.ROTOR_J, pullout_zero_speed=act.w0, coulomb_assumed=fric.tolist())),
               checks={}, targets=[])

    # ---- V0 kinematics: MJCF tcp at q_cut vs the target set's cut point
    e0 = [float(np.linalg.norm(C.frame_in_footprint(red, d, np.array(t["q_cut"]), "tcp") - np.array(t["cut"]))) for t in targets]
    res["checks"]["V0"] = dict(name="MJCF tcp at q_cut = target cut point", max=max(e0), tol=TOL["V0"], unit="m", passed=max(e0) <= TOL["V0"])

    # ---- reach moves (RULES §2) and per-target dynamics
    store = dict(t=[], q=[], qd=[], qdd=[], tau=[], tau_m=[], util=[], idx=[0])
    aba_err = 0.0; peak_samples = []
    for i, t in enumerate(targets):
        qc = np.array(t["q_cut"]); dq = qc - C.HOME
        Tmin, tv, ta = C.t_min(dq, vmax, amax)
        T = max(C.REACH_T, Tmin)
        lim = None if Tmin <= C.REACH_T else (C.SHORT[int(np.argmax(np.maximum(tv, ta)))], "velocity" if tv.max() >= ta.max() else "acceleration")
        tt, q, qd, qdd = C.quintic(C.HOME, qc, T)
        tau, inert, cor, grav = rnea_parts(red, d, q, qd, qdd)
        damp = red.damping * qd
        for k in range(0, len(q), 5):                                 # V3a: ABA(RNEA(a)) = a
            aba_err = max(aba_err, float(np.abs(pin.aba(red, d, q[k], qd[k], tau[k]) - qdd[k]).max()))
        # 5 deg slope, worst downhill direction per joint
        B = gravity_basis(red, d, q); base = tau - grav
        slope_pk = np.zeros(4); slope_phi = np.zeros(4); slope_tau = {}
        for phi in PHIS:
            ts = base + np.einsum("nai,a->ni", B, C.slope_gravity(phi)); slope_tau[phi] = ts
            pk = peaks(ts + damp)
            better = pk > slope_pk; slope_pk[better] = pk[better]; slope_phi[better] = phi
        tm, wm = act.motor(tau + damp, qd, qdd)
        tm_s = np.max([np.abs(act.motor(slope_tau[p] + damp, qd, qdd)[0]) for p in PHIS], axis=0)
        tm_f = np.abs(tm) + fric / (act.r * act.eta) * (np.abs(qd) > 1e-9)
        util = np.abs(tm) / act.rated
        po = act.pullout_ratio(tm, wm)
        k_pk = np.abs(tau + damp).argmax(axis=0)
        share = {nm: (np.sqrt((x**2).mean(axis=0))).tolist() for nm, x in (("inertial", inert), ("coriolis", cor), ("gravity", grav), ("damping", damp))}
        res["targets"].append(dict(
            id=i, T=T, T_min=Tmin, limited_by=lim, dq=dq.tolist(), q_cut=qc.tolist(),
            peak_tau=peaks(tau + damp).tolist(), peak_tau_rigid=peaks(tau).tolist(), rms_tau=np.sqrt(((tau + damp)**2).mean(axis=0)).tolist(),
            peak_tau_slope=slope_pk.tolist(), worst_phi_deg=np.degrees(slope_phi).tolist(),
            peak_motor=peaks(tm).tolist(), peak_motor_slope=tm_s.max(axis=0).tolist(), peak_motor_with_coulomb=tm_f.max(axis=0).tolist(),
            util=peaks(util).tolist(), util_slope=(tm_s.max(axis=0) / act.rated).tolist(),
            util_with_coulomb=(tm_f.max(axis=0) / act.rated).tolist(),
            pullout_ratio=po.max(axis=0).tolist(), peak_motor_rpm=(peaks(wm) * 60 / (2 * math.pi)).tolist(),
            peak_qd=peaks(qd).tolist(), peak_qdd=peaks(qdd).tolist(), t_at_peak=tt[k_pk].tolist(), rms_share=share))
        for j in range(4):
            peak_samples.append((q[k_pk[j]], qd[k_pk[j]], qdd[k_pk[j]]))
        for key, v in (("t", tt), ("q", q), ("qd", qd), ("qdd", qdd), ("tau", tau + damp), ("tau_m", tm), ("util", util)):
            store[key].append(v)
        store["idx"].append(store["idx"][-1] + len(tt))
    Ts = np.array([r["T"] for r in res["targets"]])
    res["timing"] = dict(mean=float(Ts.mean()), std=float(Ts.std()), min=float(Ts.min()), max=float(Ts.max()),
                         extended=[dict(id=r["id"], T=r["T"], limited_by=r["limited_by"]) for r in res["targets"] if r["T"] > C.REACH_T + 1e-12],
                         passed=bool(Ts.mean() <= C.REACH_T + 1e-9))
    # Amendment A1 (2026-11-29, AFTER results): "average 4 s" policy T_i = max(T_min,i, x), x set so that mean(T_i) = 4 s.
    # The original policy (T_i >= 4 s) and its verdict stay in res["timing"].
    Tmins = np.array([r["T_min"] for r in res["targets"]])
    polB = dict(feasible=bool(Tmins.mean() <= C.REACH_T + 1e-12), floor=None)
    if polB["feasible"]:
        lo_, hi_ = 0.0, C.REACH_T
        for _ in range(80):
            x = 0.5 * (lo_ + hi_)
            if np.maximum(Tmins, x).mean() < C.REACH_T:
                lo_ = x
            else:
                hi_ = x
        TB = np.maximum(Tmins, hi_); pk, ut, us = [], [], []
        for i, t in enumerate(targets):
            tt, q, qd, qdd = C.quintic(C.HOME, np.array(t["q_cut"]), float(TB[i]))
            tau = np.array([pin.rnea(red, d, q[k], qd[k], qdd[k]) for k in range(len(q))]); damp = red.damping * qd
            g = np.array([pin.computeGeneralizedGravity(red, d, q[k]) for k in range(len(q))])
            B = gravity_basis(red, d, q)
            slope_tm = [np.abs(act.motor(tau - g + np.einsum("nai,a->ni", B, C.slope_gravity(p)) + damp, qd, qdd)[0]).max(0) for p in PHIS]
            tms = np.max(slope_tm, axis=0)                            # worst downhill direction per joint
            tm, _ = act.motor(tau + damp, qd, qdd)
            pk.append(peaks(tau + damp)); ut.append(peaks(tm) / act.rated); us.append(tms / act.rated)
        pk, ut, us = np.array(pk), np.array(ut), np.array(us)
        polB.update(floor=float(hi_), T=TB.tolist(), mean=float(TB.mean()), std=float(TB.std()), min=float(TB.min()), max=float(TB.max()),
                    n_below_4=int((TB < C.REACH_T - 1e-9).sum()), peak_tau_max=pk.max(0).tolist(), util_max=ut.max(0).tolist(),
                    util_slope_max=us.max(0).tolist(), n_over_rule=(np.maximum(ut, us) > 1.0).sum(0).tolist(),
                    passed=bool(TB.mean() <= C.REACH_T + 1e-9))
    res["timing_A1"] = polB
    res["checks"]["V3a"] = dict(name="ABA(q, qd, RNEA(q, qd, qdd)) = qdd on all trajectories", max=aba_err, tol=TOL["V3a"], unit="rad/s^2 (m/s^2)", passed=aba_err <= TOL["V3a"])

    # ---- fixed-duration sweep (RULES §2) and rotor-inertia sensitivity (RULES §7)
    sweep = {}
    for T in SWEEP_T:
        pk, ut = [], []
        for t in targets:
            tt, q, qd, qdd = C.quintic(C.HOME, np.array(t["q_cut"]), T, dt=0.002)
            tau = np.array([pin.rnea(red, d, q[k], qd[k], qdd[k]) for k in range(len(q))]) + red.damping * qd
            tm, _ = act.motor(tau, qd, qdd); pk.append(peaks(tau)); ut.append(peaks(tm) / act.rated)
        pk, ut = np.array(pk), np.array(ut)
        sweep[str(T)] = dict(peak_tau_max=pk.max(0).tolist(), peak_tau_mean=pk.mean(0).tolist(), util_max=ut.max(0).tolist(),
                             util_mean=ut.mean(0).tolist(), n_over_rule=(ut > 1.0).sum(0).tolist(),
                             v_over=int(sum(np.any(C.QUINTIC_VPEAK * np.abs(np.array(t["q_cut"]) - C.HOME) / T > vmax) for t in targets)),
                             a_over=int(sum(np.any(C.QUINTIC_APEAK * np.abs(np.array(t["q_cut"]) - C.HOME) / T**2 > amax) for t in targets)))
    res["sweep"] = sweep
    sens = {}; TAUc, QDc, QDDc = (np.concatenate(store[k]) for k in ("tau", "qd", "qdd"))
    for f in (0.5, 1.0, 2.0):
        a2 = Actuators(mot, AM.ROTOR_J * f); u = []
        for i, t in enumerate(targets):
            a, b = store["idx"][i], store["idx"][i + 1]
            tm, _ = a2.motor(TAUc[a:b], QDc[a:b], QDDc[a:b])
            u.append(peaks(tm) / a2.rated)
        u = np.array(u); sens[str(f)] = dict(util_max=u.max(0).tolist(), n_over_rule=(u > 1.0).sum(0).tolist())
    res["sens_rotor"] = sens

    # ---- CRBA over the joint space (M depends only on elbow and pitch for this arm: lift and shoulder axes are vertical)
    els = np.linspace(red.lowerPositionLimit[2], red.upperPositionLimit[2], 101)
    pis = np.linspace(red.lowerPositionLimit[3], red.upperPositionLimit[3], 21)
    Mg = np.zeros((len(els), len(pis), 4, 4)); eig = np.zeros((len(els), len(pis), 4))
    for a, qe in enumerate(els):
        for b, qp in enumerate(pis):
            M = pin.crba(red, d, np.array([0.2, 0.0, qe, qp])); M = np.triu(M) + np.triu(M, 1).T
            Mg[a, b] = M; eig[a, b] = np.linalg.eigvalsh(M)
    dsh, delb = Mg[:, :, 1, 1], Mg[:, :, 2, 2]
    cpl = np.abs(Mg[:, :, 1, 2]) / np.sqrt(dsh * delb)
    shoulder_dep = float(np.abs(pin.crba(red, d, np.array([0.1, 1.0, 0.7, 0.3])) - pin.crba(red, d, np.array([0.3, -0.5, 0.7, 0.3]))).max())
    res["mass_matrix"] = dict(elbow_grid=els.tolist(), pitch_grid=pis.tolist(),
                              d_shoulder=[float(dsh.min()), float(dsh.max())], d_elbow=[float(delb.min()), float(delb.max())],
                              d_lift=[float(Mg[:, :, 0, 0].min()), float(Mg[:, :, 0, 0].max())], d_pitch=[float(Mg[:, :, 3, 3].min()), float(Mg[:, :, 3, 3].max())],
                              coupling_sh_el=[float(cpl.min()), float(cpl.max())], eig=[float(eig.min()), float(eig.max())],
                              d_shoulder_vs_elbow=dsh[:, len(pis) // 2].tolist(), d_elbow_vs_elbow=delb[:, len(pis) // 2].tolist(),
                              coupling_vs_elbow=cpl[:, len(pis) // 2].tolist(), dependence_on_lift_and_shoulder=shoulder_dep,
                              rotor_reflected=float(AM.ROTOR_J * act.r[1]**2),
                              home=pin.crba(red, d, C.HOME).tolist())

    # ---- V1/V2/V3b/V4/V5/V6 on random samples + trajectory peaks
    rng = np.random.default_rng(C.SEED)
    lo, hi = red.lowerPositionLimit, red.upperPositionLimit
    Q = np.vstack([rng.uniform(lo, hi, (N_RANDOM, 4))] + [p[0][None] for p in peak_samples])
    V = np.vstack([rng.uniform(-vmax, vmax, (N_RANDOM, 4))] + [p[1][None] for p in peak_samples])
    A = np.vstack([rng.uniform(-3 * amax, 3 * amax, (N_RANDOM, 4))] + [p[2][None] for p in peak_samples])
    effort = np.array([261.4, 1.482, 1.482, 1.18])                    # MJCF actuatorfrcrange of the arm joints (random applied torques)
    TAU = rng.uniform(-effort, effort, (len(Q), 4))
    tp = np.array([pin.rnea(red, d, Q[k], V[k], A[k]) for k in range(len(Q))])
    Mp = np.array([(lambda M: np.triu(M) + np.triu(M, 1).T)(pin.crba(red, d, Q[k])) for k in range(len(Q))])
    qddp = np.array([pin.aba(red, d, Q[k], V[k], TAU[k]) for k in range(len(Q))])
    # V4: reduced vs full model
    iq = [full.joints[full.getJointId(n)].idx_q for n in C.ARM]; iv = [full.joints[full.getJointId(n)].idx_v for n in C.ARM]
    v4 = 0.0
    for k in range(0, len(Q), 10):
        qf = pin.neutral(full); qf[iq] = Q[k]; vf = np.zeros(full.nv); vf[iv] = V[k]; af = np.zeros(full.nv); af[iv] = A[k]
        v4 = max(v4, float(np.abs(pin.rnea(full, dfull, qf, vf, af)[iv] - tp[k]).max()))
    res["checks"]["V4"] = dict(name="reduced 4-joint model = full 19-joint MJCF model (RNEA)", max=v4, tol=TOL["V4"], unit="N m / N", passed=v4 <= TOL["V4"])
    smp = os.path.join(C.MODEL_DIR, "samples.npz"); np.savez(smp, Q=Q, V=V, A=A, TAU=TAU)

    def mujoco(model_xml, tag):
        out = os.path.join(C.MODEL_DIR, f"mujoco_{tag}.npz")
        env = {k: v for k, v in os.environ.items() if k not in ("PYTHONPATH", "LD_LIBRARY_PATH")}
        r = subprocess.run([VENV_PY, os.path.join(C.HERE, "mujoco_check.py"), model_xml, smp, out], capture_output=True, text=True, env=env)
        if r.returncode != 0:
            raise RuntimeError(r.stdout + r.stderr)
        return np.load(out)
    mj = mujoco(C.MJCF, "ref")
    dt_ = np.abs(mj["tau"] - tp); dM = np.abs(mj["M"] - Mp); dq_ = np.abs(mj["qdd"] - qddp)
    res["meta"]["mujoco"] = str(mj["mujoco_version"])
    res["checks"]["V1"] = dict(name="Pinocchio RNEA = MuJoCo mj_inverse", max=float(dt_.max()), per_joint=dt_.max(0).tolist(), tol=TOL["V1"], unit="N m / N", n=len(Q), passed=float(dt_.max()) <= TOL["V1"])
    res["checks"]["V2"] = dict(name="Pinocchio CRBA = MuJoCo mj_fullM (arm block)", max=float(dM.max()), tol=TOL["V2"], unit="kg m^2 / kg", n=len(Q), passed=float(dM.max()) <= TOL["V2"])
    res["checks"]["V3b"] = dict(name="Pinocchio ABA = MuJoCo arm-block forward dynamics", max=float(dq_.max()), tol=TOL["V3b"], unit="rad/s^2 (m/s^2)", n=len(Q), passed=float(dq_.max()) <= TOL["V3b"])
    # V5 positive control: elbow link (arm_link2) mass +1 % must FAIL V1
    tree = ET.parse(C.MJCF)
    body = next(b for b in tree.iter("body") if b.get("name") == "arm_link2"); inert = body.find("inertial")
    m0 = float(inert.get("mass")); inert.set("mass", repr(m0 * 1.01))
    pc_xml = os.path.join(C.MODEL_DIR, "positive_control_elbow_mass_plus1pct.xml"); tree.write(pc_xml)
    pc = mujoco(pc_xml, "posctrl"); dpc = np.abs(pc["tau"] - tp)
    res["checks"]["V5"] = dict(name="positive control: elbow link mass +1 % must fail V1", max=float(dpc.max()), per_joint=dpc.max(0).tolist(),
                               tol=TOL["V1"], unit="N m / N", detected=bool(dpc[:, 1:3].max() > TOL["V1"]), passed=bool(dpc[:, 1:3].max() > TOL["V1"]),
                               elbow_link_mass=m0)
    # V6 cross-model (reported): KDL on the URDF
    tk = np.array([AM.inverse_dynamics(Q[k], V[k], A[k], (0.0, 0.0, -9.81)) for k in range(len(Q))])
    d6 = np.abs(tk - tp); scale = np.abs(tp).max(0)
    res["checks"]["V6"] = dict(name="Pinocchio-MJCF vs KDL-URDF RNEA (reported, no rule)", max_abs=d6.max(0).tolist(),
                               max_rel_to_peak=(d6.max(0) / scale).tolist(), unit="N m / N", n=len(Q), passed=None)
    res["all_valid"] = all(c["passed"] for k, c in res["checks"].items() if c["passed"] is not None)

    json.dump(res, open(os.path.join(C.OUT, "results.json"), "w"), indent=1)
    np.savez_compressed(os.path.join(C.OUT, "trajectories.npz"), idx=np.array(store["idx"]),
                        **{k: np.concatenate(v) for k, v in store.items() if k != "idx"}, joints=np.array(C.ARM),
                        T=Ts, ids=np.arange(len(targets)))
    print(json.dumps({k: (c["max"] if "max" in c else c["max_abs"], c["passed"]) for k, c in res["checks"].items()}, indent=0))
    print("timing", res["timing"]["mean"], "extended", len(res["timing"]["extended"]), "all_valid", res["all_valid"])


if __name__ == "__main__":
    main()
