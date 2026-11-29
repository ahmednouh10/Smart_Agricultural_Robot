#!/usr/bin/env python3
"""Pinocchio arm dynamics from the MJCF (RULES: sim_results/pinocchio_dynamics/RULES.md).

RNEA (required torques), ABA (forward dynamics) and CRBA (inertia matrix) on the arm-sim MJCF, for the 30 cut targets
reached from HOME in an average of 4 s; validity checks V0-V6 against MuJoCo and KDL; actuator check per RULES §5.

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    python3 tools/pinocchio_dynamics/analyze.py          # -> results.json, trajectories.npz, then run report.py
"""
import datetime
import itertools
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
TOL = dict(V0=1e-4, V1=1e-6, V2=1e-9, V3a=1e-8, V3b=1e-6, V4=1e-9, V7=1e-6, V8=1e-9)   # RULES §4 [P]; V7/V8 amendment A2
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

    @classmethod
    def from_results(cls, a):
        """Same mapping built from results.json meta.actuator (the numbers the report used), without motors.yaml/arm_model."""
        obj = cls.__new__(cls); obj.m = None; obj.Jr = float(a["rotor_J"])
        obj.r, obj.eta, obj.rated, obj.hold = (np.array(a[k], dtype=float) for k in ("r", "eta", "rated", "holding"))
        obj.w0 = float(a["pullout_zero_speed"])
        return obj

    def motor_mag(self, tau_mag, qdd):
        """Worst-case motor torque magnitude for a joint-torque magnitude (rotor term added with its own magnitude)."""
        tm = tau_mag / (self.r * self.eta)
        tm[:, :3] += self.Jr * self.r[:3] * np.abs(qdd[:, :3])
        return tm

    def pullout_ratio(self, tm, wm):
        po = self.hold[:3] * np.clip(1.0 - np.abs(wm[:, :3]) / self.w0, 1e-9, None)
        return np.abs(tm[:, :3]) / po


def peaks(x):
    return np.abs(x).max(axis=0)


def tool_terms(model, data, q):
    """Per sample: linear tcp Jacobian in world axes (n x 3 x 4) and the tcp approach axis z (n x 3).
    An environment force f (world, N) acting ON the tool needs the extra joint effort  -J^T f  (RULES amendment A2)."""
    tcp = model.getFrameId("tcp"); n = len(q)
    J = np.zeros((n, 3, model.nv)); z = np.zeros((n, 3))
    for k in range(n):
        J[k] = pin.computeFrameJacobian(model, data, q[k], tcp, pin.LOCAL_WORLD_ALIGNED)[:3]
        pin.updateFramePlacement(model, data, tcp); z[k] = data.oMf[tcp].rotation[:, 2]
    return J, z


def rnea_with_tool_force(model, data, q, v, a, fw):
    """Independent route for check V8: pin.rnea with an external force fw (world) acting on the tool at the tcp."""
    tcp = model.getFrameId("tcp"); pin.framesForwardKinematics(model, data, q)
    p = data.oMf[tcp].translation; jw = model.frames[tcp].parentJoint
    fext = [pin.Force.Zero() for _ in range(model.njoints)]
    fext[jw] = data.oMi[jw].actInv(pin.Force(np.asarray(fw, float), np.cross(p, fw)))
    return pin.rnea(model, data, q, v, a, fext)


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
    store = dict(t=[], q=[], qd=[], qdd=[], tau=[], tau_m=[], util=[], tau_app=[], idx=[0])
    aba_err = 0.0; peak_samples = []
    F_TCP = float(AM.F_TCP)                                           # N, design contact force at the tool (arm_model, ASSUMED)
    F_SWEEP = [0.0, 1.0, 2.0, 5.0, float(AM.F_TCP_PROBE)]             # A2 sensitivity on the ASSUMED tool force
    sensF = {Fk: [] for Fk in F_SWEEP}; v8 = 0.0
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
        # ---- amendment A2 (after results): external force at the tool, as in the accepted sizing (tools/arm_model.py)
        Jl, zt = tool_terms(red, d, q)
        lever = np.abs(Jl).max(axis=1)                                # worst-axis joint effort per newton at the tcp
        tau_app = tau + damp + F_TCP * np.einsum("nij,ni->nj", Jl, zt)  # stalk pushes back along -approach (realistic case)
        des = np.abs(tau + damp) + F_TCP * lever + fric               # design: worst axis + Coulomb (arm_model yaw_requirements)
        des_s = np.max([np.abs(slope_tau[p] + damp) for p in PHIS], axis=0) + F_TCP * lever + fric
        tm_des, tm_des_s = act.motor_mag(des, qdd), act.motor_mag(des_s, qdd)
        tm_app = np.abs(act.motor(tau_app, qd, qdd)[0])
        for Fk in F_SWEEP:
            sensF[Fk].append(peaks(act.motor_mag(np.abs(tau + damp) + Fk * lever + fric, qdd)) / act.rated)
        if i % 3 == 0:                                                # V8: J^T formula vs pin.rnea with fext
            for k in range(0, len(q), 97):
                for e in np.vstack([np.eye(3), -np.eye(3)]):
                    v8 = max(v8, float(np.abs(rnea_with_tool_force(red, d, q[k], qd[k], qdd[k], F_TCP * e) - (tau[k] - F_TCP * Jl[k].T @ e)).max()))
        store["tau_app"].append(tau_app)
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
            peak_qd=peaks(qd).tolist(), peak_qdd=peaks(qdd).tolist(), t_at_peak=tt[k_pk].tolist(), rms_share=share,
            peak_lever=peaks(lever).tolist(), peak_tau_approach=peaks(tau_app).tolist(), util_approach=(peaks(tm_app) / act.rated).tolist(),
            peak_tau_design=peaks(des).tolist(), peak_tau_design_slope=peaks(des_s).tolist(),
            util_design=(peaks(tm_des) / act.rated).tolist(), util_design_slope=(peaks(tm_des_s) / act.rated).tolist(),
            peak_motor_design_slope=peaks(tm_des_s).tolist()))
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
        TB = np.maximum(Tmins, hi_); pk, ut, us, ud, uds = [], [], [], [], []
        for i, t in enumerate(targets):
            tt, q, qd, qdd = C.quintic(C.HOME, np.array(t["q_cut"]), float(TB[i]))
            tau = np.array([pin.rnea(red, d, q[k], qd[k], qdd[k]) for k in range(len(q))]); damp = red.damping * qd
            g = np.array([pin.computeGeneralizedGravity(red, d, q[k]) for k in range(len(q))])
            B = gravity_basis(red, d, q)
            slope_tm = [np.abs(act.motor(tau - g + np.einsum("nai,a->ni", B, C.slope_gravity(p)) + damp, qd, qdd)[0]).max(0) for p in PHIS]
            tms = np.max(slope_tm, axis=0)                            # worst downhill direction per joint
            tm, _ = act.motor(tau + damp, qd, qdd)
            Jl, _z = tool_terms(red, d, q); lev = np.abs(Jl).max(axis=1)
            sl = np.max([np.abs(tau - g + np.einsum("nai,a->ni", B, C.slope_gravity(p)) + damp) for p in PHIS], axis=0)
            ud.append(peaks(act.motor_mag(np.abs(tau + damp) + F_TCP * lev + fric, qdd)) / act.rated)
            uds.append(peaks(act.motor_mag(sl + F_TCP * lev + fric, qdd)) / act.rated)
            pk.append(peaks(tau + damp)); ut.append(peaks(tm) / act.rated); us.append(tms / act.rated)
        pk, ut, us, ud, uds = np.array(pk), np.array(ut), np.array(us), np.array(ud), np.array(uds)
        polB.update(floor=float(hi_), T=TB.tolist(), mean=float(TB.mean()), std=float(TB.std()), min=float(TB.min()), max=float(TB.max()),
                    n_below_4=int((TB < C.REACH_T - 1e-9).sum()), peak_tau_max=pk.max(0).tolist(), util_max=ut.max(0).tolist(),
                    util_slope_max=us.max(0).tolist(), n_over_rule=(np.maximum(ut, us) > 1.0).sum(0).tolist(),
                    util_design_max=ud.max(0).tolist(), util_design_slope_max=uds.max(0).tolist(),
                    n_over_rule_design=(np.maximum(ud, uds) > 1.0).sum(0).tolist(),
                    passed=bool(TB.mean() <= C.REACH_T + 1e-9))
    res["timing_A1"] = polB
    # ---- amendment A2 checks: V8 (tool-force route) and V7 (reproduce the accepted KDL sizing envelope on its own grid)
    res["checks"]["V8"] = dict(name="tool force: -J^T f route = pin.rnea with external force", max=v8, tol=TOL["V8"], unit="N m / N", passed=v8 <= TOL["V8"])
    AR = json.load(open(os.path.join(C.WS, "sim_results", "arm_sizing", "arm_results.json")))
    Vm = np.array([AR["motion"][k]["v"] for k in ("lift", "shoulder", "elbow", "pitch")])
    Am = np.array([AR["motion"][k]["a"] for k in ("lift", "shoulder", "elbow", "pitch")])
    lo, hi = red.lowerPositionLimit, red.upperPositionLimit
    signs = list(itertools.product((1, -1), repeat=4)); g0 = red.gravity.linear.copy()
    env_in, env_ct = np.zeros(4), np.zeros(4)
    for q2, q3, q4 in itertools.product(np.linspace(lo[1], hi[1], 9), np.linspace(lo[2], hi[2], 11), np.linspace(lo[3], hi[3], 9)):
        qg = np.array([0.2, q2, q3, q4]); z4 = np.zeros(4)
        red.gravity.linear = g0
        for e in np.vstack([np.eye(3), -np.eye(3)]):
            env_ct = np.maximum(env_ct, np.abs(rnea_with_tool_force(red, d, qg, z4, z4, F_TCP * e)))
        red.gravity.linear = np.zeros(3)
        for sv in signs[::3]:
            for sa in signs:
                env_in = np.maximum(env_in, np.abs(pin.rnea(red, d, qg, Vm * np.array(sv), Am * np.array(sa))))
    red.gravity.linear = g0
    kin, kct = np.array(AR["envelope"]["inertia_only"]), np.array(AR["envelope"]["contact"])
    rel7 = float(max(np.abs(env_in - kin).max() / np.abs(kin).max(), np.abs(env_ct - kct).max() / np.abs(kct).max()))
    res["checks"]["V7"] = dict(name="reproduce accepted KDL sizing envelope (inertia_only, contact) on arm_model's grid",
                               max=rel7, tol=TOL["V7"], unit="relative", passed=rel7 <= TOL["V7"],
                               pinocchio=dict(inertia_only=env_in.tolist(), contact=env_ct.tolist()),
                               kdl=dict(inertia_only=kin.tolist(), contact=kct.tolist()))
    res["tool_force"] = dict(F_design=F_TCP, F_probe=float(AM.F_TCP_PROBE), coulomb=fric.tolist(),
                             sweep={str(Fk): dict(util_max=np.max(v, axis=0).tolist(), n_over_rule=(np.array(v) > 1.0).sum(0).tolist())
                                    for Fk, v in sensF.items()})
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
