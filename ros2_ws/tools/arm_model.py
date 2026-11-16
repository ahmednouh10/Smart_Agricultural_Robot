#!/usr/bin/env python3
"""Mathematical model and motor sizing of the 4-DOF arm (lift + shoulder yaw + elbow yaw + wrist pitch) and the shear.

Rigid-body inverse dynamics (recursive Newton-Euler, PyKDL) on the URDF generated from the CAD (masses, centres of mass,
inertias, joint frames), evaluated over the whole joint space at the design speeds and accelerations, with
  * gravity on level ground, on the 5° slope (any direction) and with the base accelerating (pseudo-gravity),
  * an external contact force at the tool centre point,
then the drive trains (lead screw, belts, servos) and the motor checks. Inputs that are assumptions are marked ASSUMED.

    source /opt/ros/humble/setup.bash && python3 tools/arm_model.py      # prints the results, writes arm_results.json
"""
import itertools
import json
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np
import PyKDL as K

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(WS, "sim_results", "arm_sizing"); os.makedirs(OUT, exist_ok=True)
g = 9.81

# ---------------------------------------------------------------- design motion (ASSUMED; the spreadsheet's cycle time, row 31, is empty)
# Joint speed and acceleration limits = the MoveIt limits (joint_limits.yaml), lift reduced to 0.04 m/s (300 rpm on the T8
# 8 mm screw). Sizing uses ALL joints at their limits at the same time (an envelope: conservative).
MOTION = dict(lift=dict(v=0.04, a=0.10), shoulder=dict(v=1.5, a=2.0), elbow=dict(v=1.5, a=2.0), pitch=dict(v=2.0, a=3.0))
SHEAR_CLOSE = dict(angle=math.radians(10), time=0.15)          # close the 10° jaw opening in 0.15 s (ASSUMED)

# ---------------------------------------------------------------- loads
SLOPE = 5.0                    # deg, greenhouse ramp (student)
A_BASE = 0.4                   # m/s², base start-up acceleration (math model)
F_TCP = 2.0                    # N, design contact force on the tool (brushing foliage, stalk alignment push) (ASSUMED)
F_TCP_PROBE = 10.0             # N, the earlier V4 push: reported as a robustness case, not used for sizing
F_CUT = dict(nominal=32.8, high=66.3)   # N per jaw: tomato pedicel 4 mm (Agronomy 14:2274, 2024); branch at the stem
                                        # junction (Sun et al., Agriculture 14:2281, 2024). The simulation assumed 20 N.
R_CUT = 0.028                  # m, cut point 28 mm ahead of the blade pivots (leaf-cut tests)
ETA_SHEAR = 0.9                # gear coupling of the two blades (ASSUMED)

# ---------------------------------------------------------------- drive trains (CAD / student assumptions, data checklist rows 26-28)
LIFT = dict(lead=0.008, d=0.008, mu=0.15, thread_half_angle=15.0,   # T8 x 8 mm (4-start), steel/brass nut, ACME 30°
            guide_mu=0.10, guide_span=0.08)                         # guide friction coefficient and bearing span (ASSUMED)
BELT = dict(ratio=3.0, eta=0.95)                                   # 20:60 GT2 belt (ASSUMED, checklist row 28)
TAU_FRICTION = dict(shoulder=0.05, elbow=0.05, pitch=0.02)         # N m Coulomb friction at the joint (bearings, ASSUMED)
ROTOR_J = 5.4e-6               # kg m², NEMA 17 40 mm rotor inertia (typical catalogue value, ASSUMED)

# ---------------------------------------------------------------- sizing rules
RULE = dict(stepper=0.5,       # required torque <= 50 % of holding torque (open loop: no feedback, pull-out falls with speed)
            stepper_rpm=300,   # and motor speed <= 300 rpm (pull-out curves of these store motors are not published)
            servo_cont=0.5,    # servo continuous (holding) torque <= 50 % of stall
            servo_peak=0.8)    # servo peak torque <= 80 % of stall

# ---------------------------------------------------------------- candidate motors (Egyptian stores, read 2026-11-13; see the report)
STEPPERS = {
    "17HS4401 (NEMA 17, 40 mm)": dict(hold=0.40, amps=1.7, price=450, store="RAM", stock="out of stock"),
    "42HS40 (NEMA 17, 40 mm) + M8 lead screw": dict(hold=0.41, amps=1.7, price=590, store="Makers", stock="in stock"),
    "17HS8401 (NEMA 17, 48 mm)": dict(hold=0.52, amps=1.7, price=500, store="Ampere Electronics (17HS8401S)", stock="in stock (329)"),
    "57HZ76-13 (NEMA 23, 76 mm)": dict(hold=1.3, amps=3.0, price=1750, store="RAM", stock="not available"),
}
SERVOS = {   # stall torque [N m] at the voltage used, speed [s/60°]
    "MG996R": dict(stall=1.08, volt=6.0, speed=0.14, amps=2.5, price=195, store="RAM", stock="not available"),
    "MG995": dict(stall=1.18, volt=6.0, speed=0.16, amps=None, price=180, store="Makers", stock="in stock"),
    "FS5115M (15.5 kg cm)": dict(stall=1.52, volt=6.0, speed=None, amps=None, price=950, store="RAM", stock="in stock"),
    "FT5325M (25 kg cm)": dict(stall=2.45, volt=None, speed=None, amps=None, price=1750, store="RAM", stock="out of stock"),
    "FT5835M (35.5 kg cm @ 7.4 V)": dict(stall=3.48, volt=7.4, speed=0.192, amps=3.9, price=2100, store="RAM", stock="not available"),
    "FT995M-C002 (95 kg cm, 12 V)": dict(stall=9.32, volt=12.0, speed=None, amps=None, price=4950, store="RAM", stock="in stock"),
}


# ---------------------------------------------------------------- URDF -> KDL chain
def urdf_root():
    desc = subprocess.run(["ros2", "pkg", "prefix", "greenhouse_robot_description"], capture_output=True, text=True).stdout.strip()
    x = subprocess.run(["xacro", os.path.join(desc, "share", "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro"),
                        "sim_mode:=mock"], capture_output=True, text=True, check=True).stdout
    return ET.fromstring(x)


def _vec(s): return [float(v) for v in (s or "0 0 0").split()]


def _frame(origin):
    xyz = _vec(origin.get("xyz")) if origin is not None else [0, 0, 0]
    rpy = _vec(origin.get("rpy")) if origin is not None else [0, 0, 0]
    return K.Frame(K.Rotation.RPY(*rpy), K.Vector(*xyz))


def _inertia(link):
    i = link.find("inertial")
    if i is None: return K.RigidBodyInertia()
    m = float(i.find("mass").get("value")); o = _frame(i.find("origin")); I = i.find("inertia")
    Ic = K.RotationalInertia(*(float(I.get(k)) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz")))
    return o * K.RigidBodyInertia(m, K.Vector(0, 0, 0), Ic)        # inertia at the CoM frame, moved to the link frame


def build_chain():
    """base_link -> lift -> shoulder -> elbow -> wrist pitch -> tcp. The blades (shear) are lumped into the wrist."""
    r = urdf_root(); J = {j.get("name"): j for j in r.findall("joint")}; L = {l.get("name"): l for l in r.findall("link")}
    chain = K.Chain(); masses = {}
    for jn, typ in (("lift_joint", K.Joint.TransAxis), ("shoulder_joint", K.Joint.RotAxis), ("elbow_joint", K.Joint.RotAxis),
                    ("wrist_pitch_joint", K.Joint.RotAxis)):
        j = J[jn]; F = _frame(j.find("origin")); ax = K.Vector(*_vec(j.find("axis").get("xyz")))
        child = j.find("child").get("link"); I = _inertia(L[child])
        if child == "wrist_link":                                     # add the two blades (fixed at q = 0)
            for b in ("right_blade_joint", "left_blade_joint"):
                I = I + _frame(J[b].find("origin")) * _inertia(L[J[b].find("child").get("link")])
        masses[child] = I.getMass()
        chain.addSegment(K.Segment(child, K.Joint(jn, F.p, F.M * ax, typ), F, I))
    tcp = _frame(J["tcp_joint"].find("origin"))
    chain.addSegment(K.Segment("tcp", K.Joint("tcp_fixed", K.Joint.Fixed), tcp, K.RigidBodyInertia()))
    limits = {jn: (float(J[jn].find("limit").get("lower")), float(J[jn].find("limit").get("upper"))) for jn in
              ("lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint")}
    return chain, masses, limits


CHAIN, MASSES, LIMITS = build_chain()
NJ = CHAIN.getNrOfJoints()


def _arr(v):
    a = K.JntArray(NJ)
    for k, x in enumerate(v): a[k] = float(x)
    return a


def fk_tcp(q):
    f = K.Frame(); K.ChainFkSolverPos_recursive(CHAIN).JntToCart(_arr(q), f)
    return f


def inverse_dynamics(q, qd, qdd, gvec, f_tcp_world=(0, 0, 0)):
    """Joint efforts [lift N, shoulder N m, elbow N m, pitch N m] by recursive Newton-Euler.
    gvec: gravity acceleration in the base frame (base acceleration a enters as -a). f_tcp_world: force applied BY the
    environment ON the tool at the TCP, in the base frame."""
    solver = K.ChainIdSolver_RNE(CHAIN, K.Vector(*gvec))
    wr = [K.Wrench() for _ in range(CHAIN.getNrOfSegments())]
    if any(f_tcp_world):
        R = fk_tcp(q).M
        # KDL f_ext = wrench the SEGMENT EXERTS on the environment, in the segment frame at its origin (= TCP)
        wr[CHAIN.getNrOfSegments() - 1] = K.Wrench(R.Inverse() * K.Vector(*(-v for v in f_tcp_world)), K.Vector(0, 0, 0))
    tau = K.JntArray(NJ)
    rc = solver.CartToJnt(_arr(q), _arr(qd), _arr(qdd), wr, tau)
    assert rc >= 0, rc
    return np.array([tau[k] for k in range(NJ)])


def gravity_vectors():
    """Level ground, the 5° slope tilted in 8 directions, and the base accelerating forward/backward on the slope."""
    out = {"level": (0, 0, -g)}
    th = math.radians(SLOPE)
    for k in range(8):
        a = k * math.pi / 4
        out[f"slope {SLOPE:.0f}° dir {int(math.degrees(a))}°"] = (g * math.sin(th) * math.cos(a), g * math.sin(th) * math.sin(a), -g * math.cos(th))
    for s in (1, -1):
        out[f"slope + base accel {'+' if s > 0 else '-'}x"] = (-s * A_BASE + s * g * math.sin(th), 0, -g * math.cos(th))
    return out


GRID = dict(q2=np.linspace(*LIMITS["shoulder_joint"], 9), q3=np.linspace(*LIMITS["elbow_joint"], 11), q4=np.linspace(*LIMITS["wrist_pitch_joint"], 9))


def envelope():
    """Largest |effort| per joint over the joint grid, for each load case:
       static_level  : q' = q'' = 0, level ground (pure gravity holding)
       static_worst  : q' = q'' = 0, worst of slope / base acceleration
       dynamic       : all joints at +-v_max and +-a_max together, worst of level / slope
       contact       : static, level + 10 N at the TCP in +-x, +-y, +-z"""
    V = np.array([MOTION["lift"]["v"], MOTION["shoulder"]["v"], MOTION["elbow"]["v"], MOTION["pitch"]["v"]])
    A = np.array([MOTION["lift"]["a"], MOTION["shoulder"]["a"], MOTION["elbow"]["a"], MOTION["pitch"]["a"]])
    gv = gravity_vectors(); res = {k: np.zeros(NJ) for k in ("static_level", "static_worst", "dynamic", "contact", "inertia_only", "lever")}
    arg = {k: [None] * NJ for k in res}
    signs = list(itertools.product((1, -1), repeat=NJ))
    tcp_f = [(s * F_TCP, 0, 0) for s in (1, -1)] + [(0, s * F_TCP, 0) for s in (1, -1)] + [(0, 0, s * F_TCP) for s in (1, -1)]
    unit_f = [tuple(v / F_TCP for v in f) for f in tcp_f]
    def keep(case, tau, q):
        for j in range(NJ):
            if abs(tau[j]) > res[case][j]: res[case][j] = abs(tau[j]); arg[case][j] = [round(float(x), 3) for x in q]
    for q2, q3, q4 in itertools.product(GRID["q2"], GRID["q3"], GRID["q4"]):
        q = (0.2, q2, q3, q4); z = (0, 0, 0, 0)
        keep("static_level", inverse_dynamics(q, z, z, gv["level"]), q)
        for gvec in gv.values(): keep("static_worst", inverse_dynamics(q, z, z, gvec), q)
        for f in tcp_f: keep("contact", inverse_dynamics(q, z, z, gv["level"], f), q)
        for f in unit_f: keep("lever", inverse_dynamics(q, z, z, (0, 0, 0), f), q)      # effort per newton at the TCP
        for sv in signs[::3]:                                   # velocity sign patterns (subset: speeds)
            for sa in signs:                                    # all acceleration sign patterns
                qd, qdd = tuple(np.array(sv) * V), tuple(np.array(sa) * A)
                keep("inertia_only", inverse_dynamics(q, qd, qdd, (0, 0, 0)), q)
                for gk in ("level", f"slope {SLOPE:.0f}° dir 0°", f"slope {SLOPE:.0f}° dir 90°", f"slope {SLOPE:.0f}° dir 180°", f"slope {SLOPE:.0f}° dir 270°"):
                    keep("dynamic", inverse_dynamics(q, qd, qdd, gv[gk]), q)
    return res, arg


# ---------------------------------------------------------------- drive trains
def lead_screw(F):
    """Motor torque to raise / to hold a load F on the lift screw, efficiency, self-locking (power screw, ACME thread)."""
    lead, d, mu = LIFT["lead"], LIFT["d"], LIFT["mu"]
    dm = d - lead / 4 if lead < d else d * 0.875                 # mean diameter estimate (T8: ~7 mm)
    lam = math.atan(lead / (math.pi * dm)); phi = math.atan(mu / math.cos(math.radians(LIFT["thread_half_angle"])))
    T_raise = F * dm / 2 * math.tan(lam + phi)
    T_hold = F * dm / 2 * math.tan(lam - phi)                    # > 0: the load back-drives the screw (not self-locking)
    return dict(T_raise=T_raise, T_hold=T_hold, eta=math.tan(lam) / math.tan(lam + phi), lam=math.degrees(lam), phi=math.degrees(phi),
                self_locking=lam <= phi, dm=dm)


def guide_friction():
    """Friction of the lift carriage guide: the cantilevered arm's moment M is reacted by two bearing points a span s apart."""
    M = 0.0
    for name, m in MASSES.items():
        M += m * g * 0.25 if name != "lift_link" else 0.0       # ASSUMED lever 0.25 m (arm half-stretched); refined below
    return M


def lift_requirements(env):
    F_dyn = env["dynamic"][0]                                     # N: weight + inertia of the lifted mass, worst slope
    m_lift = sum(MASSES.values())
    # cantilever moment at the carriage for the most stretched arm (arm along the CoM lever)
    lever = max(abs(fk_tcp((0.2, 0, 0, 0)).p.x() - 0.0337), 0.1) * 0.5      # ~ half of the reach from the lift axis
    M = m_lift * g * lever
    F_guide = 2 * LIFT["guide_mu"] * M / LIFT["guide_span"]
    F = F_dyn + F_guide
    s = lead_screw(F)
    rpm = MOTION["lift"]["v"] / LIFT["lead"] * 60
    return dict(m_lift=m_lift, F_dyn=F_dyn, M_cantilever=M, F_guide=F_guide, F_total=F, rpm=rpm, **s,
                T_motor=s["T_raise"] + ROTOR_J * MOTION["lift"]["a"] / LIFT["lead"] * 2 * math.pi)


RATIOS = (3.0, 4.0, 5.0, 6.0, 9.0, 10.0, 15.0)                # 20:60, 20:80, 20:100 belts; two-stage 9:1; planetary 10:1, 15:1


def motor_torque_at_ratio(tau_joint, name, i, eta=None):
    eta = eta if eta is not None else BELT["eta"]
    return tau_joint / (i * eta) + ROTOR_J * MOTION[name]["a"] * i


def yaw_requirements(env, j):
    """Shoulder (j=1) / elbow (j=2). Design joint torque = worst dynamic (all joints at their limits, any slope) + Coulomb
    friction + design contact force F_TCP at the worst lever. Motor torque through a belt/gear of ratio i."""
    name = ("", "shoulder", "elbow")[j]
    tau = {k: env[k][j] for k in ("static_level", "static_worst", "dynamic", "contact", "inertia_only", "lever")}
    tau_design = tau["dynamic"] + TAU_FRICTION[name] + F_TCP * tau["lever"]
    sweep = {i: dict(T_motor=motor_torque_at_ratio(tau_design, name, i), rpm=MOTION[name]["v"] * i * 60 / (2 * math.pi)) for i in RATIOS}
    i0 = BELT["ratio"]
    return dict(tau=tau, tau_design=tau_design, T_motor=sweep[i0]["T_motor"], rpm=sweep[i0]["rpm"], sweep=sweep,
                T_hold_motor=(tau["static_worst"] + TAU_FRICTION[name]) / (i0 * BELT["eta"]))


def contact_capacity(env, j, hold, i, eta=None):
    """Largest TCP force [N] the joint can resist without the stepper exceeding 50 % of its holding torque, while the arm
    also carries its worst slope load (static)."""
    eta = eta if eta is not None else BELT["eta"]
    name = ("", "shoulder", "elbow")[j]
    tau_allow = RULE["stepper"] * hold * i * eta - env["static_worst"][j] - TAU_FRICTION[name]
    return max(tau_allow, 0.0) / env["lever"][j]


def pitch_requirements(env):
    tau = {k: env[k][3] for k in ("static_level", "static_worst", "dynamic", "contact", "inertia_only", "lever")}
    hold = tau["static_worst"] + TAU_FRICTION["pitch"]
    peak = max(tau["dynamic"], tau["contact"]) + TAU_FRICTION["pitch"]          # contact = gravity + F_TCP (static)
    speed_needed = (math.pi / 3) / MOTION["pitch"]["v"]           # s per 60°
    return dict(tau=tau, hold=hold, peak=peak, s_per_60=speed_needed)


SHEAR_RATIOS = (1.0, 2.0, 3.0, 4.0, 5.0)


def shear_requirements():
    """One servo drives both blades through a gear (ratio i, servo turns per blade turn, efficiency ETA_SHEAR)."""
    out = {k: 2 * F * R_CUT for k, F in F_CUT.items()}           # blade-side torque, both jaws [N m]
    out["s_per_60_needed"] = SHEAR_CLOSE["time"] / SHEAR_CLOSE["angle"] * math.radians(60)   # servo speed needed at i = 1
    out["servo_torque"] = {k: {i: out[k] / (i * ETA_SHEAR) for i in SHEAR_RATIOS} for k in F_CUT}
    return out


def check_stepper(T_req, rpm, m):
    return dict(pct_hold=100 * T_req / m["hold"], ok=T_req <= RULE["stepper"] * m["hold"] and rpm <= RULE["stepper_rpm"])


def check_servo(hold, peak, m):
    return dict(pct_cont=100 * hold / m["stall"], pct_peak=100 * peak / m["stall"],
                ok=hold <= RULE["servo_cont"] * m["stall"] and peak <= RULE["servo_peak"] * m["stall"])


# ---------------------------------------------------------------- final selection with the CAD's transmissions (no design change)
FINAL = dict(lift="17HS8401 (NEMA 17, 48 mm)", shoulder="17HS8401 (NEMA 17, 48 mm)", elbow="17HS8401 (NEMA 17, 48 mm)",
             pitch="MG995", shear="FT5835M (35.5 kg cm @ 7.4 V)", shear_in_stock="FS5115M (15.5 kg cm)")


def cut_capacity(m):
    """Largest cutting force per jaw [N] a direct-drive servo gives: at 80 % of stall, and at stall."""
    k = ETA_SHEAR / (2 * R_CUT)
    return dict(F_80=RULE["servo_peak"] * m["stall"] * k, F_stall=m["stall"] * k)


def final_selection(env, sh, el, pi, lift):
    out = {}
    for n, j, x in (("shoulder", 1, sh), ("elbow", 2, el)):
        m = STEPPERS[FINAL[n]]; tau_motion = x["tau"]["dynamic"] + TAU_FRICTION[n]
        T_motion = motor_torque_at_ratio(tau_motion, n, BELT["ratio"])
        out[n] = dict(motor=FINAL[n], T_motion=T_motion, pct_motion=100 * T_motion / m["hold"], ok_motion=T_motion <= RULE["stepper"] * m["hold"],
                      T_design=x["sweep"][BELT["ratio"]]["T_motor"], pct_design=100 * x["sweep"][BELT["ratio"]]["T_motor"] / m["hold"],
                      capacity=contact_capacity(env, j, m["hold"], BELT["ratio"]), rpm=x["sweep"][BELT["ratio"]]["rpm"],
                      capacity_folded=None)
    m = STEPPERS[FINAL["lift"]]; out["lift"] = dict(motor=FINAL["lift"], pct=100 * lift["T_motor"] / m["hold"], pct_hold=100 * max(lift["T_hold"], 0) / m["hold"])
    m = SERVOS[FINAL["pitch"]]; out["pitch"] = dict(motor=FINAL["pitch"], **check_servo(pi["hold"], pi["peak"], m))
    out["shear"] = {k: dict(**cut_capacity(SERVOS[k]), price=SERVOS[k]["price"], stock=SERVOS[k]["stock"]) for k in SERVOS}
    return out


def run():
    env, arg = envelope()
    lift = lift_requirements(env); sh = yaw_requirements(env, 1); el = yaw_requirements(env, 2)
    pi = pitch_requirements(env); shear = shear_requirements()
    checks = {"lift": {k: check_stepper(lift["T_motor"], lift["rpm"], m) for k, m in STEPPERS.items()},
              "lift_hold": {k: dict(pct_hold=100 * max(lift["T_hold"], 0) / m["hold"]) for k, m in STEPPERS.items()},
              "shoulder": {k: {i: check_stepper(v["T_motor"], v["rpm"], m) for i, v in sh["sweep"].items()} for k, m in STEPPERS.items()},
              "elbow": {k: {i: check_stepper(v["T_motor"], v["rpm"], m) for i, v in el["sweep"].items()} for k, m in STEPPERS.items()},
              "shoulder_capacity": {k: {i: contact_capacity(env, 1, m["hold"], i) for i in RATIOS} for k, m in STEPPERS.items()},
              "elbow_capacity": {k: {i: contact_capacity(env, 2, m["hold"], i) for i in RATIOS} for k, m in STEPPERS.items()},
              "pitch": {k: check_servo(pi["hold"], pi["peak"], m) for k, m in SERVOS.items()},
              "shear": {f: {k: {i: dict(**check_servo(0.0, shear["servo_torque"][f][i], m),
                                         speed_ok=(m["speed"] is None) or (m["speed"] * i <= shear["s_per_60_needed"]))
                               for i in SHEAR_RATIOS} for k, m in SERVOS.items()} for f in F_CUT}}
    final = final_selection(env, sh, el, pi, lift)
    p0 = fk_tcp((0.0, 0, 0, 0)).p; p1 = fk_tcp((LIMITS["lift_joint"][1], 0, 0, 0)).p
    res = dict(masses=MASSES, motion=MOTION, envelope={k: v.tolist() for k, v in env.items()}, argmax=arg,
               lift=lift, shoulder=sh, elbow=el, pitch=pi, shear=shear, checks=checks, final=final,
               reach=dict(stretched_x=p0.x(), z_low=p0.z(), z_high=p1.z()))
    json.dump(res, open(os.path.join(OUT, "arm_results.json"), "w"), indent=1, default=float)
    return res


if __name__ == "__main__":
    R = run()
    print("masses", {k: round(v, 3) for k, v in R["masses"].items()}, "lifted", round(R["lift"]["m_lift"], 3))
    for k, v in R["envelope"].items(): print(f"{k:13s}", [round(x, 3) for x in v])
    L = R["lift"]; print(f"lift: F_dyn {L['F_dyn']:.1f} N, guide {L['F_guide']:.1f} N, total {L['F_total']:.1f} N; screw eta {L['eta']:.2f}, "
                         f"lambda {L['lam']:.1f} phi {L['phi']:.1f} self-locking {L['self_locking']}; T_raise {L['T_raise']:.3f}, T_hold(backdrive) {L['T_hold']:.3f}, motor {L['T_motor']:.3f} N m at {L['rpm']:.0f} rpm")
    for n in ("shoulder", "elbow"):
        x = R[n]; print(f"{n}: tau {({k: round(v, 3) for k, v in x['tau'].items()})}, design {x['tau_design']:.3f}")
        for i, v in x["sweep"].items(): print(f"   ratio {i:g}: motor {v['T_motor']:.3f} N m at {v['rpm']:.0f} rpm")
    x = R["pitch"]; print(f"pitch: tau {({k: round(v, 3) for k, v in x['tau'].items()})}, hold {x['hold']:.3f}, peak {x['peak']:.3f}, needs {x['s_per_60']:.2f} s/60°")
    print("shear", {k: (round(v, 3) if isinstance(v, float) else {f: {i: round(t, 3) for i, t in d.items()} for f, d in v.items()}) for k, v in R["shear"].items()})
    print("FINAL", json.dumps(R["final"], default=lambda v: round(float(v), 3)))
    def rnd(x): return {a: rnd(b) for a, b in x.items()} if isinstance(x, dict) else (round(x, 2) if isinstance(x, float) else x)
    for part, c in R["checks"].items(): print(part, rnd(c))
