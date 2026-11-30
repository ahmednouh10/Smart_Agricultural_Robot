"""Joint torque and motor load of the arm for one state or a whole trajectory, shared by the MoveIt torque view and the
report: Pinocchio RNEA on the MJCF + MJCF damping, plus the design load case of RULES A2 (tool force F at the worst lever
+ ASSUMED Coulomb friction), mapped to the motors with the numbers stored in results.json."""
import json
import os
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin
import yaml

import analyze as AN
import common as C

MOTOR_MASSES = os.path.join(C.HERE, "motor_masses.yaml")
G = 9.81
GUIDE_MU, GUIDE_SPAN = 0.10, 0.08         # lift carriage guide: friction coefficient and bearing span [m] (ASSUMED, = tools/arm_model.py LIFT)
# bottom-up / spreadsheet mass ratios per arm link (ros2_ws/MASS_AND_DRIVETRAIN.md section 3); "bottom_up" divides mass and inertia by them
BOTTOM_UP_RATIO = {"lift_joint": 0.486, "shoulder_joint": 0.877, "elbow_joint": 0.565, "wrist_pitch_joint": 1.382}
MASS_MODES = ("spreadsheet", "spreadsheet+motors", "bottom_up")


@dataclass
class Sample:
    tau_motion: np.ndarray          # (4,) RNEA + MJCF damping [N, N m]
    tau_case: np.ndarray            # (4,) magnitude for the active load case: |tau_motion| + F lever + Coulomb
    motor_torque: np.ndarray        # (4,) motor-side torque magnitude [N m]
    motor_speed: np.ndarray         # (4,) motor speed [rad/s]
    load: np.ndarray                # (4,) motor_torque / allowance (1.0 = 50 % of holding / stall)
    load_pullout: np.ndarray        # (3,) stepper torque / pull-out torque at the current speed (PLACEHOLDER curve)
    phase: str = "transit"          # label only: "transit" or "approach"


@dataclass
class Verdict:
    duration: float
    peak_load: np.ndarray
    peak_load_pullout: np.ndarray
    peak_tau_case: np.ndarray
    speed_pct: float
    tool_force: float
    over: list = field(default_factory=list)
    ok: bool = True
    q_start: np.ndarray = None      # (4,) first and last state: identifies the motion in the session log
    q_goal: np.ndarray = None


class ArmTorqueModel:
    def __init__(self, results_path=os.path.join(C.OUT, "results.json"), masses="spreadsheet", guide_friction=False):
        """masses: "spreadsheet" (MJCF as is), "spreadsheet+motors" (+ motor_masses.yaml point masses) or "bottom_up" (link masses
        and inertias scaled to the bottom-up estimate, no motor point masses). guide_friction: add the lift guide friction
        force [N] to the lift entry of tau_case (False reproduces results.json)."""
        if masses not in MASS_MODES:
            raise ValueError(f"masses must be one of {MASS_MODES}, got {masses!r}")
        R = json.load(open(results_path))
        self.full, model = C.load_arm()
        if masses == "spreadsheet+motors":
            items = [dict(joint=m["joint"], mass=m["mass_kg"], com=m["com"]) for m in yaml.safe_load(open(MOTOR_MASSES))["motors"]]
            model = C.add_point_masses(model, items)
        elif masses == "bottom_up":
            model = pin.Model(model)
            for name, ratio in BOTTOM_UP_RATIO.items():
                j = model.getJointId(name); I = model.inertias[j]
                model.inertias[j] = pin.Inertia(I.mass / ratio, I.lever, I.inertia / ratio)
        self.model = model; self.data = self.model.createData()
        self.masses = masses; self.use_guide_friction = bool(guide_friction)
        self.act = AN.Actuators.from_results(R["meta"]["actuator"])
        self.coulomb = np.array(R["meta"]["actuator"]["coulomb_assumed"], dtype=float)
        self.F_design = float(R["tool_force"]["F_design"])
        self.vmax, _ = C.limits()

    def guide_friction(self, q):
        """Friction force [N] of the lift carriage guide at pose q: 2 mu M / span, M = sum over the bodies the lift carries (lift
        link, arm links, wrist incl. blades, motor point masses) of m g x horizontal distance of the body COM from the lift axis."""
        q = np.asarray(q, dtype=float)
        pin.forwardKinematics(self.model, self.data, q)
        axis = self.data.oMi[1].rotation[:, 2]; origin = self.data.oMi[1].translation
        M = 0.0
        for j in range(1, self.model.njoints):
            r = self.data.oMi[j].act(self.model.inertias[j].lever) - origin
            M += self.model.inertias[j].mass * G * np.linalg.norm(r - axis * (axis @ r))
        return 2.0 * GUIDE_MU * M / GUIDE_SPAN

    def sample(self, q, qd, qdd, tool_force, phase="transit"):
        q, qd, qdd = (np.asarray(x, dtype=float) for x in (q, qd, qdd))
        tau = pin.rnea(self.model, self.data, q, qd, qdd) + self.model.damping * qd
        case = np.abs(tau) + self.coulomb
        if self.use_guide_friction:
            case[0] += self.guide_friction(q)
        if tool_force > 0:
            J, _ = AN.tool_terms(self.model, self.data, q[None, :])
            case = case + tool_force * np.abs(J[0]).max(axis=0)
        tm = self.act.motor_mag(case[None, :], qdd[None, :])[0]
        wm = self.act.r * qd
        po = self.act.hold[:3] * np.clip(1.0 - np.abs(wm[:3]) / self.act.w0, 1e-9, None)
        return Sample(tau_motion=tau, tau_case=case, motor_torque=tm, motor_speed=wm, load=tm / self.act.rated, load_pullout=tm[:3] / po,
                      phase=phase)

    def verdict(self, t, q, qd, qdd, tool_force):
        S = [self.sample(q[k], qd[k], qdd[k], tool_force) for k in range(len(t))]
        peak = np.max([s.load for s in S], axis=0)
        over = [C.SHORT[j] for j in range(4) if not np.isfinite(peak[j]) or peak[j] >= 1.0]   # NaN/inf never reads OK
        return Verdict(duration=float(t[-1] - t[0]), peak_load=peak, peak_load_pullout=np.max([s.load_pullout for s in S], axis=0),
                       peak_tau_case=np.max([s.tau_case for s in S], axis=0),
                       speed_pct=float(100 * np.max(np.abs(qd) / self.vmax)), tool_force=float(tool_force), over=over, ok=not over,
                       q_start=np.array(q[0], dtype=float), q_goal=np.array(q[-1], dtype=float))
