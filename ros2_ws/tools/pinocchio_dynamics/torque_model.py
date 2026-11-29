"""Joint torque and motor load of the arm for one state or a whole trajectory, shared by the MoveIt torque view and the
report: Pinocchio RNEA on the MJCF + MJCF damping, plus the design load case of RULES A2 (tool force F at the worst lever
+ ASSUMED Coulomb friction), mapped to the motors with the numbers stored in results.json."""
import json
import os
from dataclasses import dataclass, field

import numpy as np
import pinocchio as pin

import analyze as AN
import common as C


@dataclass
class Sample:
    tau_motion: np.ndarray          # (4,) RNEA + MJCF damping [N, N m]
    tau_case: np.ndarray            # (4,) magnitude for the active load case: |tau_motion| + F lever + Coulomb
    motor_torque: np.ndarray        # (4,) motor-side torque magnitude [N m]
    motor_speed: np.ndarray         # (4,) motor speed [rad/s]
    load: np.ndarray                # (4,) motor_torque / allowance (1.0 = 50 % of holding / stall)
    load_pullout: np.ndarray        # (3,) stepper torque / pull-out torque at the current speed (PLACEHOLDER curve)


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
    def __init__(self, results_path=os.path.join(C.OUT, "results.json")):
        R = json.load(open(results_path))
        self.full, self.model = C.load_arm(); self.data = self.model.createData()
        self.act = AN.Actuators.from_results(R["meta"]["actuator"])
        self.coulomb = np.array(R["meta"]["actuator"]["coulomb_assumed"], dtype=float)
        self.F_design = float(R["tool_force"]["F_design"])
        self.vmax, _ = C.limits()

    def sample(self, q, qd, qdd, tool_force):
        q, qd, qdd = (np.asarray(x, dtype=float) for x in (q, qd, qdd))
        tau = pin.rnea(self.model, self.data, q, qd, qdd) + self.model.damping * qd
        case = np.abs(tau) + self.coulomb
        if tool_force:
            J, _ = AN.tool_terms(self.model, self.data, q[None, :])
            case = case + tool_force * np.abs(J[0]).max(axis=0)
        tm = self.act.motor_mag(case[None, :], qdd[None, :])[0]
        wm = self.act.r * qd
        po = self.act.hold[:3] * np.clip(1.0 - np.abs(wm[:3]) / self.act.w0, 1e-9, None)
        return Sample(tau_motion=tau, tau_case=case, motor_torque=tm, motor_speed=wm, load=tm / self.act.rated, load_pullout=tm[:3] / po)

    def verdict(self, t, q, qd, qdd, tool_force):
        S = [self.sample(q[k], qd[k], qdd[k], tool_force) for k in range(len(t))]
        peak = np.max([s.load for s in S], axis=0)
        over = [C.SHORT[j] for j in range(4) if not np.isfinite(peak[j]) or peak[j] >= 1.0]   # NaN/inf never reads OK
        return Verdict(duration=float(t[-1] - t[0]), peak_load=peak, peak_load_pullout=np.max([s.load_pullout for s in S], axis=0),
                       peak_tau_case=np.max([s.tau_case for s in S], axis=0),
                       speed_pct=float(100 * np.max(np.abs(qd) / self.vmax)), tool_force=float(tool_force), over=over, ok=not over,
                       q_start=np.array(q[0], dtype=float), q_goal=np.array(q[-1], dtype=float))
