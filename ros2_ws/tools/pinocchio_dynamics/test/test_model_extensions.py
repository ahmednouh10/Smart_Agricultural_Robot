"""Task 1 (cut-cycle check): motor point masses, pose-dependent lift guide friction, phase loads."""
import json
import os

import numpy as np
import pinocchio as pin
import pytest
import yaml

import common as C
from torque_model import ArmTorqueModel

MOTORS = yaml.safe_load(open(os.path.join(C.HERE, "motor_masses.yaml")))["motors"]
G = 9.81


@pytest.fixture(scope="module")
def arm():
    return C.load_arm()[1]


def test_point_masses_add_total_mass(arm):
    items = [dict(joint=m["joint"], mass=m["mass_kg"], com=m["com"]) for m in MOTORS]
    heavy = C.add_point_masses(arm, items)
    added = sum(heavy.inertias[j].mass - arm.inertias[j].mass for j in range(1, arm.njoints))
    assert abs(added - sum(m["mass_kg"] for m in MOTORS)) < 1e-12
    assert abs(added - 0.889) < 1e-12
    assert arm.inertias[1].mass == pytest.approx(0.447)             # the input model is not modified


def test_point_mass_inertia_parallel_axis(arm):
    c = np.array([0.05, -0.03, 0.02]); m = 0.1
    heavy = C.add_point_masses(arm, [dict(joint="elbow_joint", mass=m, com=c)])
    q = np.array([0.25, 0.4, 1.1, -0.2])
    M0 = pin.crba(arm, arm.createData(), q); M0 = np.triu(M0) + np.triu(M0, 1).T
    M1 = pin.crba(heavy, heavy.createData(), q); M1 = np.triu(M1) + np.triu(M1, 1).T
    d = arm.createData(); pin.computeJointJacobians(arm, d, q)
    jid = arm.getJointId("elbow_joint")
    Jj = pin.getJointJacobian(arm, d, jid, pin.ReferenceFrame.LOCAL)
    S = np.array([[0, -c[2], c[1]], [c[2], 0, -c[0]], [-c[1], c[0], 0]])
    Jc = Jj[:3] - S @ Jj[3:]                                         # linear velocity of the point
    assert np.allclose(M1 - M0, m * Jc.T @ Jc, atol=1e-9)


def _lever_sum(model, q):
    d = model.createData(); pin.forwardKinematics(model, d, q)
    axis = d.oMi[1].rotation[:, 2]; o = d.oMi[1].translation
    M = 0.0
    for j in range(1, model.njoints):
        r = d.oMi[j].act(model.inertias[j].lever) - o
        r = r - axis * (axis @ r)
        M += model.inertias[j].mass * G * np.linalg.norm(r)
    return M


def test_guide_friction_formula():
    tm = ArmTorqueModel(masses="spreadsheet+motors", guide_friction=True)
    straight = np.array([0.2, 0.0, 0.0, 0.0]); folded = np.array([0.2, 0.0, np.pi, 0.0])
    fs, ff = tm.guide_friction(straight), tm.guide_friction(folded)
    assert fs > ff > 0
    assert fs == pytest.approx(2 * 0.10 * _lever_sum(tm.model, straight) / 0.08, rel=1e-9)
    assert ff == pytest.approx(2 * 0.10 * _lever_sum(tm.model, folded) / 0.08, rel=1e-9)
    z = np.zeros(4)
    assert tm.sample(straight, z, z, 0.0).tau_case[0] == pytest.approx(abs(tm.sample(straight, z, z, 0.0).tau_motion[0]) + tm.coulomb[0] + fs)


def test_spreadsheet_default_unchanged():
    R = json.load(open(os.path.join(C.OUT, "results.json")))
    tg = R["targets"][11]
    tm = ArmTorqueModel()
    assert tm.masses == "spreadsheet" and tm.use_guide_friction is False
    t, q, qd, qdd = C.quintic(C.HOME, np.array(tg["q_cut"]), tg["T"])
    v = tm.verdict(t, q, qd, qdd, tool_force=tm.F_design)
    assert np.allclose(v.peak_load, tg["util_design"], rtol=1e-6)


def test_phase_labels_and_tool_force_gate():
    tm = ArmTorqueModel()
    q = np.array([0.25, 0.4, 1.1, -0.2]); z = np.zeros(4)
    assert tm.sample(q, z, z, 0.0).phase == "transit"
    assert tm.sample(q, z, z, 2.0, phase="approach").phase == "approach"
    assert np.allclose(tm.sample(q, z, z, -2.0).tau_case, tm.sample(q, z, z, 0.0).tau_case)


def test_motors_raise_lift_load():
    q = np.array([0.2, 0.0, 0.0, 0.0]); z = np.zeros(4)
    a = ArmTorqueModel(masses="spreadsheet", guide_friction=True).sample(q, z, z, 0.0)
    b = ArmTorqueModel(masses="spreadsheet+motors", guide_friction=True).sample(q, z, z, 0.0)
    assert b.tau_case[0] - a.tau_case[0] >= 0.7 * G
