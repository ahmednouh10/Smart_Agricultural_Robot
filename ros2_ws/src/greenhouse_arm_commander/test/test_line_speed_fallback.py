"""The cut line is tried slower only when the unchanged acceptance rule rejects it (live run cam_smoke6, 2026-12-16)."""
import os

import numpy as np

from greenhouse_arm_commander import m3d_cal as M
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.kinematics import ArmKinematics

CFG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "config", "dls_selected.json")
CART = dict(max_trans_vel=0.10, max_trans_acc=0.20)          # pilz_cartesian_limits.yaml
V, A = np.array([0.04, 1.5, 1.5, 2.0]), np.array([0.10, 2.0, 2.0, 3.0])


def line(urdf_xml, q0, **kw):
    kin, q0, prm = ArmKinematics(urdf_xml), np.array(q0), P.load_dls_selected(CFG)
    p, R = kin.fk(q0)
    a = (p + kin.bf_bl, p + 0.03 * R[:, 2] + kin.bf_bl, float(kin.task(q0)[3]))
    r = M.dls_line_checked(kin, CART, q0, *a, prm, lambda t: M.retime_to_limits(t, V, A), V, A, **kw)
    full = M.retime_to_limits(M.dls_line(kin, CART, q0, *a, prm)[0], V, A)[0]
    return r, full, M.line_ok(kin, r[0], *a, V, A)


def test_accepted_line_is_unchanged(urdf_xml):
    (tr, _, speed, ok, _), full, _ = line(urdf_xml, [0.25, -0.3, 1.6, 1.0472])
    assert ok and speed == 1.0
    assert np.array_equal(tr["Q"], full["Q"]) and np.array_equal(tr["T"], full["T"])


def test_line_rejected_live_passes_slower_with_the_same_rule(urdf_xml):
    q = [0.28891, 0.91216, 0.89703, 1.04711]
    (_, _, speed, ok, failed), _, _ = line(urdf_xml, q, speeds=(1.0,))
    assert not ok and "line deviation 1.14 mm" in failed
    (_, _, speed, ok, _), _, (ok2, det, _) = line(urdf_xml, q)
    assert ok and ok2 and speed == 0.5 and det["line_dev_mm"] <= 1.0 and det["v_ratio"] <= 1.01 and det["a_ratio"] <= 1.01


def test_positive_control_a_bad_line_is_still_refused(urdf_xml):
    (_, _, _, ok, failed), _, _ = line(urdf_xml, [0.18, 0.98, 0.67, 1.0472])
    assert not ok and failed
