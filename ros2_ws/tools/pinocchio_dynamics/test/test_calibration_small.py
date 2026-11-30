"""Task 3 (cut-cycle check): transit DLS calibration (plan section 10 recipe at 0.4 m/s) - small smoke test."""
import math

import numpy as np

import calibrate_transit_dls as CT
import common as C
import dls_track as D


def test_calibration_set_is_reachable_straight_transits():
    s = CT.calibration_set(10, 21)
    assert len(s) == 10 and s == CT.calibration_set(10, 21)
    full, arm = C.load_arm(); data = arm.createData()
    assert len({t["bin"] for t in s}) == 10                       # one per reach bin
    for t in s:
        assert 0.15 <= t["dist"] <= 0.60 and abs(t["start"][3]) < 1e-9 and abs(t["end"][3]) < 1e-9
        assert np.allclose(D.task(arm, data, np.array(t["q0"])), t["start"], atol=1e-9)    # q0 is the line's first waypoint
        assert np.all(np.array(t["q0"]) >= arm.lowerPositionLimit) and np.all(np.array(t["q0"]) <= arm.upperPositionLimit)
        assert np.all(np.array(t["q_end"]) >= arm.lowerPositionLimit) and np.all(np.array(t["q_end"]) <= arm.upperPositionLimit)
        assert np.allclose(D.task(arm, data, np.array(t["q_end"])), t["end"], atol=1e-9)   # end pose is reachable
        assert math.isclose(np.linalg.norm(np.array(t["end"][:3]) - np.array(t["start"][:3])), t["dist"], abs_tol=1e-9)
        assert CT.R_LO <= t["r"] < CT.R_HI


def test_small_calibration_runs_and_selects():
    grid = dict(eps=[0.09, 0.15], lmax=[0.05], K=[10.0])
    r = CT.run(grid, n=10, seed=21, guard=False)
    sel = r["selected"]
    assert set(sel["prm"]) == {"eps", "lmax", "K"} and 0.0 <= sel["success"] <= 1.0
    assert len(r["rows"]) == 2 and r["n"] == 10
    r2 = CT.run(grid, n=10, seed=21, guard=False)
    assert r2["selected"] == sel and r2["rows"] == r["rows"]       # deterministic for the seed
