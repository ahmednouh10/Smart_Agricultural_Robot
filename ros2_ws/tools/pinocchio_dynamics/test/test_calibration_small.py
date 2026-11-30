"""Task 3 (cut-cycle check): transit DLS calibration (plan section 10 recipe at 0.4 m/s) - small smoke test."""
import json
import math

import numpy as np
import pytest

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


# ---------------------------------------------------------------------------------------------- thermal guard (fail closed)
def _fake(reads):
    it = iter(reads); sleeps = []
    return (lambda: next(it)), (lambda s: sleeps.append(s)), sleeps


def test_guard_aborts_when_sensor_missing_at_start():
    read, sleep, sleeps = _fake([None])
    with pytest.raises(CT.SensorError):
        CT.thermal_guard(log=lambda m: None, read=read, sleep=sleep, first=True)
    msgs = []
    assert CT.thermal_guard(log=msgs.append, read=_fake([None])[0], sleep=sleep, first=True, allow_no_sensor=True) == 0.0
    assert any("WARNING" in m for m in msgs)                  # explicit override only, and it warns


def test_guard_pauses_when_hot_and_resumes_when_cool():
    read, sleep, sleeps = _fake([90.0, 80.0, 72.0, 69.0])
    paused = CT.thermal_guard(log=lambda m: None, read=read, sleep=sleep)
    assert len(sleeps) == 3                                   # slept until the read at <= 70 C
    assert paused >= 0.0
    read, sleep, sleeps = _fake([60.0])
    CT.thermal_guard(log=lambda m: None, read=read, sleep=sleep)
    assert sleeps == []                                       # cool: no pause


def test_guard_pauses_conservatively_when_sensor_drops_out_later():
    msgs = []
    read, sleep, sleeps = _fake([None, None, 60.0])
    CT.thermal_guard(log=msgs.append, read=read, sleep=sleep)
    assert len(sleeps) == 2 and any("WARNING" in m for m in msgs)       # retried, did not continue as if cool
    read, sleep, sleeps = _fake([None] * 5)
    with pytest.raises(CT.SensorError):
        CT.thermal_guard(log=lambda m: None, read=read, sleep=sleep, max_missing=3)


def test_peak_temperature_is_none_without_any_reading():
    with CT.TempMonitor(period=0.01, read=lambda: None) as mon:
        pass
    assert mon.peak is None


# ---------------------------------------------------------------------------------------------- sampling note
def test_sampling_note_in_run_output_and_patch_keeps_other_keys(tmp_path):
    r = CT.run(dict(eps=[0.09], lmax=[0.05], K=[10.0]), n=10, seed=21, guard=False)
    assert r["sampling"] == CT.SAMPLING_NOTE and "MoveIt" in CT.SAMPLING_NOTE and "elbow" in CT.SAMPLING_NOTE
    p = tmp_path / "c.json"
    old = {k: v for k, v in r.items() if k != "sampling"}
    json.dump(old, open(p, "w"), indent=1)
    CT.patch_sampling_note(str(p))
    new = json.load(open(p))
    assert new["sampling"] == CT.SAMPLING_NOTE and {k: v for k, v in new.items() if k != "sampling"} == old


# ---------------------------------------------------------------------------------------------- final fix wave: wait for a cool CPU before a heavy run
def test_wait_cool_waits_until_cool_before_starting():
    read, sleep, sleeps = _fake([80.0, 74.0, 69.0])
    CT.wait_cool(log=lambda m: None, read=read, sleep=sleep)
    assert len(sleeps) == 2                                   # 80 and 74 C are above the 70 C start limit (below the 85 C pause limit!)
    read, sleep, sleeps = _fake([60.0])
    CT.wait_cool(log=lambda m: None, read=read, sleep=sleep)
    assert sleeps == []


def test_wait_cool_fails_closed_without_sensor():
    read, sleep, sleeps = _fake([None])
    with pytest.raises(CT.SensorError):
        CT.wait_cool(log=lambda m: None, read=read, sleep=sleep)
    read, sleep, sleeps = _fake([None] * 5)
    with pytest.raises(CT.SensorError):
        CT.wait_cool(log=lambda m: None, read=read, sleep=sleep, max_missing=3)     # later unreadable: still bounded, then abort
    read, sleep, sleeps = _fake([80.0, None, None, None, None])
    with pytest.raises(CT.SensorError):
        CT.wait_cool(log=lambda m: None, read=read, sleep=sleep, max_missing=2)
    assert CT.wait_cool(log=lambda m: None, read=_fake([None])[0], sleep=sleep, allow_no_sensor=True) == 0.0


def test_run_waits_cool_first_and_uses_two_processes_by_default(monkeypatch):
    import inspect
    assert inspect.signature(CT.run).parameters["procs"].default == 2
    class Stop(Exception):
        pass
    def boom(*a, **k):
        raise Stop()
    monkeypatch.setattr(CT, "wait_cool", boom)
    with pytest.raises(Stop):
        CT.run(dict(eps=[0.09], lmax=[0.05], K=[10.0]), n=2, seed=21, guard=True)     # the wait happens before the pool is started
