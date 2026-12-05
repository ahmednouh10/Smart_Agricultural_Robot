"""Parity of the commander's port with the offline M3d-cal tool (rules P1-P6, U4 of docs/rnd/2026-12-05/PHASE2_TESTS_M.md)."""
import json
import math
import os

import numpy as np
import pytest

from greenhouse_arm_commander import m3d_cal
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.kinematics import ARM
from conftest import SIM, PKG, MOVEIT_CFG

TOL_LIVE = 1e-9
TOL_REC_T, TOL_REC = 1e-9, 1e-6


def max_diff(a, b):
    a, b = np.asarray(a, float), np.asarray(b, float)
    assert a.shape == b.shape, f"shape {a.shape} != {b.shape}"
    return float(np.abs(a - b).max()) if a.size else 0.0


@pytest.fixture(scope="session")
def targets():
    return json.load(open(os.path.join(SIM, "stage_b", "b2_plan.json")))["targets"]


@pytest.fixture(scope="session")
def tool_vs_port_targets(kin, cart, prm, targets, tool_modules):
    """Per target: (tool traj, tool info, port traj, port info)."""
    RC = tool_modules["RC"]
    out = []
    for t in targets:
        a = dict(q=np.array(t["q_pre"]), p=np.array(t["pre"]), c=np.array(t["cut"]), th=t["pitch"])
        tt, ti = RC.dls_line(a["q"], a["p"], a["c"], a["th"], prm)
        pt, pi = m3d_cal.dls_line(kin, cart, a["q"], a["p"], a["c"], a["th"], prm)
        out.append((tt, ti, pt, pi))
    return out


def test_P1_port_equals_live_tool_30_targets(tool_vs_port_targets):
    worst = 0.0
    for tt, ti, pt, pi in tool_vs_port_targets:
        for k in "TQVA":
            worst = max(worst, max_diff(tt[k], pt[k]))
        worst = max(worst, abs(ti["lambda_max_used"] - pi["lambda_max_used"]), abs(ti["duration_nominal"] - pi["duration_nominal"]))
    print(f"\nP1 targets={len(tool_vs_port_targets)} max abs diff = {worst:.3e}")
    assert len(tool_vs_port_targets) == 30
    assert worst <= TOL_LIVE


@pytest.fixture(scope="session")
def calibration_run(kin, cart, prm, calib, tool_modules, limits):
    RC, CD = tool_modules["RC"], tool_modules["CD"]
    apps = calib["apps"]
    _, tool_res = CD.evaluate((prm, apps))                      # the tool's own ok flags (calibrate_dls.evaluate)
    vmax, amax = limits
    worst, mine_ok = 0.0, []
    for a in apps:
        q, p, c, th = np.array(a["q_pre"]), np.array(a["pre"]), np.array(a["cut"]), a["pitch"]
        tt, ti = RC.dls_line(q, p, c, th, prm)
        pt, pi = m3d_cal.dls_line(kin, cart, q, p, c, th, prm)
        for k in "TQVA":
            worst = max(worst, max_diff(tt[k], pt[k]))
        ok, _, _ = m3d_cal.line_ok(kin, pt, p, c, th, vmax, amax)
        mine_ok.append(bool(ok))
    return dict(worst=worst, mine_ok=mine_ok, tool_ok=[bool(r["ok"]) for r in tool_res], n=len(apps))


def test_P2_port_equals_live_tool_calibration_set(calibration_run, calib):
    r = calibration_run
    n_ok = sum(r["mine_ok"])
    expect = round(calib["selected"]["success"] * calib["n"])
    print(f"\nP2 n={r['n']} max abs diff = {r['worst']:.3e}; accepted by line_ok = {n_ok}; recorded success x n = {expect}; "
          f"tool evaluate() accepted = {sum(r['tool_ok'])}; flag mismatches = {sum(a != b for a, b in zip(r['mine_ok'], r['tool_ok']))}")
    assert r["n"] == 300 == calib["n"]
    assert r["worst"] <= TOL_LIVE
    assert n_ok == expect
    assert r["mine_ok"] == r["tool_ok"]


def test_P3_port_equals_recorded_M3d_cal_output(kin, cart, prm, targets):
    rec = json.load(open(os.path.join(SIM, "comparison", "compare.json")))["M3d-cal"]["S1"]
    assert len(rec) == len(targets) == 30
    wT = wQ = wm = 0.0
    for t, r in zip(targets, rec):
        ap = r["approach"]
        pt, pi = m3d_cal.dls_line(kin, cart, np.array(t["q_pre"]), np.array(t["pre"]), np.array(t["cut"]), t["pitch"], prm)
        met = m3d_cal.line_metrics(kin, pt["Q"], np.array(t["pre"]), np.array(t["cut"]), t["pitch"])
        tr = ap["traj"]
        wT = max(wT, max_diff(tr["T"], pt["T"]))
        wQ = max(wQ, max_diff(tr["Q"], pt["Q"]), max_diff(tr["V"], pt["V"]), max_diff(tr["A"], pt["A"]))
        wm = max(wm, abs(ap["line_dev_mm"] - met["line_dev_mm"]), abs(ap["end_pos_err_mm"] - met["end_pos_err_mm"]),
                 abs(ap["end_pitch_err_deg"] - met["end_pitch_err_deg"]), abs(ap["lambda_max_used"] - pi["lambda_max_used"]),
                 abs(ap["duration_nominal"] - pi["duration_nominal"]))
    print(f"\nP3 targets=30 max |dT| = {wT:.3e}, max |dQ,dV,dA| = {wQ:.3e}, max |d scalar metric| = {wm:.3e}")
    assert wT <= TOL_REC_T and wQ <= TOL_REC and wm <= TOL_REC


def test_P4_kinematics_equal_tool(kin, tool_modules):
    RC, MP = tool_modules["RC"], tool_modules["MP"]
    ik = RC.C.IK
    rng = np.random.default_rng(7)
    lo, hi = ik.limits[:, 0], ik.limits[:, 1]
    d_fk = d_task = d_j = d_sol = 0.0
    for q in lo + (hi - lo) * rng.random((2000, 4)):
        p1, R1 = ik.fk(q)
        p2, R2 = kin.fk(q)
        d_fk = max(d_fk, float(np.abs(p1 - p2).max()), float(np.abs(R1 - R2).max()))
        d_task = max(d_task, float(np.abs(MP.task(q) - kin.task(q)).max()))
        d_j = max(d_j, float(np.abs(MP.J4(q) - kin.J4(q)).max()))
    n_sol = 0
    for q in lo + (hi - lo) * rng.random((2000, 4)):
        p, _ = ik.fk(q)
        s1, s2 = ik.solve(p, q[3]), kin.solve(p, q[3])
        assert len(s1) == len(s2)
        for a, b in zip(s1, s2):
            n_sol += 1
            assert a["branch"] == b["branch"]
            d_sol = max(d_sol, float(np.abs(a["q"] - b["q"]).max()), abs(a["sin_phi"] - b["sin_phi"]))
    assert np.allclose(ik.limits, kin.limits) and np.allclose(ik.shoulder_xy, kin.shoulder_xy) and np.allclose(RC.C.BF_BL, kin.bf_bl)
    print(f"\nP4 FK {d_fk:.2e}, task {d_task:.2e}, J4 {d_j:.2e}, IK solutions {n_sol} max diff {d_sol:.2e}")
    assert d_fk <= 1e-12 and d_task <= 1e-12 and d_sol <= 1e-12 and d_j <= 1e-9


def test_P5_selected_params_file_equals_calibration(calib):
    mine = P.load_dls_selected(os.path.join(PKG, "config", "dls_selected.json"))
    print("\nP5", mine, calib["selected"]["prm"])
    assert mine == calib["selected"]["prm"]


def test_P6_pilz_accel_ratio_equals_recorded_singularity_results(kin, cart, limits, targets):
    res = json.load(open(os.path.join(SIM, "singularity", "results.json")))["targets"]
    _, amax = limits
    worst = 0.0
    for t, r in zip(targets, res):
        q = np.array(t["q_cut"])
        u = np.array(t["cut"]) - np.array(t["pre"])
        u /= np.linalg.norm(u)
        ratio, joint = m3d_cal.pilz_accel_ratio(kin, cart, amax, q, q, u)
        assert joint == r["acc_joint"], (joint, r["acc_joint"])
        worst = max(worst, abs(ratio - r["acc_ratio"]) / r["acc_ratio"])
    print(f"\nP6 30 targets, max relative difference of the ratio = {worst:.2e}")
    assert worst <= 1e-6


def test_U4_acceptance_rule_agrees_with_tool_and_bad_line_rejected(kin, cart, prm, limits, targets, tool_modules):
    """Amended rule (PHASE2_TESTS_M.md, 2026-12-05 amendment 2): my line_ok verdict equals calibrate_dls.evaluate's flag for each of the
    30 recorded lines; the number accepted is reported; a line with the time axis halved is rejected for speed/acceleration."""
    vmax, amax = limits
    CD = tool_modules["CD"]
    rec = json.load(open(os.path.join(SIM, "comparison", "compare.json")))["M3d-cal"]["S1"]
    apps = [dict(q_pre=t["q_pre"], pre=t["pre"], cut=t["cut"], pitch=t["pitch"], r=0.0) for t in targets]
    _, tool_res = CD.evaluate((prm, apps))
    mine, reasons = [], []
    for t, r in zip(targets, rec):
        tr = {k: np.array(v) for k, v in r["approach"]["traj"].items()}
        ok, _, failed = m3d_cal.line_ok(kin, tr, np.array(t["pre"]), np.array(t["cut"]), t["pitch"], vmax, amax)
        mine.append(bool(ok))
        if not ok:
            reasons.append(failed)
    tool = [bool(x["ok"]) for x in tool_res]
    t0 = targets[0]
    tr = {k: np.array(v) for k, v in rec[0]["approach"]["traj"].items()}
    fast = dict(T=tr["T"] / 2, Q=tr["Q"], V=tr["V"] * 2, A=tr["A"] * 4)
    ok, _, failed = m3d_cal.line_ok(kin, fast, np.array(t0["pre"]), np.array(t0["cut"]), t0["pitch"], vmax, amax)
    print(f"\nU4 accepted by line_ok {sum(mine)}/30, by the tool's evaluate {sum(tool)}/30, mismatches {sum(a != b for a, b in zip(mine, tool))}; "
          f"not accepted: {reasons}; doubled-speed rejected for: {failed}")
    assert mine == tool
    assert not ok and any("speed" in f or "acceleration" in f for f in failed)
