"""Pass rules E1-E6, P1-P4, O1-O6 of docs/rnd/2026-12-05/PHASE2_TESTS_S.md (pure logic, no ROS graph)."""
import math

import numpy as np
import pytest

from fakes_s import make_R
from greenhouse_arm_commander.align_core import ExitCriterion, PLaw, error_in_tcp, lateral_error, one_shot_correction, pitch_from_axis

MM = 1e-3


# ------------------------------------------------------------------------------------------------------------------------ E: exit criterion
def crit(**kw):
    return ExitCriterion(**{**dict(tol_m=1.2 * MM, n_frames=4, spread_m=0.6 * MM, max_speed_m_s=1 * MM), **kw})


def test_E1_four_frames_needed():
    c = crit()
    for i in range(3):
        assert c.add(1.0 + 0.1 * i, 1.0 * MM, 0.0) == "in"
        assert not c.met
    c.add(1.3, 1.0 * MM, 0.0)
    assert c.met and c.frames_in_tolerance == 4


def test_E2_tolerance_inclusive_and_breaks_streak():
    c = crit()
    for i in range(3):
        c.add(1.0 + 0.1 * i, 1.0 * MM, 0.0)
    assert c.add(1.3, 1.2 * MM, 0.0) == "in" and c.met          # exactly 1.2 mm passes
    c2 = crit()
    for i in range(3):
        c2.add(1.0 + 0.1 * i, 1.0 * MM, 0.0)
    assert c2.add(1.3, 1.2001 * MM, 0.0) == "out"
    assert c2.frames_in_tolerance == 0 and not c2.met


def test_E3_duplicates_old_and_pre_goal_frames_do_not_count():
    c = crit(min_stamp_s=5.0)
    assert c.add(4.9, 0.0, 0.0) == "old"
    assert c.add(5.0, 1.0 * MM, 0.0) == "in"
    assert c.add(5.0, 1.0 * MM, 0.0) == "duplicate"        # same stamp again
    assert c.add(5.05, 1.0 * MM, 0.0) == "in"
    assert c.add(5.02, 1.0 * MM, 0.0) == "duplicate"       # older than the last accepted
    assert c.frames_in_tolerance == 2
    for i in range(2, 4):
        c.add(5.0 + 0.1 * i, 1.0 * MM, 0.0)
    assert c.met


def test_E4_moving_tcp_breaks_streak():
    c = crit()
    for i in range(3):
        c.add(1.0 + 0.1 * i, 0.5 * MM, 0.0)
    assert c.add(1.3, 0.5 * MM, 1.5 * MM) == "moving"      # 1.5 mm/s at the stamp
    assert c.frames_in_tolerance == 0
    assert c.add(1.4, 0.5 * MM, float("nan")) == "moving"  # unknown speed counts as moving
    assert not c.met


def test_E5_spread_and_sliding_window():
    c = crit()
    for i, v in enumerate([0.5, 0.6, 0.7, 1.11]):           # spans 0.61 mm
        c.add(1.0 + 0.1 * i, v * MM, 0.0)
    assert not c.met
    c.add(1.4, 0.8 * MM, 0.0)                                # window [0.6, 0.7, 1.11, 0.8]: 0.51 -> met
    assert c.met
    c = crit()
    for i, v in enumerate([0.5, 0.6, 0.7, 1.1]):             # spans 0.60 mm
        c.add(1.0 + 0.1 * i, v * MM, 0.0)
    assert c.met


def _mc_exit_fraction(true_err_mm, sigma_mm, n_seeds, n_frames_avail, seed0=0):
    """Fraction of runs that exit within n_frames_avail frames; arm still, true lateral error vector of norm true_err_mm."""
    ok = 0
    for s in range(n_seeds):
        rng = np.random.default_rng(seed0 + s)
        c = crit()
        base = np.array([true_err_mm * MM, 0.0])
        for k in range(n_frames_avail):
            e = base + rng.normal(0.0, sigma_mm * MM, 2)
            c.add(1.0 + 0.1 * k, float(np.linalg.norm(e)), 0.0)
            if c.met:
                ok += 1
                break
    return ok / n_seeds


def test_E6_noise_monte_carlo(numbers):
    n = 2000
    f0 = _mc_exit_fraction(0.0, 0.3, n, 10)
    f_edge = _mc_exit_fraction(2.39, 0.3, n, 10)
    numbers["E6_noise_sigma_0p3mm"] = {
        "seeds": n, "frames_available": 10, "exit_fraction_true_0mm": f0, "false_accept_fraction_true_2p39mm": f_edge,
        **{"exit_fraction_true_%smm" % str(t).replace(".", "p"): _mc_exit_fraction(t, 0.3, n, 10) for t in (0.5, 1.0, 1.2)}}
    numbers["E6_sigma_sensitivity_true_0mm"] = {"sigma_%smm" % str(s).replace(".", "p"): _mc_exit_fraction(0.0, s, n, 10) for s in (0.1, 0.3, 0.5)}
    assert f0 >= 0.90
    assert f_edge < 0.01


# ------------------------------------------------------------------------------------------------------------------------ P: control law
def test_P1_cap_slew_and_rampdown():
    law = PLaw(2.0, 0.010, 0.100)
    dt = 1 / 30.0
    prev = law.v.copy()
    for k in range(60):
        v = law.step([0.02, -0.03], dt)                       # error far above the cap
        assert np.linalg.norm(v) <= 0.010 + 1e-12
        assert np.linalg.norm(v - prev) <= 0.100 * dt + 1e-12
        prev = v
    assert np.linalg.norm(prev) == pytest.approx(0.010, abs=1e-9)
    n = 0
    while np.linalg.norm(law.v) > 0 and n < 100:
        v = law.ramp_down(dt)
        assert np.linalg.norm(v - prev) <= 0.100 * dt + 1e-12
        prev = v
        n += 1
    assert n <= math.ceil(0.010 / (0.100 * dt)) + 1
    assert np.linalg.norm(law.v) == 0.0


def test_P4_deadband():
    law = PLaw(2.0, 0.010, 1e9, deadband_m=0.0005)
    assert np.linalg.norm(law.step([0.0003, 0.0003], 0.03)) == 0.0                  # norm 0.42 mm inside
    law.reset()
    v_edge = law.step([0.0005, 0.0], 0.03)
    assert np.linalg.norm(v_edge) == 0.0
    law.reset()
    v_out = law.step([0.0015, 0.0], 0.03)
    assert v_out[0] == pytest.approx(2.0 * (0.0015 - 0.0005))
    law.reset()
    v_eps = law.step([0.0005 + 1e-9, 0.0], 0.03)
    assert np.linalg.norm(v_eps) < 1e-6                                              # continuous at the edge


def simulate_loop(tau_meas, tau_act, seed, sigma=0.3 * MM, K=2.0, e0=4.0 * MM, lag=0.03, frame_hz=10.0, js_stale=0.01, timeout=2.0, dt=0.004,
                  deadband=0.0005, noise=True, tol=1.2 * MM):
    """Closed loop with the REAL PLaw + ExitCriterion. 2-D lateral plant: TCP moves with first-order lag after a pure delay; the camera
    frame (stamp ts, arrives at ts + tau_meas) gives the world-fixed target + noise; error = target_est - TCP(now - js_stale)."""
    rng = np.random.default_rng(seed)
    th = rng.uniform(0, 2 * math.pi)
    target = e0 * np.array([math.cos(th), math.sin(th)])
    n = int(round((timeout + 1.0) / dt))
    tcp = np.zeros((n + 1, 2))
    vcmd = np.zeros((n + 1, 2))
    vlag = np.zeros(2)
    law = PLaw(K, 0.010, 0.100, deadband)
    c = ExitCriterion(tol_m=tol, n_frames=4, spread_m=0.6 * MM, max_speed_m_s=1 * MM)
    next_stamp = rng.uniform(0, 1.0 / frame_hz)
    pending = []                                   # (arrival, stamp, target_est)
    target_est = None
    v_now = np.zeros(2)
    ctl_step = int(round(1 / 30.0 / dt))
    t_exit = None
    idx = lambda t: min(n, max(0, int(round(t / dt))))
    for k in range(n):
        t = k * dt
        if t >= next_stamp:                         # a frame is captured at ``next_stamp``; it will arrive tau_meas later
            est = target + (rng.normal(0, sigma, 2) if noise else 0.0)
            pending.append((next_stamp + tau_meas, next_stamp, est))
            next_stamp += 1.0 / frame_hz
        while pending and pending[0][0] <= t:
            _arr, st, est = pending.pop(0)
            target_est = est
            p_st = tcp[idx(st)]
            p_prev = tcp[idx(st - 0.2)]
            speed = float(np.linalg.norm(p_st - p_prev) / 0.2)
            c.add(st, float(np.linalg.norm(est - p_st)), speed if st >= 0.2 else 0.0)
            if c.met and t_exit is None:
                t_exit = t
        if k % ctl_step == 0 and t_exit is None and target_est is not None:
            v_now = law.step(target_est - tcp[idx(t - js_stale)], 1 / 30.0)
        vcmd[k] = v_now
        ka = k - int(round(tau_act / dt))
        u = vcmd[ka] if ka >= 0 else np.zeros(2)
        vlag = vlag + dt / max(lag, dt) * (u - vlag)
        tcp[k + 1] = tcp[k] + vlag * dt
    e_true = target - tcp[: n + 1]
    if t_exit is None:
        return dict(t_exit=None, err_at_exit=None, overshoot=None)
    ke = idx(t_exit)
    # overshoot = how far the TCP went past the target along the initial direction of travel
    along = (e_true @ target) / np.linalg.norm(target)
    return dict(t_exit=t_exit, err_at_exit=float(np.linalg.norm(e_true[ke])), overshoot=float(max(0.0, -along[: ke + 1].min())))


# delay cases from latency_budget.json (typ: measure 0.154 + act 0.150; max: 0.267 + 0.200)
def _p2_row(tm, ta, K):
    runs = [simulate_loop(tm, ta - 0.03, s, K=K, timeout=3.0) for s in range(20)]
    exited = [r for r in runs if r["t_exit"] is not None]
    within = [r for r in exited if r["t_exit"] <= 2.0]
    te = [r["t_exit"] for r in exited]
    row = dict(delay_s=tm + ta, K_per_s=K, seeds=20, exit_count_any_time=len(exited), exit_count_within_2s=len(within),
               t_exit_median_s=float(np.median(te)) if te else None, t_exit_max_s=float(max(te)) if te else None,
               err_at_exit_max_mm=1e3 * max((r["err_at_exit"] for r in exited), default=float("nan")),
               overshoot_max_mm=1e3 * max((r["overshoot"] for r in exited), default=float("nan")))
    return row, within, exited


def test_P2_closed_loop_with_latency(numbers):
    """Gate P2' (amended 2026-12-05 after the first run, see PHASE2_TESTS_S.md): K = 3/s, delay case typ. Other rows are reported only."""
    for case, tm, ta in (("typ", 0.154, 0.150), ("max", 0.267, 0.200)):
        for K in (2.0, 3.0):
            row, within, exited = _p2_row(tm, ta, K)
            numbers["P2_%s_K%g" % (case, K)] = row
            if case == "typ" and K == 3.0:
                assert len(within) >= 18
                assert all(r["err_at_exit"] <= 2.39 * MM for r in exited)
                assert all(r["overshoot"] <= 1.0 * MM for r in exited)


def test_P3_noiseless_zero_delay_monotone():
    r = simulate_loop(0.0, 0.0, 3, noise=False, lag=0.004)
    assert r["t_exit"] is not None
    assert r["overshoot"] <= 1e-9


# ------------------------------------------------------------------------------------------------------------------------ O: geometry
def nominal_cut(R, p, standoff=0.030, aim_y=0.0):
    return p + standoff * R[:, 2] + aim_y * R[:, 1]


def test_O1_lateral_correction_exact_and_pitch_held():
    R = make_R(60.0, 0.3)
    p = np.array([0.45, 0.10, 0.60])
    cut = nominal_cut(R, p) + 0.003 * R[:, 1] - 0.002 * R[:, 0]
    c = one_shot_correction(cut, p, R, aim_y=0.0)
    want = p + 0.003 * R[:, 1] - 0.002 * R[:, 0]
    assert np.linalg.norm(c.p_goal - want) < 1e-9
    assert abs(c.pitch - math.radians(60.0)) < 1e-9
    assert c.lateral_norm_m == pytest.approx(math.hypot(0.003, 0.002), abs=1e-12)


def test_O2_lateral_only_vs_axial():
    R = make_R(60.0, 0.3)
    p = np.array([0.45, 0.10, 0.60])
    cut = nominal_cut(R, p, standoff=0.034) + 0.002 * R[:, 1]         # 4 mm too far ahead along the approach axis
    lat = one_shot_correction(cut, p, R, lateral_only=True)
    full = one_shot_correction(cut, p, R, lateral_only=False)
    assert abs(lat.delta_tcp[2]) < 1e-12
    assert full.delta_tcp[2] == pytest.approx(0.004, abs=1e-12)
    assert lat.delta_tcp[1] == pytest.approx(0.002, abs=1e-12)


def test_O3_limit():
    R = make_R(60.0, 0.3)
    p = np.zeros(3)
    ok = one_shot_correction(nominal_cut(R, p) + 0.006 * R[:, 1], p, R)
    bad = one_shot_correction(nominal_cut(R, p) + 0.0061 * R[:, 1], p, R)
    assert ok.within_limit and not bad.within_limit


def test_O4_aim_offset():
    R = make_R(60.0, 0.3)
    p = np.array([0.4, 0.0, 0.5])
    cut = nominal_cut(R, p)                                             # the cut point is exactly 30 mm ahead on the axis
    c = one_shot_correction(cut, p, R, aim_y=0.0006089)
    assert np.linalg.norm(c.p_goal - (p - 0.0006089 * R[:, 1])) < 1e-12  # ideal TCP = cut - standoff*a - aim*y


def test_O5_already_aligned_needs_no_move():
    R = make_R(60.0, 0.3)
    p = np.array([0.4, 0.0, 0.5])
    c = one_shot_correction(nominal_cut(R, p) + 0.0011 * R[:, 0], p, R, tol_m=0.0012)
    assert not c.needs_move
    c2 = one_shot_correction(nominal_cut(R, p) + 0.0013 * R[:, 0], p, R, tol_m=0.0012)
    assert c2.needs_move


def test_O6_pitch_and_frame_round_trip():
    assert math.degrees(pitch_from_axis([math.cos(math.radians(60)), 0, -math.sin(math.radians(60))])) == pytest.approx(60.0)
    assert pitch_from_axis([1, 0, 0]) == 0.0
    assert pitch_from_axis([0, 1, 0]) == 0.0
    rng = np.random.default_rng(1)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        x, y, z, w = q
        R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                      [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                      [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
        p, tgt = rng.normal(size=3), rng.normal(size=3)
        e = error_in_tcp(tgt, p, R)
        assert np.linalg.norm(p + R @ e - tgt) < 1e-12
        assert np.allclose(lateral_error(tgt, p, R, aim_y=0.001), [e[0], e[1] - 0.001])
