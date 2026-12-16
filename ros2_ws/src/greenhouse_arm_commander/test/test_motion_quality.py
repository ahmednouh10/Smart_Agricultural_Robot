"""Step 5 rules U6-U8 and the arm server with the real-robot parameters (sim_results/motion_quality/RULES.md). U5 is the test
clamp_replay_131_smooth of greenhouse_esp32_sim, U9 are the other tests of this package, which are unchanged."""
import json
import os

import numpy as np
import pytest

from conftest import BRINGUP_CFG, MOVEIT_CFG, SIM
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.path_monitor import PathMonitor, backstop_tolerance
from greenhouse_arm_commander.smooth_timing import retime

DELAY, WINDOW = 0.035, 0.10


@pytest.fixture(scope="module")
def lim():
    return P.load_joint_limits(os.path.join(MOVEIT_CFG, "joint_limits.yaml"))


@pytest.fixture(scope="module")
def stored():
    c = json.load(open(os.path.join(SIM, "comparison", "compare.json")))
    out = []
    for m in ("M2b.2", "M3d-cal"):
        for i, r in enumerate(c[m]["S1"]):
            if r["move"].get("found") and r.get("approach", {}).get("found"):
                out += [("move", c["targets"][i], r["move"]["traj"]), ("approach", c["targets"][i], r["approach"]["traj"])]
    out += [("transit", None, t["traj"]) for t in c["M2b.2"]["S2"] if t.get("found")]
    assert len(out) == 131
    return [(k, tg, {x: np.asarray(tr[x], float) for x in "TQVA"}) for k, tg, tr in out]


def hermite(tr, n=8):
    T, Q, V = tr["T"], tr["Q"], tr["V"]
    s = np.linspace(0, 1, n)[:, None]
    return np.vstack([(2 * s**3 - 3 * s**2 + 1) * Q[i] + (s**3 - 2 * s**2 + s) * (T[i + 1] - T[i]) * V[i] + (-2 * s**3 + 3 * s**2) * Q[i + 1]
                      + (s**3 - s**2) * (T[i + 1] - T[i]) * V[i + 1] for i in range(len(T) - 1)])


def line_dev(kin, Q, tg):
    p, c = np.array(tg["pre"]), np.array(tg["cut"])
    u = (c - p) / np.linalg.norm(c - p)
    X = np.array([kin.tcp_bf(q)[0] for q in Q]) - p
    return float(np.linalg.norm(X - np.outer(X @ u, u), axis=1).max())


def test_U6_U7_same_path_not_slower(kin, lim, stored):
    v, a = lim
    before, after, dev = [], [], []
    for kind, tg, tr in stored:
        o = retime(tr, v, a, WINDOW)
        assert np.abs(o["Q"][0] - tr["Q"][0]).max() < 1e-9 and np.abs(o["Q"][-1] - tr["Q"][-1]).max() < 1e-9
        assert (np.abs(o["V"]) <= v * (1 + 1e-9)).all() and (np.abs(o["A"]) <= a * (1 + 1e-9)).all()
        assert not o["V"][[0, -1]].any() and np.allclose(np.diff(o["T"]), 0.02)
        if kind == "approach":
            before.append(tr["T"][-1]); after.append(o["T"][-1]); dev.append(line_dev(kin, hermite(o), tg))
        else:
            assert o["T"][-1] - tr["T"][-1] <= 0.15
    print(f"approach: mean {np.mean(before):.3f} -> {np.mean(after):.3f} s, line deviation max {1e3 * max(dev):.3f} mm")
    assert len(dev) == 54 and max(dev) <= 1e-3
    assert np.mean(after) <= np.mean(before)


def test_special_paths(lim):
    v, a = lim
    q = np.array([0.2, 0.1, 0.3, 0.0])
    assert len(retime(dict(T=[0.0, 1.0], Q=[q, q]), v, a)["T"]) == 1                                        # nowhere to go
    for d in ([0.1, 0, 0, 0], [0, 0, 0, 1.0], [1e-3, 1e-3, 1e-3, 1e-3], [0.1, -1.0, 2.0, 0.5]):             # two points
        o = retime(dict(T=[0.0, 1.0], Q=[q, q + d]), v, a)
        assert (np.abs(o["A"]) <= a * (1 + 1e-9)).all() and np.allclose(o["Q"][-1], q + d)
    Q = [q, q + [0, 0.5, 0, 0], q + [0, 0.1, 0.4, 0]]                                                       # a reversal
    o = retime(dict(T=[0.0, 1.0, 2.0], Q=Q), v, a)
    assert (np.abs(o["A"]) <= a * (1 + 1e-9)).all() and (np.abs(o["V"]) <= v * (1 + 1e-9)).all()


RUNS = os.path.join(SIM, "mujoco_two_boards", "runs")


@pytest.mark.skipif(not os.path.isdir(os.path.join(RUNS, "arm_task_M2b.2_nopath")), reason="recorded runs are not in git")
def test_U8_monitor_on_recorded_approaches():
    from greenhouse_arm_commander.kinematics import ARM
    tol = np.array([P.load_cut_tolerances(os.path.join(BRINGUP_CFG, "cut_tolerances.yaml"))[0][j] for j in ARM])
    trips = {0.0: 0, DELAY: 0}
    late, n = [], 0
    for g in ("arm_task_M2b.2_nopath", "arm_task_M3d-cal_nopath"):
        z = np.load(os.path.join(RUNS, g, "rec.npz"))
        names = json.loads(str(z["js_names"]))
        cs, js = z["cs"][:, :5], z["js"][:, [0] + [1 + names.index(j) for j in ARM]]
        for s in json.load(open(os.path.join(RUNS, g, "segments.json")))["segments"]:
            ap = s["approach"]
            t0, t1 = ap["t_accept"], ap["t_traj_end"] + 0.1
            def run(delay, bump=None):
                m = PathMonitor(tol, delay)
                ev = [(r[0], 0, r[1:]) for r in cs if t0 - 0.2 < r[0] < t1] + [(r[0], 1, r[1:]) for r in js if t0 < r[0] < t1]
                for t, meas, q in sorted(ev, key=lambda e: e[:2]):
                    if meas and bump and t >= bump:
                        q = q + np.array([0, 2 * tol[1], 0, 0])
                    (m.add_measured if meas else m.add_reference)(t, q)
                    if m.tripped:
                        return t, m
                return None, m
            for d in trips:
                trips[d] += run(d)[0] is not None
            tb = 0.5 * (t0 + ap["t_traj_end"])
            t, m = run(DELAY, tb)
            assert t is not None
            late.append(t - tb); n += 1
    print(f"{n} approaches: trips without delay {trips[0.0]}, with {DELAY * 1000:.0f} ms {trips[DELAY]}; injected error seen after max {1e3 * max(late):.0f} ms")
    assert n == 54 and trips[0.0] == 54 and max(late) <= 0.050
    assert trips[DELAY] <= 1        # the one real exceedance (ratio 1.03) of the OLD trajectories, STEP5_MOTION_DESIGN.md


def test_backstop():
    assert np.allclose(backstop_tolerance([0.01, 0.02], [[0.0, -1.0], [0.5, 0.2]], 0.035), [0.0275, 0.055])


def test_start_at_the_last_command(lim, stored):
    from greenhouse_arm_commander.smooth_timing import start_at
    d = np.array([1e-4, 5e-4, -5e-4, 2e-3])
    for _, _, tr in stored[::10]:
        s = start_at(tr, tr["Q"][0] + d)
        assert np.allclose(s["Q"][0], tr["Q"][0] + d) and np.allclose(s["Q"][-1], tr["Q"][-1]) and np.abs(s["Q"] - tr["Q"]).max() <= 2e-3 + 1e-12
        o = retime(s, *lim, WINDOW)
        assert np.allclose(o["Q"][0], tr["Q"][0] + d) and (np.abs(o["A"]) <= lim[1] * (1 + 1e-9)).all()
    assert start_at(tr, tr["Q"][0] + [0, 0.5, 0, 0]) is tr          # the arm is not where it was sent: keep the measured start
