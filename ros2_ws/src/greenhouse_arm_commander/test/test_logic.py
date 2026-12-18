"""Unit tests U1-U3, U5-U7 of docs/rnd/2026-12-05/PHASE2_TESTS_M.md (no ROS graph)."""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np
import pytest

from greenhouse_arm_commander import m3d_cal
from greenhouse_arm_commander import moveit_requests as MR
from greenhouse_arm_commander import params as P
from greenhouse_arm_commander.kinematics import ARM, rpy_matrix
from greenhouse_arm_commander.move_arm_server import goal_R, ik_other_tool
from greenhouse_arm_commander.tool_transform import ToolTransform, make_T
from conftest import MOVEIT_CFG, BRINGUP_CFG


def random_q(kin, n, seed):
    rng = np.random.default_rng(seed)
    lo, hi = kin.limits[:, 0], kin.limits[:, 1]
    return lo + (hi - lo) * rng.random((n, 4))


# ------------------------------------------------------------------ U1 tool transform
def test_U1_tool_transform_round_trip_and_urdf_origins(kin, urdf_xml):
    tt = ToolTransform(kin)
    e_pos = e_rot = e_wrist = 0.0
    for q in random_q(kin, 1000, 3):
        p, R = kin.fk(q)
        X = make_T(p, R)
        Xf = tt.tcp_to_flange(X)
        Xb = tt.flange_to_tcp(Xf)
        e_pos = max(e_pos, float(np.abs(Xb[:3, 3] - p).max()))
        e_rot = max(e_rot, float(np.linalg.norm(Xb[:3, :3] - R)))
        pw, Rw = kin.wrist_pose(q)
        e_wrist = max(e_wrist, float(np.abs(Xf[:3, 3] - pw).max()), float(np.abs(Xf[:3, :3] - Rw).max()))
    # static frames vs the URDF XML parsed independently here
    J = {j.get("name"): j for j in ET.fromstring(urdf_xml).findall("joint")}
    for frame in ("tcp", "tool0"):
        o = J[f"{frame}_joint"].find("origin")
        xyz = np.array([float(v) for v in o.get("xyz").split()])
        rpy = [float(v) for v in o.get("rpy").split()]
        T = tt.T_wrist_frame(frame)
        assert np.allclose(T[:3, 3], xyz, atol=1e-12) and np.allclose(T[:3, :3], rpy_matrix(*rpy), atol=1e-12)
    print(f"\nU1 1000 poses: round trip position {e_pos:.2e} m, rotation {e_rot:.2e}; flange vs wrist_pose {e_wrist:.2e}")
    assert e_pos <= 1e-12 and e_rot <= 1e-12 and e_wrist <= 1e-9


def test_U2_ik_for_flange_target(kin):
    tt = ToolTransform(kin)
    worst, n = 0.0, 0
    for q in random_q(kin, 400, 5):
        if abs(kin.sin_phi_of(q)) < 0.1:
            continue
        pw, _ = kin.wrist_pose(q)
        sol = ik_other_tool(kin, tt, "tool0", pw, q[3], q, None, 0.0)
        assert sol is not None
        pw2, _ = kin.wrist_pose(sol["q"])
        worst = max(worst, float(np.abs(pw2 - pw).max()))
        n += 1
        if n == 200:
            break
    print(f"\nU2 {n} flange targets: max position error {worst:.2e} m")
    assert n == 200 and worst <= 1e-6


# ------------------------------------------------------------------ U3 selection
@pytest.mark.parametrize("ratio,joint,expect", [(0.80, "elbow_joint", "pilz_lin"), (0.90, "elbow_joint", "pilz_lin"),
                                                (0.91, "elbow_joint", "m3d_line"), (0.50, "lift_joint", "m3d_line"),
                                                (float("inf"), "singular", "m3d_line")])
def test_U3_selection_table(ratio, joint, expect):
    assert m3d_cal.select_line_method(ratio, joint)[0] == expect


def test_U3_lift_limited_at_60deg_nose_down(kin, cart, limits):
    _, amax = limits
    pitch = math.radians(60)
    rows = []
    for r in (0.30, 0.40, 0.45):                   # reaches from the shoulder axis, pointing +x
        xyz = np.array([kin.shoulder_xy[0] + r, kin.shoulder_xy[1], 0.35])
        sol = kin.best(xyz, pitch, seed=np.array([0.2, 0, 0, pitch]))
        assert sol is not None, f"r={r}: pitch 60 deg not reachable"
        q = sol["q"]
        a = kin.fk(q)[1][:, 2]
        sol_end = kin.best(kin.fk(q)[0] + 0.03 * a, pitch, seed=q)
        ratio, joint = m3d_cal.pilz_accel_ratio(kin, cart, amax, q, sol_end["q"], a)
        method, _ = m3d_cal.select_line_method(ratio, joint)
        rows.append((r, ratio, joint, method))
    print("\nU3 60 deg nose-down (reach, ratio, limiting joint, method):", [(r, round(x, 3), j, m) for r, x, j, m in rows])
    assert all(j == "lift_joint" and m == "m3d_line" for _, _, j, m in rows)
    for _, x, _, _ in rows:
        print(f"   ratio {x:.3f} vs S's 1.73: {100 * (x / 1.73 - 1):+.1f} %")


# ------------------------------------------------------------------ U5 retime
def test_U5_retime_identity_and_scaling(kin, cart, prm, limits):
    vmax, amax = limits
    RC_t = m3d_cal.dls_line(kin, cart, np.array([0.2, 0.3, 1.0, 0.0]), kin.tcp_bf(np.array([0.2, 0.3, 1.0, 0.0]))[0],
                            kin.tcp_bf(np.array([0.2, 0.3, 1.0, 0.0]))[0] + np.array([0.03, 0, 0]), 0.0, prm)[0]
    same, s = m3d_cal.retime_to_limits(RC_t, vmax, amax)
    v0, a0 = m3d_cal.traj_ratios(RC_t, vmax, amax)
    assert (s == 1.0 and same is RC_t) or (v0 > 1 or a0 > 1)
    fast = dict(T=RC_t["T"] / 2, Q=RC_t["Q"], V=RC_t["V"] * 2, A=RC_t["A"] * 4)
    out, s2 = m3d_cal.retime_to_limits(fast, vmax, amax)
    v, a = m3d_cal.traj_ratios(out, vmax, amax)
    print(f"\nU5 scale {s2:.3f}, ratios after {v:.3f} / {a:.3f}")
    assert v <= 1 + 1e-9 and a <= 1 + 1e-9 and np.allclose(out["Q"], fast["Q"])
    # a within-limits trajectory is returned as the same object with scale 1
    slow = dict(T=RC_t["T"] * 10, Q=RC_t["Q"], V=RC_t["V"] / 10, A=RC_t["A"] / 100)
    o3, s3 = m3d_cal.retime_to_limits(slow, vmax, amax)
    assert o3 is slow and s3 == 1.0


# ------------------------------------------------------------------ U6 / U7
def test_U6_config_readers(urdf_xml):
    import yaml
    named = P.load_srdf_group_states(os.path.join(MOVEIT_CFG, "greenhouse_robot.srdf"))
    stow = [g for g in ET.parse(os.path.join(MOVEIT_CFG, "greenhouse_robot.srdf")).getroot().findall("group_state") if g.get("name") == "stow"][0]
    assert np.allclose(named["stow"], [float(next(j for j in stow.findall("joint") if j.get("name") == n).get("value")) for n in ARM])
    vmax, amax = P.load_joint_limits(os.path.join(MOVEIT_CFG, "joint_limits.yaml"))
    jl = yaml.safe_load(open(os.path.join(MOVEIT_CFG, "joint_limits.yaml")))["joint_limits"]
    assert list(vmax) == [jl[j]["max_velocity"] for j in ARM] and list(amax) == [jl[j]["max_acceleration"] for j in ARM]
    pt, gt = P.load_cut_tolerances(os.path.join(BRINGUP_CFG, "cut_tolerances.yaml"))
    ct = yaml.safe_load(open(os.path.join(BRINGUP_CFG, "cut_tolerances.yaml")))["approach"]
    assert pt == {j: ct["path"][j] for j in ARM} and gt == {j: ct["goal"][j] for j in ARM}
    print("\nU6 SRDF states:", sorted(named))


def test_U7_dense_states_spacing():
    Q = np.array([[0.0, 0, 0, 0], [0.1, 0.5, -0.2, 0.0], [0.1, 0.5, -0.2, 0.3]])
    out = MR.dense_states(Q, 0.02)
    assert np.allclose(out[0], Q[0]) and np.allclose(out[-1], Q[-1])
    assert max(np.abs(b - a).max() for a, b in zip(out[:-1], out[1:])) <= 0.02 + 1e-12


def test_U7b_thin_states_keeps_coverage_with_fewer_states():
    """Live run p3a_try17: a finely sampled 30 mm line (190 states) is thinned to the fewest states that are still <= step apart per joint."""
    step = 0.005
    t = np.linspace(0.0, 1.0, 190)
    Q = np.stack([0.02 * t, 0.10 * t, -0.08 * t, 0.01 * np.sin(3 * t)], axis=1)       # smooth path, ~0.5 mrad per sample
    dense = MR.dense_states(Q, step)
    thin = MR.thin_states(dense, step)
    assert np.allclose(thin[0], Q[0]) and np.allclose(thin[-1], Q[-1])                     # end points kept
    assert max(np.abs(b - a).max() for a, b in zip(thin[:-1], thin[1:])) <= step + 1e-12   # coverage unchanged
    assert len(thin) <= 25 < len(dense)                                                    # 0.10 rad / 5 mrad = 20 (+ ends)
    # positive control: every kept state is one of the dense states, and dropping one more state would break the coverage
    assert all(any(np.allclose(k, d) for d in dense) for k in thin)
    worst = max(np.abs(thin[i + 1] - thin[i - 1]).max() for i in range(1, len(thin) - 1))
    assert worst > step


def test_U8_lift_limited_line_retimed_and_accepted(kin, cart, prm, limits):
    vmax, amax = limits
    pitch = math.radians(60)
    xyz = np.array([kin.shoulder_xy[0] + 0.40, kin.shoulder_xy[1], 0.35])
    q0 = kin.best(xyz, pitch, seed=np.array([0.2, 0, 0, pitch]))["q"]
    p, R = kin.fk(q0)
    p_bf, c_bf = p + kin.bf_bl, p + kin.bf_bl + 0.03 * R[:, 2]
    th = float(kin.task(q0)[3])
    tr, _ = m3d_cal.dls_line(kin, cart, q0, p_bf, c_bf, th, prm)
    raw_ok, _, raw_failed = m3d_cal.line_ok(kin, tr, p_bf, c_bf, th, vmax, amax)
    tr2, s = m3d_cal.retime_to_limits(tr, vmax, amax)
    ok, det, failed = m3d_cal.line_ok(kin, tr2, p_bf, c_bf, th, vmax, amax)
    print(f"\nU8 raw accepted={raw_ok} ({raw_failed}); retime x{s:.3f}; retimed accepted={ok}; duration {tr2['T'][-1]:.2f} s (S: 1.26 s, "
          f"{100 * (tr2['T'][-1] / 1.26 - 1):+.1f} %); line dev {det['line_dev_mm']:.2f} mm")
    assert not raw_ok and ok


def test_U9_tcp_levers_and_speed_bound(kin):
    """RULES A5-P3 amendment 3: lever_j = |dTCP/dq_j|; sum_j lever_j |qdot_j| bounds |J qdot| and equals it when one joint moves."""
    from greenhouse_arm_commander.move_arm_server import tcp_levers, tcp_speed_bound
    rng = np.random.default_rng(9)
    worst_gap = np.inf
    for q in random_q(kin, 50, 11):
        lev = tcp_levers(kin, q)
        J = np.stack([(kin.fk(q + 1e-6 * np.eye(4)[j])[0] - kin.fk(q - 1e-6 * np.eye(4)[j])[0]) / 2e-6 for j in range(4)], axis=1)
        assert np.allclose(lev, np.linalg.norm(J, axis=0), rtol=1e-6, atol=1e-9) and abs(lev[0] - 1.0) < 1e-6   # lift moves the TCP 1:1
        for _ in range(20):
            qd = rng.normal(size=4) * np.array([0.002, 0.004, 0.004, 0.01])
            true = float(np.linalg.norm(J @ qd))
            b = tcp_speed_bound(lev, np.abs(qd))
            assert b >= true - 1e-12
            worst_gap = min(worst_gap, b - true)
        for j in range(4):                                       # positive control: one joint moving -> bound == true speed
            qd = np.zeros(4)
            qd[j] = 0.01
            assert tcp_speed_bound(lev, qd) == pytest.approx(float(np.linalg.norm(J @ qd)), rel=1e-6)
    print(f"\nU9 bound - true speed, smallest gap over 1000 samples: {worst_gap:.2e} m/s")


def test_view_tolerance_is_wider_than_the_cut_and_never_used_for_it():
    """Amendment 14: looking / backing away may arrive within 10 mm, the cut keeps 2 mm."""
    import inspect
    import os
    from ament_index_python.packages import get_package_share_directory
    from greenhouse_arm_commander import move_arm_server, params
    f = os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "config", "cut_tolerances.yaml")
    view, (_, cut) = params.load_view_tolerance(f), params.load_cut_tolerances(f)
    assert set(view) == set(cut) and all(view[j] > cut[j] for j in cut) and view["shoulder_joint"] * 0.559 < 0.0101 and cut["lift_joint"] == 0.002
    src = inspect.getsource(move_arm_server)
    assert src.index('plan.get("tol") == "cut"') < src.index("elif gh.request.view_tolerance")      # a cut stroke never takes the wide tolerance
