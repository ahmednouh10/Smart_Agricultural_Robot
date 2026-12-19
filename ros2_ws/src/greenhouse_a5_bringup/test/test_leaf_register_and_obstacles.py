"""Leaf register (bookkeeping only) and main-stem obstacles of the camera gateway."""
import json
import types

import numpy as np
from moveit_msgs.msg import AllowedCollisionEntry, AllowedCollisionMatrix, CollisionObject

from greenhouse_a5_bringup import stem_obstacles as O
from greenhouse_a5_bringup.leaf_register import LeafRegister, project


def track(i="cam1_left_0"):
    return types.SimpleNamespace(id=i, side="left", classes=["Early Blight", "Healthy", "Early Blight"], scores=[0.6, 0.9, 0.8], views=[0, 1], junction=np.array([1.0, 0.46, 0.5]))


def test_a_leaf_is_locked_once_and_followed_to_the_cut(tmp_path):
    r = LeafRegister(str(tmp_path))
    assert r.lock(track(), "Early Blight", 1.0, 1) and not r.lock(track(), "Leaf Mold", 9.0, 2)
    e = r.leaves["cam1_left_0"]
    assert (e["disease"], e["marks"], e["confidence"], e["best_confidence"], e["stage"]) == ("Early Blight", 2, 0.7, 0.8, "locked")       # healthy marks do not count
    r.angle("cam1_left_0", "lost the stalk")
    r.angle("cam1_left_0")
    r.stage("cam1_left_0", "cut point", 5.0, cut_odom=[1, 2, 3])
    r.stage("cam1_left_0", "cut", 8.0)
    r.stage("cam1_left_0", "given up", 9.0, reason="late message")                               # a cut leaf stays cut
    r.stage("unknown", "cut", 9.0)
    d = json.loads((tmp_path / "leaves.json").read_text())
    assert len(d) == 1 and d[0]["stage"] == "cut" and d[0]["angles"] == 2 and d[0]["t_cut"] == 8.0 and "reason" not in d[0]


def test_pictures_are_written(tmp_path):
    import pytest
    pytest.importorskip("cv2")
    r, T, K = LeafRegister(str(tmp_path)), np.eye(4), (400.0, 400.0, 160.0, 120.0)
    t = track()
    t.junction = np.array([0.0, 0.0, 0.3])
    r.lock(t, "Early Blight", 1.0, 1)
    im = np.full((240, 320, 3), 90, np.uint8)
    det = types.SimpleNamespace(cls_name="Early Blight", box=(100, 80, 180, 160), kpt=(140, 120))
    assert r.picture_found(t.id, im, [det], T, K) and r.picture_cut(t.id, im, T, K, [0.01, 0.0, 0.3], [1.0, 0.0, 0.0], [0.0, 0.0], path=np.array([[0, 0, .3], [.01, 0, .3]]))
    assert (tmp_path / "cam1_left_0_1_found.jpg").stat().st_size > 1000 and (tmp_path / "cam1_left_0_2_cut_point.jpg").stat().st_size > 1000 and im.min() == 90      # the input picture is not changed
    assert project([0, 0, 0.3], T, K) == (160, 120) and project([0, 0, -1], T, K) is None


def test_stems_become_upright_cylinders_in_the_robot_frame():
    yaw = 0.3
    base = dict(p=np.array([2.0, 0.1, 0.2]), quat=np.array([np.cos(yaw / 2), 0, 0, np.sin(yaw / 2)]))
    o = O.stem_object("left", [[2.1, 0.56], [4.0, 0.56]], base)                                   # the second plant is out of reach
    assert o.operation == CollisionObject.ADD and len(o.primitives) == 1 and o.header.frame_id == "base_link"
    q = o.primitive_poses[0].position
    c, s = np.cos(yaw), np.sin(yaw)
    assert np.allclose([c * q.x - s * q.y + 2.0, s * q.x + c * q.y + 0.1, q.z + 0.2], [2.1, 0.56, 0.675])
    assert O.stem_object("left", [], base).operation == CollisionObject.REMOVE


def test_only_the_arm_is_checked_against_the_stems():
    names = ["base_link", "lift_link", "arm_link1", "arm_link2", "wrist_link", "left_blade_link"]
    acm = AllowedCollisionMatrix(entry_names=names, entry_values=[AllowedCollisionEntry(enabled=[i == j for j in range(6)]) for i in range(6)])
    a = O.allow(O.allow(acm, "main_stems_left"), "main_stems_right")
    M = np.array([list(e.enabled) for e in a.entry_values])
    assert M.shape == (8, 8) and (M == M.T).all() and (M[:6, :6] == np.eye(6, dtype=bool)).all()      # nothing else changed
    assert [n for n, ok in zip(a.entry_names, M[6]) if not ok] == ["lift_link", "arm_link1", "arm_link2"]
    assert O.allow(a, "main_stems_left") is a and len(a.entry_names) == 8                          # repeated: no second row
