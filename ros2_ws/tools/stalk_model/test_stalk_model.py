"""Checks of the exam arithmetic and of the split by recording."""
import numpy as np
import pytest

from evaluate import grade
from prepare_real import split_of

G = np.array([[100, 50, 2], [100, 100, 2], [100, 150, 2], [105, 100, 2], [150, 100, 2]], float)


def test_perfect_and_missing():
    r = grade([([(100.0, G)], [G[:, :2]]), ([(100.0, G)], [])]); assert r["T1"]["share_found"] == 0.5 and r["T2"]["share_within_5_percent"] == 1.0 and r["T3"]["median_deg"] == 0.0 and r["T1"]["verdict"] == "FAIL"


def test_joint_7_percent_off_is_found_but_not_close_and_far_is_extra():
    r = grade([([(100.0, G)], [G[:, :2] + [0, 7]])]); assert r["found"] == 1 and r["T2"]["share_within_5_percent"] == 0.0
    r = grade([([(100.0, G)], [G[:, :2] + [0, 20]])]); assert r["found"] == 0 and r["T4"]["found_without_label"] == 1


def test_direction_error_and_one_detection_per_label():
    d = G[:, :2].copy(); d[4] = d[3] + 45 * np.array([np.cos(0.35), np.sin(0.35)]); r = grade([([(100.0, G)], [d, d])]); assert r["T3"]["median_deg"] == pytest.approx(20.1, abs=0.1) and r["found"] == 1 and r["T4"]["found_without_label"] == 1


def test_split_keeps_recordings_together():
    assert split_of("test_jordy_frame-12388_color.jpg") == "test" == split_of("1690535389851971149_color.jpeg") and split_of("1690474598931918144_color.jpeg") == "val" == split_of("col_2023-09-01-12-06-07_5.png") and split_of("frame-38536_color.jpg") == "train"
