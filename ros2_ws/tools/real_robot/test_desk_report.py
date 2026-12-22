"""Positive controls of desk_report.py: each rule fails when what it checks goes wrong."""
import copy, os, sys
import pytest
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from desk_report import grade

FULL = dict(stations=2, spacing_m=0.4, row_complete=True, seconds=400.0, driven_m=0.401, safe_stop_s=None, events=dict(window_done=32),
            timeline=[[10.0, "BT: START ROW: align"], [11.0, "operator: ack"], [11.2, "esp32 homing = 1"]])
CABLE = dict(row_complete=True, safe_stop_s=40.5, pulled_s=40.0, after_reconnect=dict(enabled=0.0, position_valid_arm=0.0), events={},
             timeline=[[11.2, "esp32 homing = 1"], [50.0, "operator: reset"], [53.0, "esp32 homing = 1"]])


def test_good_runs_pass():
    assert {k: v["verdict"] for k, v in grade(FULL, CABLE).items()} == {f"D{i}": "PASS" for i in range(1, 8)}


@pytest.mark.parametrize("rule, which, change", [
    ("D1", 0, dict(timeline=[])), ("D2", 0, dict(timeline=[[10.0, "BT: START ROW"], [11.0, "operator: ack"], [9.0, "esp32 homing = 1"]])), ("D3", 0, dict(events=dict(window_done=31))),
    ("D3", 0, dict(safe_stop_s=100.0)), ("D4", 0, dict(driven_m=0.38)), ("D5", 0, dict(events=dict(window_done=32, shear_close_cmd=1))),
    ("D6", 1, dict(after_reconnect=dict(enabled=1.0, position_valid_arm=0.0))), ("D6", 1, dict(safe_stop_s=None)), ("D7", 1, dict(row_complete=False)),
    ("D7", 1, dict(timeline=[[11.2, "esp32 homing = 1"], [50.0, "operator: reset"]]))])
def test_each_rule_can_fail(rule, which, change):
    r = [copy.deepcopy(FULL), copy.deepcopy(CABLE)]; r[which].update(change)
    assert grade(*r)[rule]["verdict"] == "FAIL"
