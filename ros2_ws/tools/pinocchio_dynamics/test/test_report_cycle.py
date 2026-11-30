"""Task 5 (cut-cycle check): the SUMMARY.md cut-cycle section is generated from results.json (no hand numbers), and the
live torque view defaults to the 1 N approach design."""
import json
import os
import re

import pytest

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
RES = os.path.join(os.path.dirname(os.path.dirname(HERE)), "sim_results", "cut_cycle", "results.json")


@pytest.fixture(scope="module")
def results():
    return json.load(open(RES))


def _rows(S):
    return [r for sp in S["spots"] for r in sp["rows"]]


def test_summary_has_both_views(results):
    import report
    text = "\n".join(report.cycle_summary_lines(results))
    assert "Cut-cycle check" in text
    for sname, S in results["sets"].items():
        sec = text.split(f"### {sname}")[1].split("### ")[0]
        rows = _rows(S)
        for r in rows:                                                    # a per-leaf row for every move, nothing averaged away
            assert re.search(rf"^\| {re.escape(r['id'])} \|", sec, re.M), r["id"]
        for view, key in (("rule", "status"), ("strict", "status_strict")):   # counts recomputed independently from the rows
            for st in ("OK", "OVER_TIME", "OVER_LOAD", "FAILED"):
                want = sum(1 for r in rows if r[key] == st and (view == "strict" or r["kind"] == "cycle"))
                assert want == S["summary"][view][st]
                assert re.search(rf"^\| {view} \|.*", sec, re.M)
            line = re.search(rf"^\| {view} \|(.*)$", sec, re.M).group(1)
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            v = S["summary"][view]
            assert cells[:6] == [str(v["judged"])] + [str(v[x]) for x in ("OK", "OVER_TIME", "OVER_LOAD", "FAILED")] + [str(v["not_clean"])]
    # the worst leaf is named, with its own time, not only an average
    for sname, S in results["sets"].items():
        w = S["summary"]["worst_cycle"]
        assert f"{w['t_cycle']:.2f}" in text and w["id"] in text


def test_launch_default_tool_force_is_1N():
    src = open(os.path.join(HERE, "moveit_torques.launch.py")).read()
    m = re.search(r'DeclareLaunchArgument\(\s*"tool_force"\s*,\s*default_value\s*=\s*"([^"]*)"', src)
    assert m and float(m.group(1)) == 1.0 and m.group(1) == "1.0"
    import moveit_torque_monitor as mtm
    assert "1.0N_approach_design" in mtm.load_case_text(1.0)
    assert " " not in mtm.load_case_text(1.0)                             # RViz2 draws spaces as wide gaps


# ------------------------------------------------------------------------------------------------ fix round 1
REPO = os.path.dirname(os.path.dirname(os.path.dirname(HERE)))
PDF_SRC = os.path.join(REPO, "docs", "model_src", "build_pinocchio_pdf.py")


def test_summary_flags_reach_leaves(results):
    import report
    for sname, S in results["sets"].items():
        text = "\n".join(report.cycle_summary_lines({"meta": results["meta"], "sets": {sname: S}}))
        flagged = S["summary"]["flag_reach"]
        line = [l for l in text.splitlines() if l.startswith("Leaves beyond")]
        assert (len(line) == 1) == bool(flagged)
        for i in flagged:
            assert i in line[0]
    # the per-leaf rows carry the mark
    sec = "\n".join(report.cycle_summary_lines(results)).split("### random30")[1]
    for r in [r for sp in results["sets"]["random30"]["spots"] for r in sp["rows"] if r["flag_reach"]]:
        assert re.search(rf"^\| {r['id']} \|.*reach {r['reach_m']:.2f} m", sec, re.M)


def test_reconcile_old_and_new_design_case(results):
    """Section 1 (2 N along the whole HOME -> cut path, 5 deg slope) vs Section 8 (2 N in the approach only): numbers come from a computation."""
    import numpy as np
    import report
    R = json.load(open(os.path.join(os.path.dirname(RES), "..", "pinocchio_dynamics", "results.json")))
    rc = report.reconcile(R)
    util = np.array([t["util_design"] for t in R["targets"]]); sl = np.array([t["util_design_slope"] for t in R["targets"]])
    assert rc["path_level"] == pytest.approx(list(util.max(0)))
    assert rc["path_slope"] == pytest.approx(list(sl.max(0)))
    assert all(c <= p + 1e-9 for c, p in zip(rc["cut_only"], rc["path_level"]))   # one pose can never exceed the max over the path
    assert rc["home"][1] > rc["cut_only"][1]                                       # the shoulder peak is near HOME, not at the cut
    assert rc["force_N"] == R["tool_force"]["F_design"]


def test_constants_come_from_the_code(results):
    import inspect
    import calibrate_transit_dls as K
    import cycle_check as CC
    import report
    c = report.cycle_constants()
    assert c["band_climb_m"] == inspect.signature(CC.order_leaves).parameters["band_climb"].default
    assert (c["end_max_mm"], c["dev_max_mm"], c["stem_segments"]) == (K.END_MAX_MM, K.DEV_MAX_MM, CC.STEM_SEGMENTS)
    assert "0.5 s" not in report.fig_cycle_times.__code__.co_consts and not any("0.5 s" in str(x) or "0.4 s" in str(x) for x in report.fig_cycle_times.__code__.co_consts)


def test_pdf_source_has_no_stale_or_hand_typed_statements():
    s = open(PDF_SRC).read()
    for bad in ("for an average reach time of", "in an average of 4 s", "The lift (0.04 m/s)", "error below 0.05 mm", "deviation ≤ 10 mm", "3 parked spots",
                "tapered stack of 5 cylinders", "about 8 cm above the tool", "lift_only(0.05)", "(and on the random set the elbow)",
                "give the same counts. The tracker fix", "(spots area1, area2, area3"):
        assert bad not in s, bad
    assert "superseded" in s


def test_built_pdf_labels_the_average_policy_as_superseded():
    import shutil
    import subprocess
    if not shutil.which("pdftotext"):
        pytest.skip("pdftotext missing")
    txt = subprocess.run(["pdftotext", os.path.join(REPO, "docs", "Arm_Dynamics_Pinocchio.pdf"), "-"], capture_output=True, text=True).stdout
    flat = " ".join(txt.split())
    assert "average reach time of" not in flat
    assert flat.count("superseded on 2026-11-30") >= 3                     # intro, 'average still possible' bullet, decision (b)
    assert "Why: the student asked for the arm to reach a target in an average" not in flat


# ------------------------------------------------------------------------------------------------ final fix wave
def _pdf_text():
    import shutil
    import subprocess
    if not shutil.which("pdftotext"):
        pytest.skip("pdftotext missing")
    txt = subprocess.run(["pdftotext", os.path.join(REPO, "docs", "Arm_Dynamics_Pinocchio.pdf"), "-"], capture_output=True, text=True).stdout
    return " ".join(txt.split())


def test_summary_marks_the_average_requirement_superseded():
    import inspect
    import report
    sm = open(os.path.join(os.path.dirname(RES), "..", "pinocchio_dynamics", "SUMMARY.md")).read()
    sec = sm.split("## Reach time")[1].split("\n## ")[0]
    assert "superseded on 2026-11-30 by the per-leaf requirement (cut-cycle section)" in sec
    assert "superseded" in inspect.getsource(report.fig_timing)
    assert report.SUPERSEDED in sec


def test_summary_records_the_deferred_stall_timeout_item(results):
    import report
    text = "\n".join(report.cycle_summary_lines(results))
    assert "stall timeout" in text and "not modelled" in text


def test_cycle_ymax_follows_the_data():
    import report
    rows = [dict(status="OK", t_cycle=8.3), dict(status="OK", t_cycle=3.0), dict(status="FAILED", t_cycle=None), dict(status="NOT_CLEAN", t_cycle=31.0)]
    y = report.cycle_ymax(rows)
    assert 8.3 < y < 11.0                                                  # clean totals plus a margin; the not-clean raw bar is clipped and labelled
    assert report.cycle_ymax([dict(status="OK", t_cycle=20.0)]) > 20.0     # not a constant
    assert report.cycle_ymax([dict(status="FAILED", t_cycle=None)]) > 4.0  # never below the 4 s line


def test_rules_a9_records_rulings():
    t = open(os.path.join(os.path.dirname(RES), "..", "pinocchio_dynamics", "RULES.md")).read()
    a9 = t.split("### A9")[1].lower()
    for needle in ("not_timed", "nearest leaf", "3-d", "first run", "stall timeout", "ompl_chomp", "band"):
        assert needle in a9, needle


def test_pdf_reproduce_section_is_complete():
    flat = _pdf_text()
    for needle in ("ROS_DOMAIN_ID=81", "pipelines:=ompl_chomp,ompl", "calibrate_transit_dls.py", "--set random30 --run 3", "--set tomato_aisle --run 2", "overwrites",
                   "--aggregate", "compare_cycle_versions.py"):
        assert needle in flat, needle


def test_pdf_live_view_section_states_the_model_and_the_timing():
    flat = _pdf_text()
    assert "spreadsheet masses and datasheet motors" in flat and "MoveIt-timed" in flat and "visual aid" in flat


def test_pdf_limits_and_decisions_mention_the_deferred_stall_timeout():
    flat = _pdf_text()
    assert flat.count("stall timeout") >= 2 and "simulated servo torque build-up" in flat


def test_pdf_page1_is_complete_and_identifies_the_build():
    import re
    flat = _pdf_text()
    cd = json.load(open(os.path.join(os.path.dirname(RES), "cycle_derived.json")))
    s = cd["sets"]["random30"]
    assert f"{s['rule']['not_clean']} not clean" in flat.split("Cut cycle per leaf")[1][:900]
    assert f"{s['cycle_t']['margin']:.2f} s under" in flat.split("Cut cycle per leaf")[1][:900]
    assert re.search(r"cut-cycle results 20\d\d-\d\d-\d\d", flat) and re.search(r"PDF built at git [0-9a-f]{7}", flat)


def test_pdf_decision_quotes_the_measured_lift_climbs():
    flat = _pdf_text()
    cd = json.load(open(os.path.join(os.path.dirname(RES), "cycle_derived.json")))
    dz = [x["lift_travel_m"] for x in cd["sets"]["tomato_aisle"]["repositioning"] if x["kind"] == "band_change"]
    assert f"lift climbs of {100 * min(dz):.1f} to {100 * max(dz):.1f} cm" in flat
