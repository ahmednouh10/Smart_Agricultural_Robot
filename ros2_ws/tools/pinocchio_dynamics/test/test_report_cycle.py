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
