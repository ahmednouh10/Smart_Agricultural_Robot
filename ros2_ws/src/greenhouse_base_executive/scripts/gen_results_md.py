#!/usr/bin/env python3
"""Generate docs/rnd/2026-12-05/PHASE2_TESTS_D_RESULTS.md from the pytest junit XML and results.json (no hand-typed numbers).

usage: gen_results_md.py <junit.xml> <results.json> <out.md>
"""
import json
import sys
import xml.etree.ElementTree as ET


def fmt(v):
    if isinstance(v, bool):
        return str(v)
    if isinstance(v, float):
        return f"{v:.6g}"
    if isinstance(v, dict):
        return "; ".join(f"{k}={fmt(x)}" for k, x in v.items())
    return str(v)


def main(xml_path, json_path, out_path):
    root = ET.parse(xml_path).getroot()
    suites = [root] if root.tag == "testsuite" else list(root)
    cases, tot = [], dict(tests=0, failures=0, errors=0, skipped=0)
    for s in suites:
        for k in tot:
            tot[k] += int(s.get(k, 0))
        for c in s.iter("testcase"):
            st = "FAIL" if c.find("failure") is not None or c.find("error") is not None else (
                "SKIP" if c.find("skipped") is not None else "PASS")
            cases.append((c.get("classname", "").split(".")[-1], c.get("name"), st, float(c.get("time", 0))))
    res = json.load(open(json_path))
    lines = ["# Phase 2, agent D: test results of `greenhouse_base_executive` (GENERATED, do not edit)", "",
             f"Source: `{xml_path.split('/')[-1]}` (pytest junit XML of the run) and `ros2_ws/sim_results/a5/phase2_d/results.json`; "
             f"private DDS domain {res.get('_domain_id')}. Script: `ros2_ws/src/greenhouse_base_executive/scripts/gen_results_md.py`. "
             "Rules: `PHASE2_TESTS_D.md`. Level L0-L2: no simulation, no robot.", "",
             f"**Totals: {tot['tests']} tests, {tot['failures']} failures, {tot['errors']} errors, {tot['skipped']} skipped.**", "",
             "| file | test | result | s |", "|---|---|---|---|"]
    lines += [f"| {c[0]} | {c[1]} | {c[2]} | {c[3]:.2f} |" for c in cases]
    lines += ["", "## Measured values (written by the tests)", "", "| key | value |", "|---|---|"]
    lines += [f"| {k} | {fmt(v)} |" for k, v in sorted(res.items()) if not k.startswith("_")]
    open(out_path, "w").write("\n".join(lines) + "\n")


if __name__ == "__main__":
    main(*sys.argv[1:4])
