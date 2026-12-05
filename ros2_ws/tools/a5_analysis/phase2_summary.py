#!/usr/bin/env python3
"""Write docs/rnd/2026-12-05/drafts/servo/phase2/pytest_summary.json from a pytest junit XML (argument 1) so that the 'Phase 2 as built' section of the
design note quotes generated counts. Usage: phase2_summary.py /tmp/s_junit.xml"""
import json
import os
import sys
import xml.etree.ElementTree as ET

from _common import OUT_DIR

root = ET.parse(sys.argv[1]).getroot()
ts = root if root.tag == "testsuite" else root[0]
cases = [c for c in ts.iter("testcase")]
per_file = {}
for c in cases:
    f = c.attrib["classname"].split(".")[-1]
    per_file[f] = per_file.get(f, 0) + 1
out = dict(tests=int(ts.attrib["tests"]), failures=int(ts.attrib["failures"]), errors=int(ts.attrib["errors"]), skipped=int(ts.attrib["skipped"]),
           time_s=float(ts.attrib["time"]), per_file=per_file)
p = os.path.join(os.path.dirname(OUT_DIR), "phase2", "pytest_summary.json")
os.makedirs(os.path.dirname(p), exist_ok=True)
json.dump(out, open(p, "w"), indent=1, sort_keys=True)
print("wrote", p, out)
