"""Reviewer: RULES A5-P3 amendment 3 pass criteria for a run (generated numbers only).
(a) every retract gate passes and is <= 0.35 s; (b) no START_STATE_INVALID / MoveGroup -17 / JTC abort on a retract;
(c) non-retract gates: same limits (reported: gate time distribution vs the reference run); (d) cut windows vs the 15 s timeout.
usage: check_amend3.py <run_dir> [reference_run_dir]"""
import json
import re
import statistics as st
import sys


def timings(run):
    rows = []
    for l in open(run + "/launch.log", errors="replace"):
        m = re.search(r"move_arm timing: mode (\d) method (\S+) ok (\w+) total ([\d.na]+) s gate ([\d.na]+) plan ([\d.na]+) exec ([\d.na]+)", l)
        if m:
            rows.append(dict(mode=int(m.group(1)), ok=m.group(3) == "True", gate=float(m.group(5))))
    return rows


def windows(run):
    bt = [json.loads(l) for l in open(run + "/bt_events.jsonl") if l.strip().startswith("{")]
    out, t0 = [], {}
    for b in bt:
        if b["id"] == "Timeout":
            if b["status"] == "RUNNING" and b["prev"] == "IDLE":
                t0[b["uid"]] = b["t_ros"]
            elif b["status"] in ("SUCCESS", "FAILURE") and b["uid"] in t0:
                out.append((b["t_ros"] - t0.pop(b["uid"]), b["status"]))
    return out


run = sys.argv[1]
rows = timings(run)
lines = [r for r in rows if r["mode"] == 2]
retr = lines[1::2]                       # approach, retract alternate per cut (CartesianApproach then LinearRetract)
appr = lines[0::2]
other = [r for r in rows if r["mode"] != 2]
log = open(run + "/launch.log", errors="replace").read()
a_ok = all(r["ok"] for r in retr) and all(r["gate"] <= 0.35 for r in retr)
print("(a) retracts %d, all ok %s, gate s: min %.3f median %.3f max %.3f (limit 0.35) -> %s" % (
    len(retr), all(r["ok"] for r in retr), min(r["gate"] for r in retr), st.median(r["gate"] for r in retr), max(r["gate"] for r in retr),
    "PASS" if a_ok else "FAIL"))
bad = len(re.findall(r"MoveGroup error code -17|START_STATE_INVALID|Aborted due to", log))
print("(b) -17 / START_STATE_INVALID / JTC aborts anywhere in the run: %d -> %s" % (bad, "PASS" if bad == 0 else "FAIL"))
ref = sys.argv[2] if len(sys.argv) > 2 else None
for name, rr in (("approach", appr), ("non-line goals", other)):
    s = "(c) %s gate s: median %.3f max %.3f (n %d)" % (name, st.median(r["gate"] for r in rr), max(r["gate"] for r in rr), len(rr))
    if ref:
        rf = timings(ref)
        rl = [r for r in rf if r["mode"] == 2]
        rr2 = rl[0::2] if name == "approach" else [r for r in rf if r["mode"] != 2]
        s += "; reference %s: median %.3f max %.3f (n %d)" % (ref.rstrip("/").split("/")[-1], st.median(r["gate"] for r in rr2),
                                                               max(r["gate"] for r in rr2), len(rr2))
    print(s)
w = windows(run)
print("(d) cut windows: n %d, min %.2f median %.2f max %.2f s, FAILURE (timeout or other) %d" % (
    len(w), min(x for x, _ in w), st.median(x for x, _ in w), max(x for x, _ in w), sum(s == "FAILURE" for _, s in w)))
if ref:
    w2 = windows(ref)
    print("    reference cut windows: median %.2f max %.2f s" % (st.median(x for x, _ in w2), max(x for x, _ in w2)))
