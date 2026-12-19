#!/usr/bin/env python3
"""Verdicts T1-T4 of the trial "trace from the leaf back to the stem" (sim_results/a5_camera_real/RULES.md) from the files of leaf_trace_bench.py --methods leaf_only,present.
New method = the walk; where it gives no answer (and does not refuse the cut as too near the stem) the present method, as in refine_cut_trace. usage: leaf_trace_judge.py <out.json> <bench.json>..."""
import json, sys
from collections import Counter, defaultdict

R = [r for f in sys.argv[2:] for r in json.load(open(f))]; by = defaultdict(dict)
for r in R: by[(r["run"], r["t"], r["id"], r["draw"])][r["method"]] = r
new, old = [], []
for k, m in by.items():
    w, p = m["leaf_only"], m["present"]; old.append(p); new.append(w if w["ok"] or w["why"] == "WINDOW_OR_B8_VIOLATION" else p)


def leaves(Q):
    n = Counter((r["run"], r["t"], r["leaf"]) for r in Q if r.get("good")); return sorted({k[2] for k, c in n.items() if c >= 2})


sick = lambda Q: [r for r in Q if r["ok"] and r["leaf"] != "healthy"]
A = [r for r in new if r["ok"] and r["acted"]]; Ap = [r for r in old if r["ok"] and r["acted"]]; gn, go = sum(r["good"] for r in sick(A)), sum(r["good"] for r in sick(old)); ln, lo = leaves(A), leaves([r for r in old if r["ok"]])
near = [r for r in A if r["room_true"] < 9]; share = gn / max(len(sick(A)), 1)
row = lambda r: {k: r.get(k) for k in ("run", "t", "leaf", "draw", "by", "err", "pos", "room_said", "room_true", "good")}
out = dict(generator="tools/a5_sim/leaf_trace_judge.py", runs=sorted({k[0] for k in by}), pictures=len({k[:3] for k in by}), draws=len({k[3] for k in by}), pictures_of_sick_leaves=len({k[:3] for k, m in by.items() if m["present"]["leaf"] != "healthy"}),
           T1=dict(new_good=gn, present_good=go, verdict="PASS" if gn >= 1.5 * go and gn > 0 else "FAIL"), T2=dict(acted_on_sick=len(sick(A)), good=gn, share=round(share, 3), verdict="PASS" if share >= 0.8 else "FAIL"),
           T3=dict(nearer_than_9mm=len(near), verdict="PASS" if not near else "FAIL"), T4=dict(new=ln, present=lo, verdict="PASS" if len(ln) >= len(lo) + 1 else "FAIL"),
           present=dict(answers_on_sick=len(sick(old)), good=go, acted_on_sick=len(sick(Ap)), acted_good=sum(r["good"] for r in sick(Ap)), nearer_than_9mm_all=sum(r["ok"] and r["room_true"] < 9 for r in old), nearer_than_9mm_acted=sum(r["room_true"] < 9 for r in Ap)),
           acted_healthy=sum(r["leaf"] == "healthy" for r in A), not_good=[row(r) for r in sick(A) if not r["good"]], near_stem=[row(r) for r in near], no_answer=Counter(r["note"].replace("walk from the leaf: ", "")[:60] for r in (m["leaf_only"] for m in by.values()) if not r["ok"]).most_common())
json.dump(out, open(sys.argv[1], "w"), indent=1); print(json.dumps({k: v for k, v in out.items() if k != "no_answer"}, indent=None))
