#!/usr/bin/env python3
"""Fault table campaign report (rules FI1-FI5 of sim_results/fault_injection/RULES.md). usage: python3 report.py <out.json> [runs dir]"""
import glob, json, os, sys
import numpy as np

out = sys.argv[1]; R = sys.argv[2] if len(sys.argv) > 2 else os.path.expanduser("~/.ros/a5_runs"); SAFE = {"F1", "F2", "F3", "F4", "F5", "F8", "F9"}; rows = []
for d in sorted(glob.glob(os.path.join(R, "fi_F*_*"))):
    if not os.path.isfile(os.path.join(d, "inject.json")): continue
    inj = json.load(open(os.path.join(d, "inject.json"))); t0 = inj["t_ros"]; f = inj["fault"]
    bt = [json.loads(l) for l in open(os.path.join(d, "bt_events.jsonl"))] if os.path.isfile(os.path.join(d, "bt_events.jsonl")) else []
    ss = [e["t_ros"] for e in bt if e.get("name") == "SafeStop" and e.get("status") == "RUNNING" and e["t_ros"] >= t0 - 0.05]
    pre = [e["t_ros"] for e in bt if e.get("name") == "SafeStop" and e.get("status") == "RUNNING" and e["t_ros"] < t0 - 0.05]   # already stopped before the injection (amendment 2)
    ev = [json.loads(l) for l in open(os.path.join(d, "events.jsonl"))]
    js = [(e["t_sim"], e["t_wall"], np.abs(np.array(e["qd"][:4], float))) for e in ev if e.get("src") == "js" and e.get("qd")]
    if f == "F5": js += [(e["t_sim"], e["t_wall"], np.abs(np.array(e["vel"][:4], float))) for e in ev if e.get("src") == "jtc" and e.get("vel") and e["t_sim"] >= t0]   # /joint_states is silent: the arm controller's state (amendment 3)
    after = [(t, v) for t, _, v in js if t >= t0]; lim = np.array([0.005, 0.02, 0.02, 0.02])
    halt = next((t for t, v in after if (v <= lim).all()), None); moved_after = max((float(v.max()) for t, v in after if halt and t > halt + 0.5), default=0.0)
    pv = [e for e in ev if e.get("src") == "safety" and e.get("t_sim", 0) >= t0]
    s = np.array([(a, b) for a, b, _ in js]); rtf = float(np.polyfit(s[:, 1], s[:, 0], 1)[0]) if len(s) > 50 else None
    r = dict(run=os.path.basename(d), fault=f, safe_stop_after_s=round(ss[0] - t0, 3) if ss else None, halted_after_s=round(halt - t0, 3) if halt else None, max_speed_after_halt=round(moved_after, 4),
             arm_position_invalid=any(not e.get("pv_arm", True) for e in pv), rtf=round(rtf, 3) if rtf else None, blacklist_events=sum(1 for e in ev if "blacklist" in json.dumps(e).lower() and e.get("t_sim", 0) >= t0))
    if f in SAFE:
        r["FI1"] = bool(ss) and (f != "F4" or r["arm_position_invalid"]); r["FI2"] = bool(ss) and ss[0] - t0 <= 1.0; r["FI3"] = halt is not None and halt - t0 <= 1.5; r["FI4"] = moved_after <= 0.05
    elif f == "F6": r["FI1"], r["FI1_first_rule"] = bool(ss), not ss        # SafeStop (student 2026-12-18, amendment 4); first rule: no SafeStop, the leaf is skipped
    elif f == "F10":                                                                  # camera check before the drive (amendment 5)
        g = np.array([(e["x"], e["y"]) for e in ev if e.get("src") == "gt" and e["t_sim"] >= t0]); r["drive_goals_after"] = sum(1 for e in bt if e.get("name") == "DriveSegment" and e.get("status") == "RUNNING" and e["t_ros"] >= t0)
        r["base_moved_mm"] = round(1e3 * float(np.linalg.norm(g - g[0], axis=1).max()), 2) if len(g) else None; r["reason_told"] = any(e.get("src") == "bt_status" and e.get("t_sim", 0) >= t0 and "PerceptionReady" in e.get("text", "") for e in ev)
        r["FI1"] = bool(ss) and r["drive_goals_after"] == 0 and r["base_moved_mm"] is not None and r["base_moved_mm"] < 5.0 and r["reason_told"]
    r["safe_stop_before_injection_s"] = round(pre[0], 3) if pre else None
    r["injected"] = inj.get("effect") if f == "F5" else inj.get("effect", True)                  # F5 needs the checked proof (amendment 3)
    r["valid"] = r["rtf"] is not None and r["rtf"] >= 0.95 and not pre and bool(r["injected"]); rows.append(r)
summ = {}
for f in sorted({r["fault"] for r in rows}):
    g = [r for r in rows if r["fault"] == f and r["valid"]]; summ[f] = dict(valid_runs=len(g), invalid_runs=sum(1 for r in rows if r["fault"] == f and not r["valid"]), not_injected=sum(1 for r in rows if r["fault"] == f and not r["injected"]), already_stopped=sum(1 for r in rows if r["fault"] == f and r["safe_stop_before_injection_s"] is not None),
        **{k: f"{sum(r.get(k, False) for r in g)} of {len(g)}" for k in ("FI1", "FI1_first_rule", "FI2", "FI3", "FI4") if any(k in r for r in g)},
        safe_stop_s_max=max((r["safe_stop_after_s"] for r in g if r["safe_stop_after_s"] is not None), default=None))
json.dump(dict(generator="tools/fault_injection/report.py", summary=summ, runs=rows), open(out, "w"), indent=1); print(json.dumps(summ, indent=1))
