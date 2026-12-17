#!/usr/bin/env python3
"""Assemble sim_results/mujoco_deployable/results.json from the runs listed in runs.json (the campaign manifest).

  python3 analyze.py          (system Python 3.10, ROS workspace sourced)

arm: analyze_arm.analyze_run per group (T1-T7, P1-P5, T5 verdict with and without P3b), base: analyze_base.analyze_run per scenario,
sensitivity: each S case against the nominal run on the same subset (a flipped verdict = "not robust"), S9 against the nominal (a flipped verdict =
"depends on the base hold"), smoke cut, validity (V4-V7 per run, temperatures), comparison with the effort-PID record. No number is typed."""
import json, math, os, sys, time
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import dcommon as D
import analyze_arm as AA

OUT = D.OUT; RUNS = os.path.join(OUT, "runs")
SUBSET = [0, 12, 18, 20, 25]


def final_dir(m, rid):
    f = m.get(rid, {}).get("final"); return os.path.join(RUNS, f) if f else None


def arm_nominal(m):
    R = {"groups": {}}; T5 = []
    for g in ("a1", "a2", "steps", "a3", "s2", "task_M2b.2", "task_M3d-cal", "task_M2b.2_nopath", "task_M3d-cal_nopath"):
        d = final_dir(m, f"arm_{g}")
        if not d: continue
        o = AA.analyze_run(d); R["groups"][g] = dict(meta=o["meta"], parked=o["parked"], F2_resync_total=o["F2_resync_total"], clamp_total=o["meta"]["valid"]["clamp_total"],
                                                      truth_time_check_ms=o["truth_time_check_ms"])
        for k in ("T1", "T2", "T3", "T4", "T6"):
            if k in o: R[k] = o[k]
        if "T5" in o: T5 += o["T5"]
    R["T5np"] = [x for x in T5 if x["label"] == "T5np"]; T5 = [x for x in T5 if x["label"] != "T5np"]; R["T5"] = T5
    R["T5np_verdict"] = {m_: AA.t5_verdict([dict(x, label="T5") for x in R["T5np"] if x["method"] == m_]) for m_ in ("M2b.2", "M3d-cal") if any(x["method"] == m_ for x in R["T5np"])}
    tt = [x for x in T5 if x["label"] == "T5"]; R["T5_verdict"] = {}
    for meth in ("M2b.2", "M3d-cal"):
        rows = [x for x in tt if x["method"] == meth]
        if rows: R["T5_verdict"][meth] = AA.t5_verdict(rows)
    R["T5_verdict"]["all"] = AA.t5_verdict(tt) if tt else {}
    v5 = {x["label"]: x["code_approach"] for x in T5 if x["label"].startswith("V5")}
    if v5: R["V5"] = dict(codes=v5, PASS=bool(v5.get("V5_real") == 0 and v5.get("V5_impossible") == -4))
    if "T6" in R:
        t6 = [x for x in R["T6"] if not x.get("bridged")]
        R["T6_verdict"] = dict(n=len(t6), pass_with_P3b=sum(x["PASS_with_P3b"] for x in t6), pass_without_P3b=sum(x["PASS_without_P3b"] for x in t6), bridged=sum(1 for x in R["T6"] if x.get("bridged")))
    blocks = {k: R[k] for k in ("T2", "T5", "T6") if k in R}; R["T7"] = AA.t7(blocks)
    R["F2"] = dict(resync_total={g: v["F2_resync_total"] for g, v in R["groups"].items()}, PASS=bool(all(v["F2_resync_total"] == 0 for v in R["groups"].values())))
    R["parked"] = {g: v["parked"] for g, v in R["groups"].items()}
    return R


def base_runs(m):
    import analyze_base as AB
    R = {}
    for rid, rec in m.items():
        if not rid.startswith("base_") or not rec.get("final"): continue
        try: R[rid] = AB.analyze_run(os.path.join(RUNS, rec["final"]))
        except Exception as e:      # noqa: BLE001
            R[rid] = dict(error=repr(e))
    checks = [dict(c, run=rid) for rid, r in R.items() for c in r.get("checks", [])]
    cnt = {s: sum(c["result"] == s for c in checks) for s in ("PASS", "FAIL", "reported", "not measured")}
    return dict(runs=R, checks=checks, count=cnt)


def key(c): return (c["id"], c["case"], c["quantity"])


def sens(m, arm, base):
    S = {}
    for rid, rec in m.items():
        if not rid.startswith("sens_") or not rec.get("final"): continue
        cid = rec["spec"]["sens"]; S.setdefault(cid, dict(desc=rec["spec"].get("desc", ""), sets=rec["spec"].get("sets", ""), env=rec["spec"].get("env", {})))
        d = os.path.join(RUNS, rec["final"])
        if rid.endswith("_arm"):
            o = AA.analyze_run(d); rows = [x for x in o["T5"] if x["label"] == "T5np" and x["i"] in SUBSET]       # amendment A8: the subset is run without the JTC path tolerance (nominal T5 aborts every approach)
            nom = {x["i"]: x for x in arm.get("T5np", []) if x["method"] == "M2b.2" and x["i"] in SUBSET}
            per = []; flips = []
            for x in rows:
                n = nom.get(x["i"])
                if n is None: continue
                diff = {k: (x[k] != n[k]) for k in ("P1", "P2", "P3a", "P4", "P5", "R3", "PASS_with_P3b", "PASS_without_P3b")}
                per.append(dict(i=x["i"], tcp_err_mm=x["tcp_err_mm"], nominal_tcp_err_mm=n["tcp_err_mm"], pitch_err_deg=x["pitch_err_deg"], nominal_pitch_err_deg=n["pitch_err_deg"],
                                wrist_truth_minus_cmd_deg=x["wrist_truth_minus_cmd_deg"], resync=x["resync"], slips=sum(x["slips"]), clamp_count=x["clamp_count"], line_dev_max_mm=x["line_dev_max_mm"],
                                max_pct_Tpo=x["max_pct_Tpo"], verdict_diff=[k for k, v in diff.items() if v], PASS_without_P3b=x["PASS_without_P3b"], nominal_PASS_without_P3b=n["PASS_without_P3b"]))
                flips += [(x["i"], k) for k, v in diff.items() if v]
            S[cid]["arm"] = dict(run=rec["final"], per_target=per, flips=flips, n=len(rows), verdict_without_P3b=bool(rows and all(x["PASS_without_P3b"] for x in rows)),
                                 verdict_with_P3b=bool(rows and all(x["PASS_with_P3b"] for x in rows)), parked=o["parked"],
                                 V4=o["meta"]["V4"]["PASS"], V6=o["meta"]["valid"]["V6"]["PASS"])
        else:
            import analyze_base as AB
            o = AB.analyze_run(d); nomc = {key(c): c for c in base["checks"] if c["run"] == "base_steer_empty" and ("+15" in c["case"] or "-15" in c["case"] or "15 deg" in c["case"])}
            fl = []; rows = []
            for c in o["checks"]:
                n = nomc.get(key(c));
                if n is None: continue
                rows.append(dict(id=c["id"], case=c["case"], sim=c["sim"], nominal=n["sim"], result=c["result"], nominal_result=n["result"]))
                if c["result"] != n["result"]: fl.append((c["id"], c["case"]))
            S[cid]["base"] = dict(run=rec["final"], rows=rows, flips=fl, V4=o["meta"]["V4"]["PASS"], V6=o["meta"]["valid"]["V6"]["PASS"])
        S[cid]["not_robust"] = bool(S[cid].get("arm", {}).get("flips") or S[cid].get("base", {}).get("flips"))
    if "S9" in S: S["S9"]["depends_on_base_hold"] = S["S9"]["not_robust"]
    return S


def validity(m):
    runs = {}
    for rid, rec in m.items():
        for att in rec.get("attempts", []):
            runs[att["tag"]] = dict(id=rid, **{k: att.get(k) for k in ("valid", "V4", "V6", "V7", "rtf_min", "lag_max_ms", "heat_abort", "temp_max", "rc", "error", "wall_s")})
            dd = os.path.join(RUNS, att["tag"])
            if att.get("valid") and os.path.exists(os.path.join(dd, "rec.npz")):          # V6 / V7 recomputed with the current rules of dcommon.validity
                v = D.validity(dd, induced=("watchdog",) if "watchdog" in rid else ()); runs[att["tag"]].update(V6=v["V6"]["PASS"], V7=v["V7"]["PASS"], V6_detail=v["V6"], V7_detail=v["V7"])
    ok = [r for r in runs.values() if r.get("valid")]
    return dict(per_run=runs, n_runs=len(runs), n_invalid=sum(1 for r in runs.values() if not r.get("valid")),
                rtf_min_all_valid=min((r["rtf_min"] for r in ok if r.get("rtf_min") is not None), default=None), lag_max_all_valid_ms=max((r["lag_max_ms"] for r in ok if r.get("lag_max_ms") is not None), default=None),
                temp_max_all=max((r["temp_max"] for r in runs.values() if r.get("temp_max") is not None), default=None),
                V6_failures=[t for t, r in runs.items() if r.get("valid") and not r.get("V6")], V7_failures=[t for t, r in runs.items() if r.get("valid") and not r.get("V7")])


def record_comparison(arm, base):
    out = {}
    try:
        rec = json.load(open(os.path.join(D.WS, "sim_results", "mujoco_arm_tuned", "results.json")))
    except OSError: return out
    t5 = []
    for x in arm.get("T5", []):
        if x["label"] != "T5": continue
        r = next((y for y in rec["T5"] if y["label"] == "T5" and y["method"] == x["method"] and y["i"] == x["i"]), None)
        if r: t5.append(dict(method=x["method"], i=x["i"], new_tcp_mm=x["tcp_err_mm"], rec_tcp_mm=r["tcp_err_mm"], new_line_mm=x["line_dev_max_mm"], rec_line_mm=r["line_dev_max_mm"],
                             new_load_pct=x["max_pct_Tpo"], rec_load_pct=r["max_load_pct"], new_pass=x["PASS_without_P3b"], rec_pass=r["PASS"], same_verdict=bool(x["PASS_without_P3b"] == r["PASS"])))
    out["T5"] = t5
    t2 = []
    for name, mv in arm.get("T2", {}).items():
        r = rec["T2"].get(name.replace("all_quintic", "all_quintic"))
        if not r: continue
        for j, d in mv["joints"].items():
            if d.get("moving") and j in r["joints"] and r["joints"][j].get("moving"):
                t2.append(dict(move=name, joint=j, new_err_peak=d["err_peak"], rec_err_peak=r["joints"][j]["err_peak"], new_err_final=d["err_final"], rec_err_final=r["joints"][j]["err_final"],
                               new_pass=d["PASS"], rec_pass=r["joints"][j]["PASS"]))
    out["T2"] = t2
    out["T4"] = [dict(i=x["i"], new_mm=x["err_mm"], rec_mm=r["err_mm"], new_pass=x["PASS"], rec_pass=r["PASS"]) for x in arm.get("T4", []) for r in rec["T4"] if r["i"] == x["i"]]
    out["T6"] = [dict(i=x["i"], new_tcp_mm=x["tcp_err_mm"], rec_tcp_mm=r["tcp_err_mm"], new_pass=x["PASS_without_P3b"], rec_pass=r["PASS"]) for x in arm.get("T6", []) if not x.get("bridged")
                 for r in rec["T6"] if r["i"] == x["i"] and not r.get("bridged")]
    try:
        rb = json.load(open(os.path.join(D.WS, "sim_results", "mujoco_base", "results.json")))["checks"]
        bc = []
        for c in base.get("checks", []):
            r = next((y for y in rb if (y["id"], y["case"], y["quantity"]) == key(c)), None)
            if r is None: r = next((y for y in rb if y["id"] == c["id"] and y["case"] == c["case"]), None)
            if r: bc.append(dict(id=c["id"], case=c["case"], quantity=c["quantity"], new=c["sim"], rec=r["sim"], new_result=c["result"], rec_result=r["result"], same=bool(c["result"] == r["result"])))
        out["base"] = bc
    except OSError: pass
    return out


def main():
    m = json.load(open(os.path.join(OUT, "runs.json")))
    arm = arm_nominal(m); base = base_runs(m); sn = sens(m, arm, base) if any(k.startswith("sens_") for k in m) else {}
    smoke = None
    if m.get("smoke_cut", {}).get("final"):
        p = os.path.join(RUNS, m["smoke_cut"]["final"], "smoke.json")
        if os.path.exists(p): smoke = json.load(open(p))
    R = dict(date=time.strftime("%Y-%m-%d %H:%M:%S"), git=D.git_commit(), rules="sim_results/mujoco_deployable/RULES.md", ros_domain_id=D.DOMAIN, arm=arm, base=base, sensitivity=sn, smoke_cut=smoke,
             validity=validity(m), comparison=record_comparison(arm, base))
    extra = os.path.join(OUT, "validity_checks.json")
    if os.path.exists(extra): R["validity_checks"] = json.load(open(extra))
    diag = os.path.join(RUNS, "diag_idle_after_drive", "diag.json")
    if os.path.exists(diag): R["diagnostics"] = dict(idle_wheel_speed_after_drive=json.load(open(diag)))
    json.dump(R, open(os.path.join(OUT, "results.json"), "w"), indent=1, default=lambda o: o.tolist() if hasattr(o, "tolist") else (o.item() if hasattr(o, "item") else str(o)))
    print("wrote results.json:", {k: (len(v) if hasattr(v, "__len__") else v) for k, v in R.items() if k in ("arm", "base", "sensitivity")})


if __name__ == "__main__": main()
