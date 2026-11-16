"""Collect every number the deck shows from the result files (no hand-typed numbers)."""
import json, os, sys, math, numpy as np, yaml
SRC = "/home/ahmednouh/Assem6_urdf/docs/model_src/build_compare_pdf.py"
code = open(SRC).read(); code = code[:code.index("# ====================================================================== figures")]
g = {"__file__": SRC, "__name__": "x"}; exec(compile(code, SRC, "exec"), g)
ST, R, WS, JL, C = g["ST_"], g["R"], g["WS"], g["JL"], g["C"]
med, mx = g["med"], g["mx"]
SR = os.path.join(WS, "sim_results"); J = lambda *p: json.load(open(os.path.join(SR, *p)))
out = {}
# ---- methods
M = {}
for m, s in ST.items():
    s1 = R[m]["S1"]
    fail = []
    for i, (r, t) in enumerate(zip(s1, s["task_list"])):
        if t: continue
        mv, ap = r["move"], r.get("approach", {})
        why = ("move: no plan" if not mv.get("found") else "move collides" if not mv.get("collision_free", True)
               else "approach: no plan" if not ap.get("found") else "pitch" if ap.get("end_pitch_err_deg", 99) > 1 else "line" if ap.get("line_dev_mm", 99) > 1 else "other")
        fail.append([i, why])
    M[m] = dict(n=s["n"], task=s["task"], task6=s["task6"], r6_viol=s["r6_viol"], path_cf=s["path_cf"], path_found=s["path_found"],
                path_collides=s["path_collides"], appr_found=s["appr_found"], pitch_ok=s["pitch_ok"], straight_ok=s["straight_ok"],
                comp_med=med(s["comp"]), comp_max=mx(s["comp"]), dur_med=med(s["duration"]),
                pitch_err_max=mx(s["end_pitch_err_deg"]), pitch_err_med=med(s["end_pitch_err_deg"]), line_dev_max=mx(s["line_dev_mm"]),
                pos_err_max=mx(s["end_pos_err_mm"]), ex_n=s["ex_n"], ex_R4=s["ex_R4"], ex_R5=s["ex_R5"], s2_cf=s["s2_cf"], s2_n=s["s2_n"],
                s2_collide=s["s2_collide"], repeat_max=s["repeat_max"], fail=fail, kin=R[m]["kinematics"])
    if m == "M2c": M[m].update(goal_fail_pre=s["goal_fail_pre"], goal_calls_med=med(s["goal_calls"]))
out["M"] = M
out["M2_goal_coll"], out["M2_lin_fail"], out["M3_chomp_coll"] = g["M2_GOAL_COLL"], g["M2_LIN_FAIL"], g["M3_CHOMP_COLL"]
out["pose_goal_test"] = g["POSE"]
out["n_targets"] = g["NT"]
# ---- joint limits
out["limits"] = {j: dict(v=JL[j]["max_velocity"], a=JL[j]["max_acceleration"]) for j in C.ARM}
# ---- stage B: IK solvers and planners
B1 = J("stage_b", "b1_ik.json")
out["ik"] = {k: dict(ok=sum(r["ok"] for r in v), n=len(v), t_med=float(np.median([r["t"] for r in v if r["ok"]])),
                     pitch_max=float(max(r["pitch_err_deg"] for r in v if r["ok"])), pitch_med=float(np.median([r["pitch_err_deg"] for r in v if r["ok"]])),
                     pos_max=float(max(r["pos_err"] for r in v if r["ok"]))) for k, v in B1.items()}
B2 = J("stage_b", "b2_plan.json")
out["planners"] = {k: dict(ok=sum(r["ok"] for r in v), n=len(v), cf=sum(r.get("collision_free", False) for r in v if r["ok"]),
                           t_med=float(np.median([r["plan_time"] for r in v if r["ok"]])), dur_med=float(np.median([r["duration"] for r in v if r["ok"]])),
                           jerk_med=float(np.median([r["peak_jerk"] for r in v if r["ok"]])),
                           rep=float(max([r.get("repeat_diff") or 0 for r in v if r["ok"]]))) for k, v in B2["B2"].items()}
L = B2["LIN"]; out["lin"] = {k: dict(ok=sum(r["ok"] for r in v), n=len(v), dev_max=float(max([r["max_dev_mm"] for r in v if r["ok"]] or [0])),
                                      pitch_max=float(max([r["pitch_drift_deg"] for r in v if r["ok"]] or [0]))) for k, v in L.items()}
# ---- analytic IK accuracy (stage A0)
a0 = J("stage_a", "a0_ik.json"); out["a0"] = {k: v for k, v in a0.items() if not isinstance(v, (list, dict))}
# ---- singularity
S = J("singularity", "results.json")
out["sing"] = dict(structure=S["structure"], radii=S["radii"], ready=S["ready_pose"], paths=S["paths"])
T = S["targets"]; crit = [t for t in T if t["acc_ratio"] > 1.0]
out["sing"]["n_crit"] = len(crit)
out["sing"]["targets"] = [dict(i=t["i"], r=t["r_from_shoulder"], sin_phi=t["sin_phi_cut"], smin=t["sigma"][1], smax=t["sigma"][0], cond=t["cond"],
                               acc=t["acc_ratio"], speed=t["speed_ratio"], joint=t["acc_joint"]) for t in T]
FX = {d["i"]: d for d in S["approach_fixes"]}
out["sing"]["fix"] = [dict(i=t["i"], dx=FX[t["i"]]["dx"], acc_before=FX[t["i"]]["acc_before"], acc_after=FX[t["i"]]["acc_after"],
                           r_after=FX[t["i"]]["r_after"], scale=FX[t["i"]]["lin_scale_needed"]) for t in crit]
out["sing"]["acc_after_max_all"] = max(d.get("acc_after", 0) for d in S["approach_fixes"])
LC = J("singularity", "lin_check.json"); out["sing"]["lin_before"] = sum(x["as_planned"] for x in LC); out["sing"]["lin_after"] = sum(x["base_shifted"] for x in LC); out["sing"]["lin_n"] = len(LC)
out["sing"]["lin_new_fail"] = [x["i"] for x in LC if x["as_planned"] and not x["base_shifted"]]
# DLS per-direction numbers for the two reference targets (0.1 m/s commanded along the weak direction)
v = 0.1; el = JL["elbow_joint"]["max_velocity"]
def dlsrow(t, lam): s = t["sigma"][1]; return dict(rate=v * s / (s * s + lam * lam), tool=1000 * v * s * s / (s * s + lam * lam))
refs = [T[3], max(T, key=lambda t: t["acc_ratio"])]
out["dls_demo"] = dict(v=v, elbow_vlim=el, rows=[dict(i=t["i"], smin=t["sigma"][1], **{f"l{l}": dlsrow(t, l) for l in (0.0, 0.02, 0.05)}) for t in refs])
# calibration
CAL = J("comparison", "dls_calibration.json"); out["cal"] = dict(n=CAL["n"], grid=CAL["grid"], n_settings=len(CAL["rows"]), sel=CAL["selected"]["prm"],
    sel_success=CAL["selected"]["success"], sel_dur=CAL["selected"]["dur_med"], best=max(r["success"] for r in CAL["rows"]),
    first=next(r["success"] for r in CAL["rows"] if r["prm"] == dict(eps=0.09, lmax=0.05, K=10.0)))
out["bands"] = J("comparison", "dls_calibration_bands.json")
# critical targets per method: planned demand
def demand(m, i):
    s = R[m]["S1"][i]; a = s.get("approach", {})
    if not a.get("found"): return None
    A = np.abs(np.array(a["traj"]["A"])); V = np.abs(np.array(a["traj"]["V"]))
    return dict(acc=float((A / g["ALIM"]).max()), vel=float((V / g["VLIM"]).max()), dev=a["line_dev_mm"], dur=a["duration"])
CR = [t["i"] for t in crit]
out["crit"] = {m: {i: demand(m, i) for i in CR} for m in ["M1", "M3", "M2b.2", "M3d", "M3d-cal"] if m in R}
out["crit_ids"] = CR
out["gz"] = dict(M1=J("singularity", "gazebo_m1_targets.json"), M3d=J("singularity", "gazebo_M3d_targets.json"), M3dcal=J("singularity", "gazebo_M3d-cal_targets.json"))
FF = {}
for f in os.listdir(os.path.join(SR, "singularity", "ff_test")): FF[f[3:-5]] = J("singularity", "ff_test", f)
out["ff"] = FF
out["parking"] = J("singularity", "parking.json"); out["sweep"] = J("singularity", "parking_sweep.json")
out["ver"] = g["VER"] if isinstance(g["VER"], dict) else {}
# ---- comparison videos: planned outcome + measured in the recording, posters
import subprocess
sys.path.insert(0, os.path.join(WS, "tools", "comparison")); import record_videos as RV
VD = os.path.join(SR, "comparison", "videos"); PO = os.path.join(os.path.dirname(os.path.abspath(__file__)), "posters"); os.makedirs(PO, exist_ok=True)
vids = {}
for m in RV.METHODS:
    Mv, js = RV.load(m); t, dev, perr, acc = RV.series(m, Mv, js); ev = Mv["events"]; per = {}
    for k in RV.TARGETS:
        o = RV.outcome(m, k); a_ = next((e for e in ev if e.get("target") == k and e["label"] == "approach"), None)
        b_ = next((e for e in ev if e.get("target") == k and e["label"] == "cut"), None)
        if a_ and b_:
            mm = (t >= a_["t"]) & (t <= b_["t"]); o["gz_dev"] = float(np.nanmax(dev[mm])); o["gz_pitch"] = float(perr[mm][-1])
        per[str(k)] = o
    f = os.path.join(VD, f"{m}.mp4"); d = float(subprocess.check_output(["ffprobe", "-v", "error", "-show_entries", "format=duration", "-of", "csv=p=0", f]))
    e20 = next(e for e in ev if e.get("target") == 20 and e["label"] == "plan")       # poster: during target 20
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-ss", str(0.55 * d), "-i", f, "-frames:v", "1", "-vf", "scale=960:-1", os.path.join(PO, f"{m}.png")], check=True)
    vids[m] = dict(file=f, poster=os.path.join(PO, f"{m}.png"), dur=d, targets=per)
for k in RV.TARGETS:
    f = os.path.join(VD, f"compare_target{k}.mp4")
    subprocess.run(["ffmpeg", "-v", "error", "-y", "-sseof", "-0.6", "-i", f, "-frames:v", "1", "-vf", "scale=960:-1", os.path.join(PO, f"compare_target{k}.png")], check=True)
    vids[f"compare_target{k}"] = dict(file=f, poster=os.path.join(PO, f"compare_target{k}.png"))
out["videos"] = vids; out["video_targets"] = RV.TARGETS
json.dump(out, open(os.path.join(os.path.dirname(__file__), "deck_data.json"), "w"), indent=1, default=float)
print("ok", {m: (M[m]["task"], M[m]["task6"]) for m in M}, "crit", CR)
