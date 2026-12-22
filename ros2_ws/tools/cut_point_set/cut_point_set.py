#!/usr/bin/env python3
"""Fixed test set for the cut point. Every change of the camera program is scored on it BEFORE a mission, always on the same pictures.
  cut_point_set.py make  <folder with s<seed>_<stop>.pkl> <new set folder> <manifest.json>      once; never overwrites a set
  cut_point_set.py score <out.json> [--method present] [--quick] [--jobs 5] [--set <folder>] [--save-reference]
  cut_point_set.py real                                                                          the 24 marked stalks of the student's real recording 112103 (about 25 s)
  cut_point_set.py summary                                                                       sim_results/cut_point_set/SUMMARY.md from reference.json and score_*.json
"score" checks the checksum of every file, measures every record (one sick or healthy leaf, up to 12 close-ups, angle after angle as the robot does) and compares with the reference.
Exit code: 0 same or better, 1 worse or mixed, 2 the set is not the recorded one. --quick = the records of the stops in QUICK (about a minute), for work in between; the verdict needs the full set (about 9 minutes with 6 jobs).
SIMULATED pictures (greenhouses 2, 3, 5 to 11). They have all been used before: good for finding out that something got worse, NOT proof that a new method is better. That needs greenhouses nobody has
seen, and the real photos (tools/real_d405/eval_tracer.py)."""
import argparse, dataclasses, glob, hashlib, json, os, pickle, shutil, subprocess, sys, tempfile, time
os.environ.setdefault("OMP_NUM_THREADS", "1"); os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
from concurrent.futures import ProcessPoolExecutor
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE)); sys.path.insert(0, os.path.join(WS, "tools", "a5_sim"))
import new_plants_judge as J      # noqa: E402

SET, KEEP = os.path.expanduser("~/datasets/cut_point_set_v1"), os.path.join(WS, "sim_results", "cut_point_set"); MANIFEST, REFERENCE = os.path.join(KEEP, "manifest.json"), os.path.join(KEEP, "reference.json")
QUICK = ("s5_3", "s6_1", "s7_2", "s7_3", "s8_1", "s8_2", "s9_2", "s10_1", "s10_3", "s11_3")      # the stops that are done soonest: 27 records
sha = lambda f: hashlib.sha256(open(f, "rb").read()).hexdigest()


def plain(x):
    if isinstance(x, np.ndarray): return {"array": x.tolist()}
    if isinstance(x, np.generic): return x.item()
    if isinstance(x, dict): return {k: plain(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)): return [plain(v) for v in x]
    return x


def back(x):
    if isinstance(x, dict): return np.array(x["array"]) if set(x) == {"array"} else {k: back(v) for k, v in x.items()}
    return [back(v) for v in x] if isinstance(x, list) else x


def make(src, dst, manifest):
    if os.path.exists(dst) and os.listdir(dst): sys.exit(f"{dst} is not empty: a set is never changed, make a new version")
    os.makedirs(dst, exist_ok=True); n = dict(stops=0, records=0, healthy=0, pictures=0)
    for f in sorted(glob.glob(os.path.join(src, "s*_*.pkl"))):
        B = pickle.load(open(f, "rb")); name = os.path.basename(f)[:-4]; urdf = f"robot_{B['seed']}"; os.makedirs(os.path.join(dst, urdf), exist_ok=True); shutil.copy(os.path.join(B["model"], "robot_mission.urdf"), os.path.join(dst, urdf))
        arr, leaves = {}, []
        for i, L in enumerate(B["leaves"]):
            for k, p in enumerate(L["pictures"]): arr[f"d{i}_{k}"] = np.frombuffer(p["depth"], np.uint8)
            leaves.append({**{k: v for k, v in L.items() if k not in ("track", "pictures")}, "track": dataclasses.asdict(L["track"]), "pictures": [{k: v for k, v in p.items() if k != "depth"} for p in L["pictures"]]})
        np.savez(os.path.join(dst, name + ".npz"), **arr); out = {k: v for k, v in B.items() if k not in ("leaves", "intr", "model")}; out.update(robot=urdf, intr=dataclasses.asdict(B["intr"]), leaves=leaves)
        json.dump(plain(out), open(os.path.join(dst, name + ".json"), "w")); n["stops"] += 1; n["records"] += len(leaves); n["healthy"] += sum(L["leaf"] == "healthy" for L in leaves); n["pictures"] += len(arr)
    files = sorted(os.path.relpath(os.path.join(r, f), dst) for r, _, F in os.walk(dst) for f in F); os.makedirs(os.path.dirname(os.path.abspath(manifest)), exist_ok=True)
    json.dump(dict(set=os.path.basename(dst.rstrip("/")), made=time.strftime("%Y-%m-%d"), **n, sha256={f: sha(os.path.join(dst, f)) for f in files}), open(manifest, "w"), indent=1); print(n)


def check(folder, manifest):
    for f, h in json.load(open(manifest))["sha256"].items():
        p = os.path.join(folder, f)
        if not os.path.exists(p) or sha(p) != h: print(f"the test set is not the recorded one: {f}", file=sys.stderr); raise SystemExit(f"the test set is not the recorded one: {f}")


def load(folder, name):
    from greenhouse_a5_bringup import cam_gateway_core as C
    from greenhouse_perception.camera_model import Intrinsics
    B = back(json.load(open(os.path.join(folder, name + ".json")))); Z = np.load(os.path.join(folder, name + ".npz")); known = {f.name for f in dataclasses.fields(C.Track)}; B["intr"] = Intrinsics(**B["intr"]); B["model"] = os.path.join(folder, B.pop("robot"))
    for i, L in enumerate(B["leaves"]):
        L["track"] = C.Track(**{k: v for k, v in L["track"].items() if k in known})
        for k, p in enumerate(L["pictures"]): p["depth"] = Z[f"d{i}_{k}"].tobytes()
    return B


def one(job):
    folder, name, i, method = job; B = load(folder, name); kin, pl = J.planner(B); return J.judge(B, B["leaves"][i], method, kin, pl)


def count(rows):
    n = lambda o: sum(r["outcome"] == o for r in rows); c = dict(records=len(rows), right=n("right"), no_path=n("no path"), wrong=n("wrong"), healthy_cut=n("healthy leaf"), not_found=n("not found"), near_stem=n("near stem"), route_unclear=n("route unclear"))
    c["good"] = c["right"] + c["no_path"]; c["bad_cuts"] = c["wrong"] + c["healthy_cut"]; return c


def compare(ref, new, subset=False):
    """WORSE: more bad cuts, or fewer good points without fewer bad cuts. MIXED: fewer of both. The student decides about MIXED."""
    key = lambda r: (r["seed"], r["stop"], r["id"]); A, B = {key(r): r for r in ref}, {key(r): r for r in new}
    if not set(B) <= set(A) or (not subset and set(A) != set(B)): raise SystemExit("not the same records as the reference")
    a, b = count([A[k] for k in B]), count(new); dg, db = b["good"] - a["good"], b["bad_cuts"] - a["bad_cuts"]
    v = "WORSE" if db > 0 or (dg < 0 and db == 0) else "MIXED" if dg < 0 else "BETTER" if dg > 0 or db < 0 else "SAME"
    return dict(verdict=v, reference=a, now=b, changed=[dict(record=":".join(map(str, k)), leaf=B[k]["leaf"], was=A[k]["outcome"], now=B[k]["outcome"]) for k in B if A[k]["outcome"] != B[k]["outcome"]])


def summary(folder):
    ref = json.load(open(os.path.join(folder, "reference.json")))
    L = ["# Fixed test set for the cut point: scores", "", "Generated by `tools/cut_point_set/cut_point_set.py summary`. Simulated close-ups, one record per chosen leaf. All pictures have been used before: they show that",
         "something got worse, they do not prove that a new method is better.", "", "| Method | Right | Wrong | Healthy leaf cut | No answer | Bad cuts per right cut | Against the reference |", "|---|---|---|---|---|---|---|"]
    row = lambda name, c, v: f"| {name} | {c['good']} | {c['wrong']} | {c['healthy_cut']} | {c['records'] - c['good'] - c['bad_cuts']} | {round(c['bad_cuts'] / c['good'], 2) if c['good'] else '-'} | {v} |"
    L.append(row(ref["method"] + " (reference)", ref["count"], "-"))
    for f in sorted(glob.glob(os.path.join(folder, "score_*.json"))): r = json.load(open(f)); L.append(row(r["method"], count(r["rows"]), compare(ref["rows"], r["rows"], r["quick"])["verdict"] + (" (quick set)" if r["quick"] else "")))
    return "\n".join(L + ["", "BETTER / WORSE / MIXED: see `compare` in the tool. MIXED = fewer bad cuts and fewer right cuts: the student decides.", ""])


def compare_real(old, new):
    if len(old["stalks"]) != len(new["stalks"]): raise SystemExit("not the same marked stalks")
    f = lambda r: {k: v for k, v in r.items() if k != "ms"}
    return [dict(frame=a["frame"], was=f(a), now=f(b)) for a, b in zip(old["stalks"], new["stalks"]) if f(a) != f(b)]


def real():
    """The graded real recording again, with the settings of its grading. Exit code 1 = at least one stalk changed: look at them."""
    old = json.load(open(os.path.join(WS, "real_results", "stalk_tracer", "grading_112103.json"))); D = os.path.expanduser("~/datasets/d405_tomato_field"); out = os.path.join(tempfile.mkdtemp(), "real.json")
    subprocess.run([sys.executable, "-W", "ignore", os.path.join(WS, "tools", "real_d405", "eval_tracer.py"), D + "/20261217_112103.db3", D + "/marks_112103.json", out, "--seed", str(old["seed"]), "--fuse", str(old["fuse"])], check=True, stdout=subprocess.DEVNULL)
    new = json.load(open(out)); ch = compare_real(old, new); print(json.dumps(dict(changed_stalks=len(ch), of=len(old["stalks"]), was={k: old[k] for k in ("answers", "G1", "G2", "G3", "G5")}, now={k: new[k] for k in ("answers", "G1", "G2", "G3", "G5")}, changed=ch), indent=1)); sys.exit(bool(ch))


def main():
    ap = argparse.ArgumentParser(); sub = ap.add_subparsers(dest="cmd", required=True); m = sub.add_parser("make"); [m.add_argument(x) for x in ("src", "dst", "manifest")]
    s = sub.add_parser("score"); s.add_argument("out"); s.add_argument("--method", default="present", choices=sorted(J.METHODS)); s.add_argument("--quick", action="store_true"); s.add_argument("--jobs", type=int, default=6); s.add_argument("--set", default=SET); s.add_argument("--save-reference", action="store_true")
    sub.add_parser("real"); sub.add_parser("summary"); a = ap.parse_args()
    if a.cmd == "real": return real()
    if a.cmd == "summary": t = summary(KEEP); open(os.path.join(KEEP, "SUMMARY.md"), "w").write(t); return print(t)
    if a.cmd == "make": return make(a.src, a.dst, a.manifest)
    try: check(a.set, MANIFEST)
    except SystemExit: sys.exit(2)
    names = [os.path.basename(f)[:-5] for f in sorted(glob.glob(os.path.join(a.set, "s*_*.json")))]; names = [n for n in names if not a.quick or n in QUICK]; t0 = time.time()
    jobs = [(a.set, n, i, a.method) for n in names for i in range(len(json.load(open(os.path.join(a.set, n + ".json")))["leaves"]))]
    if os.path.exists(REFERENCE):                                    # the longest first, so that no job is left alone at the end
        known = {(f"s{r['seed']}_{r['stop']}", r["id"]): r["s"] for r in json.load(open(REFERENCE))["rows"]}; ids = {n: [L["id"] for L in json.load(open(os.path.join(a.set, n + ".json")))["leaves"]] for n in names}
        jobs.sort(key=lambda j: -known.get((j[1], ids[j[1]][j[2]]), 1e9))
    with ProcessPoolExecutor(a.jobs) as ex: rows = sorted(ex.map(one, jobs), key=lambda r: (r["seed"], r["stop"], r["id"]))
    res = dict(generator="tools/cut_point_set/cut_point_set.py", method=a.method, quick=a.quick, seconds=round(time.time() - t0), count=count(rows), rows=rows)
    if a.save_reference:
        if a.quick: sys.exit("the reference needs the full set")
        os.makedirs(KEEP, exist_ok=True); json.dump(res, open(REFERENCE, "w"), indent=1)
    else: res["comparison"] = compare(json.load(open(REFERENCE))["rows"], rows, a.quick)
    json.dump(res, open(a.out, "w"), indent=1); print(json.dumps({k: v for k, v in res.items() if k != "rows"}, indent=1)); sys.exit(res.get("comparison", {}).get("verdict") in ("WORSE", "MIXED"))


if __name__ == "__main__":
    main()
