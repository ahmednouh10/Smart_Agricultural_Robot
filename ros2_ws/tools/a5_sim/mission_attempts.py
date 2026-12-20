"""One line per locked leaf and per finished cutting attempt of a running camera mission (reads the log only; names from the truth, for the reader). usage: mission_attempts.py <run> [skip] [once]"""
import json, os, sys, time
import numpy as np
R = os.path.expanduser(f"~/.ros/a5_runs/{sys.argv[1]}/"); skip = int(sys.argv[2]) if len(sys.argv) > 2 else 0; once = len(sys.argv) > 3
while not os.path.exists(R + "events.jsonl") or not os.path.exists(R + "model/robot_mission.aisle.json"): time.sleep(5)
man = json.load(open(R + "model/robot_mission.aisle.json")); T = {t["id"]: np.array(t["cut_point_world"]) for a in man["areas"] for s in a["sides"].values() for t in s}
cur, stop, n, f, low = {}, 0, 0, open(R + "events.jsonl"), 0
new = lambda: dict(angles=0, notes=[], blade=False, cut=None, t0=None)
def name(c):
    if c is None: return "place not measured"
    e, i = min((float(np.linalg.norm((np.array(c) - p) * [.6, .6, 1])), i) for i, p in T.items()); return f"near sick leaf {i}" if e < .05 else "not near a sick leaf (probably healthy)"
def end(lid, how, t):
    global n; a = cur.pop(lid, new()); n += 1
    if n > skip: print(f"attempt {n} | {t / 60:.0f} min | stop {stop} | {lid} | {name(a['cut'])} | angles {a['angles']} | {'; '.join(a['notes'][-6:]) or 'no picture'} | {'blade closed' if a['blade'] else 'no cut'} | {how}", flush=True)
while True:
    l = f.readline()
    if not l or not l.endswith("\n"):
        if once: break
        if l: f.seek(f.tell() - len(l.encode()))
        if os.path.exists(R + "SAFE_STOPPED") and low < 9: low = 9; print("SAFE STOP", flush=True)
        if os.path.exists(R + "STOPPED"): print("mission ended:", open(R + "STOPPED").read().strip(), flush=True); break
        if os.path.exists(R + "SAFE_STOPPED") and low < 9: low = 9; print("SAFE STOP", flush=True)
        time.sleep(3); continue
    if '"src":"js"' in l or '"src":"jtc"' in l or '"src":"tcp"' in l or '"src":"gt"' in l: continue
    try: d = json.loads(l)
    except ValueError: continue
    k, lid, t = d.get("kind"), d.get("leaf"), d.get("t_sim", 0)
    if k == "locked": print(f"LOCKED {lid} ({t / 60:.0f} min): {d['disease']}, confidence {d['confidence']:.2f}, {name(d['joint_odom'])}", flush=True) if n >= skip else None
    elif k == "stem_obstacles" and not d.get("ok"): print(f"stem obstacles {d.get('side')}: FAILED {d.get('note', '')}", flush=True)
    elif k == "station": stop = d.get("station"); print(f"arrived at stop {stop} ({t / 60:.0f} min)", flush=True) if n >= skip else None
    elif k == "next_target" and d.get("found"): cur.setdefault(lid, new())["cut"] = d["cut_odom"]
    elif k == "look_pose" and d.get("ok") and not d.get("again"): a = cur.setdefault(lid, new()); a["angles"] += 1; last = lid
    elif k == "look_pose" and not d.get("ok"): cur.setdefault(lid, new())
    elif k == "refine":
        a = cur.setdefault(lid, new()); last = lid
        if d.get("ok"): a["cut"] = d["cut_odom"]; a["notes"].append("stalk found")
        else: a["notes"].append("too near main stem" if "clearance" in d else (d.get("note") or "no picture")[:45])
    elif d.get("event") == "node_failure" and cur:
        s = str(d.get("detail")); a = cur[list(cur)[-1]]
        if "RefineTarget" in s: a["notes"].append("arm not exactly in place")
        elif "tolerance violation" in s: a["notes"].append("arm left its path, stopped")
        elif "PreCut" in s or "Approach" in s: a["notes"].append("no path to the stalk")
        elif "LookPose" in s and "preflight" not in s: a["notes"].append("arm could not reach the angle")
    elif "BLADE" in l.upper() and "clos" in l.lower() and cur: cur[list(cur)[-1]]["blade"] = True
    elif k == "verify" and d.get("detached"): cur.setdefault(lid, new())["blade"] = True; end(lid, "robot confirms: leaf is off", t)
    elif k == "verify": a = cur.setdefault(lid, new()); a["blade"] = True; a["there"] = d.get("there")
    elif k == "blacklist" or (d.get("event") == "blacklist"):
        if lid: end(lid, "leaf still attached" if cur.get(lid, {}).get("there") else "skipped for now" if "cut failed" in str(d.get("reason")) else "given up", t)
