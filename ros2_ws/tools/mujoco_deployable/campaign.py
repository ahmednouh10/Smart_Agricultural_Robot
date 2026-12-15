#!/usr/bin/env python3
"""Campaign runner (roadmap step 3 phase 3): executes the run specs of RULES §4-§6 one simulation at a time, with the thermal guard (A4:
>= 85 C pause until <= 70 C, >= 30 s between runs, hwmon k10temp), V4 validity (a run with RTF < 0.95 or lag > 20 ms in any window, or interrupted for heat, is
invalid and repeated), the fixed ROS_DOMAIN_ID 80, and a manifest (runs.json) the analysis reads.

  python3 campaign.py arm|base|sens|smoke|all [--only id,id] [--monitor] [--list]
Every run is a subprocess (rig.py / run_base.py / smoke_cut.py), so a crash cannot leave state behind. Process groups are killed by pgid only."""
import argparse, json, os, shutil, subprocess, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import dcommon as D

MANIFEST = os.path.join(D.OUT, "runs.json")
SUB = [0, 12, 18, 20, 25]                                  # RULES §6 arm subset: M2b.2 targets of the near-full-reach set
ARM_GROUPS = ["a1", "a2", "steps", "a3", "s2", "task_M2b.2", "task_M3d-cal"]
MM = 0.0191                                                # belt pulley radius [m]: 1 mm of belt lost motion = 1/19.1 rad


def specs_arm():
    return [dict(id=f"arm_{g}", kind="arm", group=g) for g in ARM_GROUPS]


def specs_diag():
    """diagnostic runs, not part of RULES: the T5 approaches sent without the JTC path tolerance (to see the truth accuracy when the Pi-side gate does not abort)"""
    return [dict(id=f"arm_{g}", kind="arm", group=g) for g in ("task_M2b.2_nopath", "task_M3d-cal_nopath")]


def specs_base():
    out = []
    for tk in ("empty", "full"):
        for sc in ("drive", "steer"): out.append(dict(id=f"base_{sc}_{tk}", kind="base", scen=sc, tank=tk))
    out.append(dict(id="base_watchdog_empty", kind="base", scen="watchdog", tank="empty"))
    return out


def sens_cases():
    """(id, description, sets, env, applies_to_base) one parameter changed at a time from the nominal run (RULES §6)"""
    b = lambda mm: f"axes.shoulder_joint.backlash={mm / MM / 1000:.6g};axes.elbow_joint.backlash={mm / MM / 1000:.6g}"
    k = lambda f: f"axes.shoulder_joint.coupling_stiffness={1000 * f:g};axes.elbow_joint.coupling_stiffness={1000 * f:g}"
    return [("S1a", "belt backlash 0.05 mm", b(0.05), {}, False), ("S1b", "belt backlash 0.10 mm", b(0.10), {}, False),
            ("S2a", "belt stiffness x0.3", k(0.3), {}, False), ("S2b", "belt stiffness x3", k(3.0), {}, False),
            ("S3a", "pull-out zero speed 41.9 rad/s", "stepper.pullout_zero_speed=41.9", {}, True), ("S3b", "pull-out zero speed 168 rad/s", "stepper.pullout_zero_speed=168", {}, True),
            ("S4a", "servo deadband +-5 us", "servo.deadband_us=5.0", {}, False), ("S4b", "servo scale +5 %", "servo.scale_error=0.05", {}, False),
            ("S4c", "servo scale -5 %", "servo.scale_error=-0.05", {}, False), ("S4d", "servo offset +10 us", "servo.offset_us=10", {}, False),
            ("S4e", "servo offset -10 us", "servo.offset_us=-10", {}, False),
            ("S5", "standstill current 50 %", "stepper.standstill_current_factor=0.5", {}, True),
            ("S6a", "rotor damping zeta 0.03", "stepper.damping_ratio=0.03", {}, True), ("S6b", "rotor damping zeta 0.30", "stepper.damping_ratio=0.30", {}, True),
            ("S7", "MuJoCo timestep 1.0 ms", "timestep=0.001", {}, True),
            ("S8", "encoders on the joint, 4096/rev", "", {"GH_SIM_ENC_JOINT_CPR": "4096"}, False)]


def specs_sens():
    out = []
    for cid, desc, sets, env, base in sens_cases():
        out.append(dict(id=f"sens_{cid}_arm", kind="arm", group="task_M2b.2_nopath", targets=SUB, sets=sets, env=env, sens=cid, desc=desc))
        if base: out.append(dict(id=f"sens_{cid}_base", kind="base", scen="steer15", tank="empty", sets=sets, env=env, sens=cid, desc=desc))
    out.append(dict(id="sens_S9_arm", kind="arm", group="task_M2b.2_nopath", targets=SUB, brake=True, sens="S9", desc="drive axis in BRAKE while parked (no position hold)"))
    return out


def specs_smoke(): return [dict(id="smoke_cut", kind="smoke")]


def command(sp, monitor):
    py = sys.executable
    if sp["kind"] == "arm":
        c = [py, os.path.join(HERE, "rig.py"), sp["group"], "--tag", sp["tag"]]
        if sp.get("sets"): c += ["--sets", sp["sets"]]
        if sp.get("targets"): c += ["--targets", ",".join(map(str, sp["targets"]))]
        if sp.get("brake"): c += ["--brake"]
    elif sp["kind"] == "base":
        c = [py, os.path.join(HERE, "run_base.py"), sp["scen"], sp["tank"], "--tag", sp["tag"]]
        if sp.get("sets"): c += ["--sets", sp["sets"]]
    else:
        c = [py, os.path.join(HERE, "smoke_cut.py"), "--tag", sp["tag"]]
    for k, v in (sp.get("env") or {}).items(): c += ["--env", f"{k}={v}"]
    if monitor: c += ["--monitor"]
    return c


def load():
    try: return json.load(open(MANIFEST))
    except (OSError, ValueError): return {}


def save(m): json.dump(m, open(MANIFEST, "w"), indent=1)


def run_one(sp, monitor, tries=3):
    m = load(); rec = m.get(sp["id"], dict(spec=sp, attempts=[]))
    for n in range(1, tries + 1):
        tag = sp["id"] if n == 1 and not rec["attempts"] else f"{sp['id']}_r{len(rec['attempts']) + 1}"
        sp2 = dict(sp, tag=tag); d = os.path.join(D.OUT, "runs", tag)
        shutil.rmtree(d, ignore_errors=True)
        t0 = time.time(); rc = subprocess.call(command(sp2, monitor), env=dict(os.environ, ROS_DOMAIN_ID=str(D.DOMAIN)), cwd=D.WS)
        seg = os.path.join(d, "segments.json"); att = dict(tag=tag, rc=rc, wall_s=time.time() - t0, date=time.strftime("%Y-%m-%d %H:%M:%S"))
        try:
            meta = json.load(open(seg))["meta"]; att.update(V4=meta["V4"]["PASS"], heat_abort=meta["heat_abort"], V6=meta["valid"]["V6"]["PASS"], V7=meta["valid"]["V7"]["PASS"],
                                                              rtf_min=meta["V4"].get("rtf_min"), lag_max_ms=meta["V4"].get("lag_max_ms"), temp_max=meta.get("temp_max"))
            att["V9"] = "physics diverged" not in open(os.path.join(d, "launch.log"), errors="ignore").read()
            att["valid"] = bool(rc == 0 and att["V4"] and att["V6"] and att["V9"] and not att["heat_abort"])      # A11: V6 and V9 count
        except Exception as e:      # noqa: BLE001
            att.update(valid=False, error=str(e)[:200])
        rec["attempts"].append(att); rec["final"] = tag if att["valid"] else None; m = load(); m[sp["id"]] = rec; save(m)
        print(f"[campaign] {sp['id']} attempt {len(rec['attempts'])}: {'VALID' if att['valid'] else 'INVALID'} {json.dumps({k: v for k, v in att.items() if k in ('rc', 'V4', 'heat_abort', 'rtf_min', 'lag_max_ms', 'V6', 'V7', 'V9', 'error')})}", flush=True)
        if att["valid"]: return True
    return False


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("what", choices=["arm", "base", "sens", "smoke", "diag", "all"]); ap.add_argument("--only"); ap.add_argument("--monitor", action="store_true")
    ap.add_argument("--list", action="store_true"); ap.add_argument("--redo", action="store_true", help="repeat runs that are already valid"); a = ap.parse_args()
    D.set_status(run="campaign", group=a.what, target="", tank="", step="")
    sp = {"arm": specs_arm, "base": specs_base, "sens": specs_sens, "smoke": specs_smoke, "diag": specs_diag, "all": lambda: specs_arm() + specs_diag() + specs_base() + specs_sens() + specs_smoke()}[a.what]()
    if a.only: sp = [x for x in sp if x["id"] in a.only.split(",")]
    if a.list:
        for x in sp: print(x["id"], x.get("sets", ""), x.get("env", ""))
        return
    os.makedirs(os.path.join(D.OUT, "runs"), exist_ok=True); m = load(); bad = []
    for x in sp:
        if not a.redo and m.get(x["id"], {}).get("final"): print(f"[campaign] {x['id']}: already valid, skipped"); continue
        if not run_one(x, a.monitor): bad.append(x["id"])
    print("[campaign] finished; runs that could not be made valid:", bad or "none", flush=True)


if __name__ == "__main__": main()
