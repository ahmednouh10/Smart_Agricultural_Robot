#!/usr/bin/env python3
"""Validity checks V1, V3, V8a of RULES §1 (V2 = colcon tests and gen_hw_config --check, recorded by the campaign log; V4-V7 are per run, in results.json).

  python3 validity_checks.py [base_commit]      (ROS sourced; V3 uses ~/venvs/mujoco4/bin/python as a subprocess)

V1: the generator's default outputs are byte-identical to the base commit (main) for the four default cases of RULES V1; with --actuation firmware the diff to the
effort model is listed (not required to be empty). V3: MuJoCo `tcp` site vs arm_ik.fk on the firmware-mode model, 2000 random vectors. V8a: the published /sim_truth/joint_states
equals the 1 kHz log at the same sample (float32 compare). V8b (replay of the recorded joint forces) is NOT done: the log holds no forces (reported as such)."""
import difflib, json, os, subprocess, sys, tempfile
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
import dcommon as D
WS, OUT = D.WS, D.OUT; REPO = os.path.dirname(WS)
BASE = sys.argv[1] if len(sys.argv) > 1 else "main"
PKG = "ros2_ws/src/greenhouse_robot_mujoco"
CASES = {"A_full": ["--track", "A", "--tank-fill", "1"], "A_greenhouse": ["--track", "A", "--world", "greenhouse"], "B_full": ["--track", "B", "--tank-fill", "1"],
         "A_effort_linkage_tomato": ["--track", "A", "--arm", "effort", "--shear", "effort", "--steering", "linkage", "--world", "tomato_aisle"]}


def same_but_folders(a, b, tmp):
    """byte-identical after replacing the two package folders and the two output folders written inside the files (RULES A13)"""
    new = os.path.join(WS, "src", "greenhouse_robot_mujoco"); out = []
    for p in (a, b):
        s = open(p).read()
        for q, r in ((os.path.join(tmp, "old"), "PKG"), (new, "PKG"), (os.path.join(tmp, "before"), "OUT"), (os.path.join(tmp, "after"), "OUT")): s = s.replace(q, r)
        out.append(s)
    return out[0] == out[1]


def v1():
    tmp = tempfile.mkdtemp(prefix="dep_v1_", dir=os.environ.get("CLAUDE_JOB_DIR", None) and os.path.join(os.environ["CLAUDE_JOB_DIR"], "tmp"))
    old = os.path.join(tmp, "old"); os.makedirs(old)                     # the whole package as committed (RULES A13: the aisle world also needs meshes/)
    ar = subprocess.run(["git", "-C", REPO, "archive", f"{BASE}:{PKG}"], capture_output=True, check=True).stdout
    subprocess.run(["tar", "-x", "-C", old], input=ar, check=True)
    new = os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts", "generate_mjcf.py"); res = dict(base=BASE, base_commit=subprocess.run(["git", "-C", REPO, "rev-parse", BASE], capture_output=True, text=True).stdout.strip(), cases={})
    for name, a in CASES.items():
        for tag, gen, cfg in (("before", os.path.join(tmp, "old", "scripts", "generate_mjcf.py"), os.path.join(tmp, "old", "config", "mujoco_model.yaml")),
                              ("after", new, os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "mujoco_model.yaml"))):
            os.makedirs(os.path.join(tmp, tag), exist_ok=True); o = os.path.join(tmp, tag, f"{name}.xml")
            r = subprocess.run(["python3", gen, *a, "--config", cfg, "--out", o], capture_output=True, text=True, env=dict(os.environ, PYTHONPATH=os.path.join(WS, "tools") + ":" + os.environ.get("PYTHONPATH", "")))
            if r.returncode: res["cases"][name] = {"error": (r.stderr or r.stdout)[-300:]}; break
        else:
            files = sorted(f for f in os.listdir(os.path.join(tmp, "before")) if f.startswith(name + "."))
            res["cases"][name] = {f: same_but_folders(os.path.join(tmp, "before", f), os.path.join(tmp, "after", f), tmp) for f in files}
    res["PASS"] = bool(all(all(v is True for v in c.values()) for c in res["cases"].values()))
    # firmware mode vs effort mode: the listed differences (A_effort_linkage_tomato world, linkage steering) -- informational
    o_eff, o_fw = os.path.join(tmp, "after", "fw_effort.xml"), os.path.join(tmp, "after", "fw_firmware.xml")
    base = ["python3", new, "--track", "A", "--world", "flat", "--steering", "linkage"]
    r1 = subprocess.run(base + ["--out", o_eff], capture_output=True, text=True); r2 = subprocess.run(base + ["--actuation", "firmware", "--out", o_fw], capture_output=True, text=True)
    if r1.returncode == 0 and r2.returncode == 0:
        a, b = open(o_eff).read().split("\n"), open(o_fw).read().split("\n"); d = [l for l in difflib.unified_diff(a, b, lineterm="", n=0) if l[:1] in "+-" and l[:3] not in ("+++", "---")]
        res["firmware_vs_effort_diff_lines"] = len(d); res["firmware_vs_effort_diff_sample"] = [x[:160] for x in d[:60]]
    return res


def v3():
    xml = os.path.join(OUT, "runs", "arm_a1", "robot_deployable.xml"); urdf = os.path.join(OUT, "runs", "arm_a1", "robot_deployable.urdf")
    code = f'''
import json, math, sys, numpy as np, mujoco
sys.path.insert(0, "{os.path.join(WS, 'tools')}")
from arm_ik import ArmIK, ARM
m = mujoco.MjModel.from_xml_path("{xml}"); d = mujoco.MjData(m); ik = ArmIK("{urdf}"); rng = np.random.default_rng(7)
adr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, j)] for j in ARM]
bid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "base_link"); sid = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, "tcp"); ep, eth = [], []
for _ in range(2000):
    q = ik.limits[:, 0] + (ik.limits[:, 1] - ik.limits[:, 0]) * rng.random(4); mujoco.mj_resetDataKeyframe(m, d, 0)
    d.qpos[0:3] = rng.normal(0, 0.5, 3); qq = rng.normal(size=4); d.qpos[3:7] = qq / np.linalg.norm(qq)
    for a, v in zip(adr, q): d.qpos[a] = v
    mujoco.mj_kinematics(m, d); Rb = d.xmat[bid].reshape(3, 3); p_mj = Rb.T @ (d.site_xpos[sid] - d.xpos[bid]); R_mj = Rb.T @ d.site_xmat[sid].reshape(3, 3); p_ik, R_ik = ik.fk(q)
    pitch = lambda R: math.atan2(-R[2, 2], math.hypot(R[0, 2], R[1, 2])); ep.append(float(np.linalg.norm(p_mj - p_ik))); eth.append(abs(pitch(R_mj) - pitch(R_ik)))
print(json.dumps(dict(n=2000, mujoco=mujoco.__version__, pos_err_max_m=max(ep), pitch_err_max_rad=max(eth), PASS=bool(max(ep) <= 1e-9 and max(eth) <= 1e-9))))'''
    r = subprocess.run([os.path.expanduser("~/venvs/mujoco4/bin/python"), "-c", code], capture_output=True, text=True)
    try: return json.loads(r.stdout.strip().split("\n")[-1])
    except Exception: return dict(PASS=False, error=(r.stderr or r.stdout)[-400:])


def v8a():
    out = {}
    for rid in ("arm_a2", "base_drive_empty"):
        d = os.path.join(OUT, "runs", rid)
        if not os.path.exists(os.path.join(d, "rec.npz")): continue
        z = np.load(os.path.join(d, "rec.npz")); T = D.Truth(d, z["diag"], z["clock_ref"]); tj = z["tjs"]; dg = z["diag"]; names = json.loads(str(z["tjs_names"])); n = min(len(tj), len(dg))
        t0 = int(open(os.path.join(d, "truth.bin.t0")).read().strip()) * 1e-6; idx = np.round((dg[:n, 1 + 14] - t0) * 1e3).astype(int); ok = (idx >= 0) & (idx < len(T.a)); mx = 0.0; cnt = 0
        cols = {"lift_joint": "q_lift", "shoulder_joint": "q_shoulder", "elbow_joint": "q_elbow", "steering_nut_joint": "q_nut", "wrist_pitch_joint": "q_pitch", "right_blade_joint": "q_blade"}
        for jn, col in cols.items():
            if jn not in names: continue
            i = names.index(jn); pub = tj[:n, 1 + i][ok].astype(np.float32).astype(np.float64); log = T[col][idx[ok]]; mx = max(mx, float(np.abs(pub - log).max())); cnt = int(ok.sum())
        out[rid] = dict(pairs=cnt, max_abs_diff=mx, note="published double rounded to float32 vs the float32 log column, same tick (matched by the snapshot's sim time)")
    out["PASS"] = bool(out and all(v["max_abs_diff"] <= 1e-9 for v in out.values() if isinstance(v, dict))); out["V8b"] = "NOT DONE: the 1 kHz log holds no joint forces, so an independent replay of recorded forces is impossible with the logged columns"
    return out


if __name__ == "__main__":
    R = dict(V1=v1(), V3=v3(), V8=v8a(), V2=dict(note="gen_hw_config.py --check and colcon test: see the campaign log"))
    json.dump(R, open(os.path.join(OUT, "validity_checks.json"), "w"), indent=1, default=str); print(json.dumps({k: (v.get("PASS") if isinstance(v, dict) else v) for k, v in R.items()}))
