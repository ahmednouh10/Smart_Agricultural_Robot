#!/usr/bin/env python3
"""V2 (RULES.md): the default output of generate_mjcf.py is byte-identical before and after the opt-in --arm flag.

  python3 tools/mujoco_arm/v2_generator_identity.py [base_commit]     (ROS sourced; default base 3b973f6)

The generator of the base commit (and its steering_linkage.py) is extracted from git into a temp dir and run with the
same arguments as the working-tree generator; every output file is compared byte by byte.
Writes sim_results/mujoco_arm/raw/v2_generator_identity.json."""
import filecmp, json, os, subprocess, sys, tempfile
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.dirname(os.path.dirname(HERE)); REPO = os.path.dirname(WS)
BASE = sys.argv[1] if len(sys.argv) > 1 else "3b973f6"
PKG = "ros2_ws/src/greenhouse_robot_mujoco"
CASES = {"A_full": ["--track", "A", "--tank-fill", "1"], "A_greenhouse": ["--track", "A", "--world", "greenhouse"],
         "B_full": ["--track", "B", "--tank-fill", "1"]}
tmp = tempfile.mkdtemp(prefix="mjarm_v2_"); old = os.path.join(tmp, "old", "scripts"); os.makedirs(old)
os.makedirs(os.path.join(tmp, "old", "config"))
for f in ("scripts/generate_mjcf.py", "scripts/steering_linkage.py", "config/mujoco_model.yaml", "config/steering_linkage.yaml"):
    open(os.path.join(tmp, "old", f), "w").write(subprocess.run(["git", "-C", REPO, "show", f"{BASE}:{PKG}/{f}"],
                                                                capture_output=True, text=True, check=True).stdout)
new = os.path.join(WS, "src", "greenhouse_robot_mujoco", "scripts", "generate_mjcf.py")
res = dict(base_commit=BASE, cases={})
for name, a in CASES.items():
    outs = {}
    for tag, gen, cfg in (("before", os.path.join(old, "generate_mjcf.py"), os.path.join(tmp, "old", "config", "mujoco_model.yaml")),
                          ("after", new, os.path.join(WS, "src", "greenhouse_robot_mujoco", "config", "mujoco_model.yaml"))):
        o = os.path.join(tmp, tag, f"{name}.xml")
        subprocess.run(["python3", gen, *a, "--config", cfg, "--out", o], check=True, capture_output=True)
        outs[tag] = o
    files = sorted(f for f in os.listdir(os.path.join(tmp, "before")) if f.startswith(name + "."))
    res["cases"][name] = {f: filecmp.cmp(os.path.join(tmp, "before", f), os.path.join(tmp, "after", f), shallow=False) for f in files}
res["PASS"] = all(all(v.values()) for v in res["cases"].values())
json.dump(res, open(os.path.join(WS, "sim_results", "mujoco_arm", "raw", "v2_generator_identity.json"), "w"), indent=1)
print(json.dumps(res, indent=1))
