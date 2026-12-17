#!/usr/bin/env python3
"""U11 (RULES.md section 3): replay every saved planner trajectory of the effort-PID campaign through the real FirmwareCore and
require clamp_count == 0. Exports sim_results/comparison/compare.json (T5 move + approach of the feasible targets of M2b.2 and M3d-cal, and
the M2b.2 S2 transitions: 131 trajectories) to a text file, then runs the C++ test on it.
  replay_clamp.py <path to test_clamp_replay> [compare.json]
With --smooth (step 5 rule U5, sim_results/motion_quality/RULES.md) the trajectories first get the timing the real robot sends
(greenhouse_arm_commander/smooth_timing.py) and are sampled the three ways a controller may sample them."""
import json, os, subprocess, sys, tempfile

SRC = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
WS = os.path.dirname(SRC)


def main():
    smooth = "--smooth" in sys.argv; argv = [a for a in sys.argv if a != "--smooth"]
    if smooth:
        import yaml
        sys.path.insert(0, os.path.join(SRC, "greenhouse_arm_commander", "greenhouse_arm_commander")); from smooth_timing import retime
        lim = yaml.safe_load(open(os.path.join(SRC, "greenhouse_robot_moveit_config", "config", "joint_limits.yaml")))["joint_limits"]
        J = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]; vm = [lim[j]["max_velocity"] for j in J]; am = [lim[j]["max_acceleration"] for j in J]
    exe = argv[1]; path = argv[2] if len(argv) > 2 else os.path.join(WS, "sim_results", "comparison", "compare.json")
    cmp = json.load(open(path)); out = []
    def add(name, tr):
        if smooth: tr = retime(tr, vm, am)
        out.append(f"TRAJ {name} {len(tr['T'])}")
        for t, q, v, a in zip(tr["T"], tr["Q"], tr["V"], tr["A"]): out.append(" ".join(f"{x:.12g}" for x in [t, *q, *v, *a]))
    for method in ("M2b.2", "M3d-cal"):
        S1 = cmp[method]["S1"]
        for i, r in enumerate(S1):
            if r["move"].get("found") and r.get("approach", {}).get("found"):
                add(f"{method}/T5/{i}/move", r["move"]["traj"]); add(f"{method}/T5/{i}/approach", r["approach"]["traj"])
        if method == "M2b.2":
            for i, tr in enumerate(cmp[method]["S2"]):
                if tr.get("found"): add(f"{method}/S2/{i}", tr["traj"])
    n = sum(1 for l in out if l.startswith("TRAJ"))
    tmp = os.path.join(os.environ.get("CLAUDE_JOB_DIR", tempfile.gettempdir()), "tmp") if os.environ.get("CLAUDE_JOB_DIR") else tempfile.mkdtemp()
    os.makedirs(tmp, exist_ok=True); f = os.path.join(tmp, "trajectories_smooth.txt" if smooth else "trajectories.txt"); open(f, "w").write("\n".join(out) + "\n")
    print(f"exported {n} trajectories to {f}")
    if n != 131: print(f"expected 131 trajectories, got {n}", file=sys.stderr); sys.exit(2)
    if smooth: sys.exit(max(subprocess.run([exe, f, v]).returncode for v in "ABC"))
    variant = os.environ.get('REPLAY_VARIANT', 'C')
    sys.exit(subprocess.run([exe, f, variant]).returncode)


if __name__ == "__main__":
    main()
