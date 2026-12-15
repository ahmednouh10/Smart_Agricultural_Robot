#!/usr/bin/env python3
"""Generate the firmware-actuation MJCF (flat world) and run test_mujoco_loop on it (RULES.md F1, F3-F6, drive check).
  mujoco_tests.py <path to test_mujoco_loop>"""
import os, re, subprocess, sys, tempfile
from ament_index_python.packages import get_package_share_directory as share


def main():
    exe = sys.argv[1]
    tmp = os.path.join(os.environ["CLAUDE_JOB_DIR"], "tmp") if os.environ.get("CLAUDE_JOB_DIR") else tempfile.mkdtemp(); os.makedirs(tmp, exist_ok=True)
    out = os.path.join(tmp, "mujoco_tests_flat.xml")
    gen = os.path.join(share("greenhouse_robot_mujoco"), "scripts", "generate_mjcf.py")
    r = subprocess.run(["python3", gen, "--track", "A", "--world", "flat", "--steering", "linkage", "--actuation", "firmware", "--out", out], capture_output=True, text=True)
    if r.returncode != 0: print(r.stdout, r.stderr); sys.exit(2)
    motors = os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")
    txt = open(motors).read(); m = re.search(r"^(  timestep: *)([0-9.e-]+)", txt, re.M); half = os.path.join(tmp, "motors_half_step.yaml")     # F7: same plant, half the time step
    open(half, "w").write(txt[:m.start()] + m.group(1) + repr(float(m.group(2)) / 2) + txt[m.end():])
    sys.exit(subprocess.run(["nice", "-n", "10", exe, out, motors, half]).returncode)


if __name__ == "__main__":
    main()
