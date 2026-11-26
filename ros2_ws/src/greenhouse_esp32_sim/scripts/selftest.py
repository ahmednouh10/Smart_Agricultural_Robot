#!/usr/bin/env python3
"""MuJoCo smoke test of the simulated ESP32: generate the firmware-actuation MJCF (flat world), run
`mujoco_esp32_sim --selftest` (in-process, virtual clock, 5 s hold of the home pose) and propagate its exit code.
Needs the sourced workspace (xacro, ament index). Usage: selftest.py <path to mujoco_esp32_sim> [--world flat|greenhouse]"""
import os, subprocess, sys, tempfile
from ament_index_python.packages import get_package_share_directory as share


def main():
    exe = sys.argv[1]; world = sys.argv[sys.argv.index("--world") + 1] if "--world" in sys.argv else "flat"
    tmp = os.path.join(os.environ.get("CLAUDE_JOB_DIR", tempfile.gettempdir()), "tmp") if os.environ.get("CLAUDE_JOB_DIR") else tempfile.mkdtemp()
    os.makedirs(tmp, exist_ok=True); out = os.path.join(tmp, f"selftest_{world}.xml")
    gen = os.path.join(share("greenhouse_robot_mujoco"), "scripts", "generate_mjcf.py")
    r = subprocess.run(["python3", gen, "--track", "A", "--world", world, "--steering", "linkage", "--actuation", "firmware", "--out", out], capture_output=True, text=True)
    if r.returncode != 0: print(r.stdout, r.stderr); sys.exit(2)
    motors = os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")
    r = subprocess.run(["nice", "-n", "10", exe, "--selftest", "--model", out, "--motors", motors])
    sys.exit(r.returncode)


if __name__ == "__main__":
    main()
