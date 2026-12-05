#!/usr/bin/env python3
"""Print the lift range covered by the inspection windows of mission.yaml (levels + window_half), for the current file and for a git ref.

Same formulas as mission.py (levels list, `abs(lift - level) <= window_half`). The lift limit is read from the xacro default `lift_upper`.
usage: print_lift_coverage.py [old_git_ref]   (default 612d519 = before the 2026-12-05 band change); run from anywhere inside the repo.
"""
import pathlib
import re
import subprocess
import sys

import yaml

ROOT = pathlib.Path(__file__).resolve().parents[3]
MISSION = "ros2_ws/tools/mujoco_mission/mission.yaml"
XACRO = ROOT / "ros2_ws/src/greenhouse_robot_description/urdf/greenhouse_robot.urdf.xacro"


def windows(cfg):
    lv, half = cfg["levels"], cfg["window_half"]
    levels = [round(lv["z_start"] + k * lv["z_step"], 6) for k in range(100) if lv["z_start"] + k * lv["z_step"] <= lv["z_max"] + 1e-9]
    merged = []
    for L in levels:
        lo, hi = L - half, L + half
        if merged and lo <= merged[-1][1] + 1e-9:
            merged[-1][1] = max(merged[-1][1], hi)
        else:
            merged.append([lo, hi])
    return levels, merged


def main():
    ref = sys.argv[1] if len(sys.argv) > 1 else "612d519"
    upper = float(re.search(r'name="lift_upper" default="([0-9.]+)"', XACRO.read_text()).group(1))
    cur = yaml.safe_load((ROOT / MISSION).read_text())
    old = yaml.safe_load(subprocess.run(["git", "-C", str(ROOT), "show", f"{ref}:{MISSION}"], capture_output=True, text=True, check=True).stdout)
    for name, cfg in ((f"old ({ref})", old), ("current", cur)):
        levels, merged = windows(cfg)
        print(f"{name}: z_step {cfg['levels']['z_step']}, window_half {cfg['window_half']}, {len(levels)} levels {levels[0]}..{levels[-1]}")
        print("  covered lift [m]:", ", ".join(f"{lo:.3f}..{hi:.3f}" for lo, hi in merged),
              f"| inside the lift limits 0..{upper}:", ", ".join(f"{max(lo, 0):.3f}..{min(hi, upper):.3f}" for lo, hi in merged))
        bad = [L for L in levels if not 0.0 <= L <= upper]
        print("  levels outside the lift limits:", bad or "none")


if __name__ == "__main__":
    main()
