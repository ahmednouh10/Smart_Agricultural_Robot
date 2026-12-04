"""Reachability of a cut point with the arm's analytic IK (ros2_ws/tools/arm_ik.py, parsed from the URDF)."""
import os
import sys

import numpy as np


def find_tools(path=None):
    """Directory of arm_ik.py: given, or ros2_ws/tools next to the source tree (symlink-install), or $GREENHOUSE_TOOLS."""
    cands = [path, os.environ.get("GREENHOUSE_TOOLS")]
    here = os.path.realpath(__file__)
    for up in range(2, 7):                                        # .../ros2_ws/src/greenhouse_perception/greenhouse_perception/reach.py
        cands.append(os.path.join(os.path.dirname(here), *([".."] * up), "tools"))
    for c in cands:
        if c and os.path.exists(os.path.join(c, "arm_ik.py")): return os.path.normpath(c)
    raise FileNotFoundError("arm_ik.py not found: pass tools_path or set GREENHOUSE_TOOLS")


class ArmReach:
    """reachable(p_base_link): any IK solution within the joint limits at the given wrist pitch, away from the elbow singularity."""

    def __init__(self, tools_path=None, urdf=None, pitch_rad=np.radians(60.0), min_sin_phi=0.1):
        sys.path.insert(0, find_tools(tools_path))
        import arm_ik                                              # noqa: E402
        self.ik = arm_ik.ArmIK(urdf); self.pitch, self.min_sin_phi = float(pitch_rad), float(min_sin_phi)

    def solutions(self, p_base_link):
        return [s for s in self.ik.solve(np.asarray(p_base_link, float), self.pitch) if abs(s["sin_phi"]) >= self.min_sin_phi]

    def reachable(self, p_base_link):
        return len(self.solutions(p_base_link)) > 0
