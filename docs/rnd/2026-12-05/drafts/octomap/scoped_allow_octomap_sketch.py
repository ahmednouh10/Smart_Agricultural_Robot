"""DRAFT, NOT RUN (Phase 1). Reference behaviour of the ScopedAllowOctomap decorator (B writes the C++ BT node; this Python sketch is the
test oracle for Phase 2/3: the same read-modify-write, and the check that the ACM is restored).

Built from the proven helper `acm_allow()` in ros2_ws/tools/comparison/run_compare.py (same service calls, same message handling).
Facts (verified):
  * octomap object name = "<octomap>" (PlanningScene::OCTOMAP_NS, planning_scene.cpp humble; string present in libmoveit_planning_scene.so.2.5.10)
  * /get_planning_scene with components = ALLOWED_COLLISION_MATRIX (128), /apply_planning_scene with scene.is_diff = True (service types in
    /opt/ros/humble: moveit_msgs/srv/GetPlanningScene, ApplyPlanningScene; capabilities in default_capabilities_plugin_description.xml)
  * a diff with a non-empty allowed_collision_matrix REPLACES the whole ACM (PlanningScene::setPlanningSceneDiffMsg), it does not merge
"""
import copy

from moveit_msgs.msg import AllowedCollisionEntry, PlanningScene, PlanningSceneComponents
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene

OCTOMAP = "<octomap>"
STROKE_LINKS = ("right_blade_link", "left_blade_link")      # default. Sensitivity case: + "wrist_link" (run_compare.py SHEAR_LINKS has all three)


def get_acm(node, get_client):
    rq = GetPlanningScene.Request()
    rq.components.components = PlanningSceneComponents.ALLOWED_COLLISION_MATRIX
    return get_client.call(rq).scene.allowed_collision_matrix           # (use call_async + spin in real code)


def with_allowed(acm, obj, links):
    """Copy of acm with the pairs (obj, link) set to True; obj is appended (new row + column) when it is not in the matrix yet."""
    acm = copy.deepcopy(acm)
    if obj not in acm.entry_names:
        for e in acm.entry_values:
            e.enabled.append(False)
        acm.entry_names.append(obj)
        acm.entry_values.append(AllowedCollisionEntry(enabled=[False] * len(acm.entry_names)))
    k = acm.entry_names.index(obj)
    for link in links:
        j = acm.entry_names.index(link)
        acm.entry_values[k].enabled[j] = True
        acm.entry_values[j].enabled[k] = True
    return acm


def apply_acm(apply_client, acm):
    ps = PlanningScene()
    ps.is_diff = True
    ps.allowed_collision_matrix = acm
    rq = ApplyPlanningScene.Request()
    rq.scene = ps
    return apply_client.call(rq).success


class ScopedAllowOctomap:
    """enter: save the ACM, allow (<octomap>, blades). exit/halt/destructor: apply the saved ACM again (always, also after failure)."""

    def __init__(self, node, get_client, apply_client, links=STROKE_LINKS):
        self.get, self.apply, self.links, self.saved = get_client, apply_client, links, None

    def __enter__(self):
        self.saved = get_acm(None, self.get)
        assert apply_acm(self.apply, with_allowed(self.saved, OCTOMAP, self.links))
        return self

    def __exit__(self, *exc):
        ok = apply_acm(self.apply, self.saved)                          # restore on SUCCESS, FAILURE and halt alike
        self.restored = ok
        return False


def acm_equal_except_octomap_row(a, b):
    """Check used by rule O6: the restored ACM must give the same answer for every pair of real links (the extra '<octomap>' row may stay,
    all its entries must be False)."""
    names = [n for n in a.entry_names if n != OCTOMAP]
    for n1 in names:
        for n2 in names:
            if a.entry_values[a.entry_names.index(n1)].enabled[a.entry_names.index(n2)] != \
               b.entry_values[b.entry_names.index(n1)].enabled[b.entry_names.index(n2)]:
                return False
    if OCTOMAP in b.entry_names:
        return not any(b.entry_values[b.entry_names.index(OCTOMAP)].enabled)
    return True
