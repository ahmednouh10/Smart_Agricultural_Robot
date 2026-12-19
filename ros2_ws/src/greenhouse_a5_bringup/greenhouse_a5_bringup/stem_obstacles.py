"""The main stems the camera measured, as obstacles for MoveIt (student 2026-12-20: the mission must check collisions, not only of the robot with itself).

One collision object per side of the aisle: thin upright cylinders at the measured stems. The lift and both arm links may not touch them. The gripper, the camera and the
parked base are exempt: the gripper has to reach 12 mm beside the stem, and the base does not move while the arm works. Leaves are soft and are not obstacles."""
import numpy as np
from geometry_msgs.msg import Pose
from moveit_msgs.msg import AllowedCollisionEntry, CollisionObject, PlanningScene
from shape_msgs.msg import SolidPrimitive

CHECKED = ("lift_link", "arm_link1", "arm_link2")
IDS = {"left": "main_stems_left", "right": "main_stems_right"}


def stem_object(side, stems, base, radius=0.010, z_lo=0.25, z_hi=1.10, reach=1.0, frame="base_link"):
    """CollisionObject of the measured stems [[x, y], ...] (odom) near the parked base; without stems it removes the object."""
    o = CollisionObject()
    o.header.frame_id, o.id = frame, IDS[side]
    p = np.asarray(base["p"], float)
    w, x, y, z = base["quat"]
    R = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)], [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)], [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])
    for s in stems or ():
        c = np.array([float(s[0]), float(s[1]), 0.5 * (z_lo + z_hi)])
        if np.hypot(*(c[:2] - p[:2])) > reach:
            continue
        q = R.T @ (c - p)
        pose = Pose()
        pose.position.x, pose.position.y, pose.position.z = (float(v) for v in q)
        pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = float(-x), float(-y), float(-z), float(w)     # upright in odom
        o.primitives.append(SolidPrimitive(type=SolidPrimitive.CYLINDER, dimensions=[float(z_hi - z_lo), float(radius)]))
        o.primitive_poses.append(pose)
    o.operation = CollisionObject.ADD if o.primitives else CollisionObject.REMOVE
    return o


def allow(acm, obj, checked=CHECKED):
    """The whole matrix `acm` with one more row: `obj` may touch every known link except `checked`. (A scene diff replaces the whole matrix, so the saved one is extended.)"""
    names = list(acm.entry_names)
    if obj in names:
        return acm
    flags = [n not in checked for n in names]
    for e, f in zip(acm.entry_values, flags):
        e.enabled = list(e.enabled) + [f]
    acm.entry_names = names + [obj]
    acm.entry_values = list(acm.entry_values) + [AllowedCollisionEntry(enabled=flags + [True])]
    return acm


def scene_diff(objects, acm=None):
    s = PlanningScene()
    s.is_diff = s.robot_state.is_diff = True
    s.world.collision_objects = list(objects)
    if acm is not None:
        s.allowed_collision_matrix = acm
    return s
