#!/usr/bin/env python3
"""A5 Phase 3 test O1 (self-filter leak) -- PREPARED IN PHASE 2, NOT RUN LIVE. Pass rule: docs/rnd/2026-12-05/PHASE2_TESTS_O.md
(section "Phase 3 rule text") and OCTOMAP_DESIGN.md rule O1.

Question: with the arm STATIC and no plant in view, does the stock MoveIt octomap contain voxels inside the robot's own (padded)
collision shapes?  PASS = 0 occupied voxels whose centre lies inside any collision shape inflated by (padding + 1 voxel diagonal).

Modes
  --selftest          offline, no ROS, no sim, no GPU: decoder + geometry + rule function (test T10 of Phase 2)
  --live              Phase 3 only (needs move_group octomap:=true, mirror camera, arm held still): reads the octomap of
                      /monitored_planning_scene, link poses from TF, shapes from the robot_description parameter, writes a JSON
Usage (Phase 3):
  python3 self_filter_leak_test.py --live --pose-name look --padding 0.01 --out leak_look.json
  (run once per pose; a second series with move_group started with padding_offset 0.0 is the positive control, pass --padding 0.01
   to both: the inflation used for scoring must stay the decided 10 mm)
Octomap wire format (octomap_msgs fullMapToMsg, verified in /opt/ros/humble/include/octomap_msgs/conversions.h and
octomap/OcTreeBaseImpl.hxx): text header ('# Octomap OcTree file' ... 'id', 'size', 'res', 'data') then writeNodesRecurs: per node a float32
log-odds value, one byte 'children' bitmask (bit i = child i exists), then the existing children in order. Child index bit0 = x, bit1 = y,
bit2 = z (upper half when set). Tree depth 16, root cube centred on the origin with edge res * 2^16. Occupied = log-odds > 0 (threshold 0.5).
The header text and the child-index convention are from memory of the octomap library (AbstractOcTree::write is not in the installed
headers): the selftest only proves the decoder against this description, the first live run must confirm it on a known box (validity gate).
"""
import argparse
import json
import math
import struct
import sys

TREE_DEPTH = 16


# ----------------------------------------------------------------------------------------------------------- octomap decoding
def decode_octomap(data, resolution=None):
    """Return (resolution, [(cx, cy, cz, edge, logodds)]) for every LEAF node. Occupied: logodds > 0."""
    data = bytes(b & 0xFF for b in data)
    pos = 0
    res = resolution
    if data.startswith(b"# Octomap"):
        end = data.index(b"data\n") + 5
        for line in data[:end].decode("ascii", "replace").splitlines():
            if line.startswith("res "):
                res = float(line.split()[1])
        pos = end
    if res is None:
        raise ValueError("resolution unknown (no header, none given)")
    leaves = []

    def node(depth, cx, cy, cz, pos):
        (val,) = struct.unpack_from("<f", data, pos)
        mask = data[pos + 4]
        pos += 5
        edge = res * (1 << (TREE_DEPTH - depth))
        if mask == 0:
            leaves.append((cx, cy, cz, edge, val))
            return pos
        q = edge / 4.0
        for i in range(8):
            if mask & (1 << i):
                pos = node(depth + 1, cx + (q if i & 1 else -q), cy + (q if i & 2 else -q), cz + (q if i & 4 else -q), pos)
        return pos

    if pos < len(data):
        node(0, 0.0, 0.0, 0.0, pos)
    return res, leaves


def occupied_voxels(leaves, resolution):
    """Occupied leaves as voxel centres. A leaf larger than one voxel (a pruned block) is expanded to its voxel centres."""
    out = []
    for cx, cy, cz, edge, v in leaves:
        if v <= 0.0:
            continue
        n = int(round(edge / resolution))
        if n <= 1:
            out.append((cx, cy, cz))
        else:
            o = -edge / 2.0 + resolution / 2.0
            out.extend((cx + o + i * resolution, cy + o + j * resolution, cz + o + k * resolution)
                       for i in range(n) for j in range(n) for k in range(n))
    return out


# ----------------------------------------------------------------------------------------------------------- shapes and rule
class Shape:
    """Collision shape in the map frame: kind 'box' (R = 3x3, columns = shape axes in the map frame; c = centre; half sizes) or 'sphere'."""

    def __init__(self, link, kind, c, R=None, half=None, r=None):
        self.link, self.kind, self.c, self.R, self.half, self.r = link, kind, c, R, half, r

    def inside(self, p, inflate):
        d = [p[i] - self.c[i] for i in range(3)]
        if self.kind == "sphere":
            return math.sqrt(sum(x * x for x in d)) <= self.r + inflate
        local = [sum(self.R[k][i] * d[k] for k in range(3)) for i in range(3)]      # R^T d
        return all(abs(local[i]) <= self.half[i] + inflate for i in range(3))


def count_leaks(voxels, shapes, inflate):
    """(per-link counts, total, first five): occupied voxel centres inside any shape inflated by `inflate` (each voxel once)."""
    per, total, first = {}, 0, []
    for v in voxels:
        for s in shapes:
            if s.inside(v, inflate):
                per[s.link] = per.get(s.link, 0) + 1
                total += 1
                if len(first) < 5:
                    first.append([round(x, 4) for x in v] + [s.link])
                break
    return per, total, first


def rule_o1(leaked_voxels_per_pose):
    """PASS only if every pose has 0 leaked voxels. Input {pose_name: n}. Returns (verdict, reason)."""
    if not leaked_voxels_per_pose:
        return "INVALID", "no pose evaluated"
    bad = {k: v for k, v in leaked_voxels_per_pose.items() if v > 0}
    return ("FAIL", "leaks in %s" % bad) if bad else ("PASS", "0 leaked voxels in all %d poses" % len(leaked_voxels_per_pose))


def inflation(padding, resolution):
    return padding + resolution * math.sqrt(3.0)          # padding + one voxel diagonal (17.3 mm at 10 mm resolution)


# ----------------------------------------------------------------------------------------------------------- offline self test
def _encode_node(val, children):
    """children: dict index -> encoded bytes of that child."""
    mask, body = 0, b""
    for i in sorted(children):
        mask |= 1 << i
        body += children[i]
    return struct.pack("<f", val) + bytes([mask]) + body


HEADER = (b"# Octomap OcTree file\n# (feel free to add / change comments, but leave the first line as it is!)\n#\n"
          b"id OcTree\nsize 17\nres 0.01\ndata\n")


def selftest():
    res = 0.01
    # (a) decoder: a chain of 16 children down to one occupied leaf at depth 16, expected centre computed independently
    path = [7, 0, 5, 2, 3, 3, 1, 6, 4, 0, 7, 2, 5, 1, 4, 6]
    cx = cy = cz = 0.0
    edge = res * (1 << TREE_DEPTH)
    for i in path:
        q = edge / 4.0
        cx += q if i & 1 else -q
        cy += q if i & 2 else -q
        cz += q if i & 4 else -q
        edge /= 2.0
    chain = _encode_node(1.2, {})
    for i in reversed(path):
        chain = _encode_node(0.0, {i: chain})
    r, leaves = decode_octomap(HEADER + chain)
    ok_a = (r == 0.01 and len(leaves) == 1 and abs(leaves[0][0] - cx) < 1e-9 and abs(leaves[0][1] - cy) < 1e-9
            and abs(leaves[0][2] - cz) < 1e-9 and abs(leaves[0][3] - res) < 1e-12 and leaves[0][4] > 0)
    # a free pruned leaf is not occupied; an occupied block of 4x4x4 voxels expands to 64 centres around its middle
    free_leaf = decode_octomap(HEADER + _encode_node(0.0, {0: _encode_node(-2.0, {})}))[1]
    ok_a = ok_a and len(free_leaf) == 1 and not occupied_voxels(free_leaf, res)
    ex = occupied_voxels([(0.0, 0.0, 0.0, 4 * res, 1.0)], res)
    ok_a = ok_a and len(ex) == 64 and abs(min(v[0] for v in ex) + 1.5 * res) < 1e-12 and abs(max(v[0] for v in ex) - 1.5 * res) < 1e-12
    # (b) geometry: a voxel inside an inflated box is a leak, one outside is not; sphere; rotated box
    ident = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    infl = inflation(0.01, res)
    box = Shape("right_blade_link", "box", (1.0, 0.0, 0.5), R=ident, half=(0.0188, 0.004, 0.005))
    inside = (1.0 + 0.0188 + infl - 0.002, 0.0, 0.5)
    outside = (1.0 + 0.0188 + infl + 0.002, 0.0, 0.5)
    per, total, _ = count_leaks([inside, outside], [box], infl)
    ok_b = total == 1 and per == {"right_blade_link": 1}
    sph = Shape("base_link", "sphere", (0, 0, 0), r=0.103)
    ok_b = ok_b and count_leaks([(0.103 + infl - 0.001, 0, 0)], [sph], infl)[1] == 1 and count_leaks([(0.103 + infl + 0.001, 0, 0)], [sph], infl)[1] == 0
    rz = [[0, -1, 0], [1, 0, 0], [0, 0, 1]]                              # 90 deg about z: box long axis along world y
    rbox = Shape("x", "box", (0, 0, 0), R=rz, half=(0.1, 0.01, 0.01))
    ok_b = ok_b and rbox.inside((0.0, 0.09, 0.0), 0.0) and not rbox.inside((0.09, 0.0, 0.0), 0.0)
    # (c) rule function, including the positive control (one leaked voxel must fail)
    ok_c = rule_o1({"look": 0, "p1": 0})[0] == "PASS" and rule_o1({"look": 0, "p1": 1})[0] == "FAIL" and rule_o1({})[0] == "INVALID"
    res_dict = {"decoder": ok_a, "geometry": ok_b, "rule_o1": ok_c}
    print(json.dumps(res_dict))
    return all(res_dict.values())


# ----------------------------------------------------------------------------------------------------------- live (Phase 3 only)
def live(args):                                                           # pragma: no cover  (needs ROS 2, move_group, camera)
    import xml.etree.ElementTree as ET
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.srv import GetParameters
    from moveit_msgs.msg import PlanningScene
    from sensor_msgs.msg import JointState
    from tf2_ros import Buffer, TransformListener
    from rclpy.qos import QoSProfile

    rclpy.init()
    node = Node("a5_self_filter_leak_test")
    tfb = Buffer()
    TransformListener(tfb, node)
    last = {"scene": None, "n": 0, "joints": None}

    def on_scene(m):
        if m.world.octomap.octomap.data:
            last["scene"], last["n"] = m, last["n"] + 1
    node.create_subscription(PlanningScene, "/monitored_planning_scene", on_scene, QoSProfile(depth=5))
    node.create_subscription(JointState, "/joint_states", lambda m: last.__setitem__("joints", m), QoSProfile(depth=5))
    cli = node.create_client(GetParameters, "/robot_state_publisher/get_parameters")
    if not cli.wait_for_service(timeout_sec=10.0):
        raise SystemExit("robot_state_publisher parameter service not available")
    rq = GetParameters.Request()
    rq.names = ["robot_description"]
    fut = cli.call_async(rq)
    rclpy.spin_until_future_complete(node, fut, timeout_sec=10.0)
    urdf = ET.fromstring(fut.result().values[0].string_value)
    specs = []
    for link in urdf.findall("link"):
        for col in link.findall("collision"):
            o = col.find("origin")
            xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
            rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
            g = col.find("geometry")[0]
            specs.append((link.get("name"), g.tag, g.attrib, xyz, rpy))
    t_end = node.get_clock().now().nanoseconds + int(args.wait_s * 1e9)
    n0 = last["n"]
    while rclpy.ok() and last["n"] < n0 + args.frames and node.get_clock().now().nanoseconds < t_end:
        rclpy.spin_once(node, timeout_sec=0.2)
    if last["scene"] is None:
        raise SystemExit("no octomap message received (is octomap:=true, and was depth requested on /camera/depth_request?)")
    oc = last["scene"].world.octomap
    res, leaves = decode_octomap(oc.octomap.data, oc.octomap.resolution or None)
    frame = oc.header.frame_id
    speed = max((abs(v) for v in (last["joints"].velocity if last["joints"] else [0.0])), default=0.0)
    ox, oy, oz = oc.origin.position.x, oc.origin.position.y, oc.origin.position.z
    vox = [(x + ox, y + oy, z + oz) for (x, y, z) in occupied_voxels(leaves, res)]
    shapes = []
    for link, kind, attr, xyz, rpy in specs:
        try:
            tf = tfb.lookup_transform(frame, link, rclpy.time.Time())
        except Exception as e:                                           # a missing TF makes the run INVALID, never silently skipped
            raise SystemExit("TF %s <- %s failed: %s" % (frame, link, e))
        qx, qy, qz, qw = tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z, tf.transform.rotation.w
        Rl = [[1 - 2 * (qy * qy + qz * qz), 2 * (qx * qy - qz * qw), 2 * (qx * qz + qy * qw)],
              [2 * (qx * qy + qz * qw), 1 - 2 * (qx * qx + qz * qz), 2 * (qy * qz - qx * qw)],
              [2 * (qx * qz - qy * qw), 2 * (qy * qz + qx * qw), 1 - 2 * (qx * qx + qy * qy)]]
        cr, sr, cp, sp, cy, sy = math.cos(rpy[0]), math.sin(rpy[0]), math.cos(rpy[1]), math.sin(rpy[1]), math.cos(rpy[2]), math.sin(rpy[2])
        Ro = [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr], [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
              [-sp, cp * sr, cp * cr]]
        R = [[sum(Rl[i][k] * Ro[k][j] for k in range(3)) for j in range(3)] for i in range(3)]
        t = (tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z)
        c = tuple(t[i] + sum(Rl[i][k] * xyz[k] for k in range(3)) for i in range(3))
        if kind == "box":
            shapes.append(Shape(link, "box", c, R=R, half=[float(v) / 2 for v in attr["size"].split()]))
        elif kind == "sphere":
            shapes.append(Shape(link, "sphere", c, r=float(attr["radius"])))
        else:
            raise SystemExit("unsupported collision geometry %s on %s: extend this script" % (kind, link))
    infl = inflation(args.padding, res)
    per, total, first = count_leaks(vox, shapes, infl)
    out = dict(pose=args.pose_name, octomap_frame=frame, resolution=res, padding=args.padding, inflation_m=infl, n_occupied=len(vox),
               n_shapes=len(shapes), leaked_voxels=total, per_link=per, first_leaks=first, max_joint_speed=speed,
               frames_seen=last["n"] - n0, valid=(frame == "base_footprint" and speed < 1e-3))
    json.dump(out, open(args.out, "w"), indent=1)
    print(json.dumps(out))
    rclpy.shutdown()
    return 0 if (out["valid"] and total == 0) else 1


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--live", action="store_true")
    ap.add_argument("--pose-name", default="pose")
    ap.add_argument("--padding", type=float, default=0.01)
    ap.add_argument("--frames", type=int, default=3, help="new octomap messages to wait for")
    ap.add_argument("--wait-s", type=float, default=30.0)
    ap.add_argument("--out", default="leak.json")
    a = ap.parse_args()
    if a.selftest:
        return 0 if selftest() else 1
    if a.live:
        return live(a)
    ap.print_help()
    return 2


if __name__ == "__main__":
    sys.exit(main())
