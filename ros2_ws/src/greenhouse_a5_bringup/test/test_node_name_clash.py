"""No A5 node may reuse an rclpy Node attribute name for its own attribute or method.

Live runs found two such bugs: servo_proxy set self._clients (rclpy's client list) and gt_perception_gateway defined _context()
(rclpy stores the ROS context in self._context, so the call hit the Context object). This test reads the sources, no ROS needed."""
import glob
import inspect
import os
import re

import rclpy.node

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "greenhouse_a5_bringup")


def node_names():
    names = {n for n in dir(rclpy.node.Node) if not n.startswith("__")}
    names |= set(re.findall(r"self\.(_?[A-Za-z_]+)\s*(?::[^=\n]+)?=(?!=)", inspect.getsource(rclpy.node.Node.__init__)))
    return names


def test_no_rclpy_node_name_is_reused():
    taken = node_names()
    bad = {}
    for f in glob.glob(os.path.join(PKG, "*.py")):
        s = open(f).read()
        mine = set(re.findall(r"self\.(_[A-Za-z_]+)\s*(?::[^=\n]+)?=(?!=)", s)) | set(re.findall(r"def (_[A-Za-z_]+)\(self", s))
        clash = sorted(m for m in mine if m in taken and not m.startswith("__"))
        if clash:
            bad[os.path.basename(f)] = clash
    assert not bad, bad


def test_positive_control_detects_the_known_bug():
    taken = node_names()
    assert "_context" in taken and "_clients" in taken
