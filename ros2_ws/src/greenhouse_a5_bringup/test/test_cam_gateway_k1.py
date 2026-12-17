"""RULES a5_camera K1: the camera perception gateway has no path to ground truth - no manifest parameter, no /ground_truth or /leaf_states
subscription, no aisle-manifest reader. Checked on the source of the node and its core (by construction), with a positive control."""
import os
import re

PKG = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "greenhouse_a5_bringup")
FILES = ("cam_perception_gateway.py", "cam_gateway_core.py")
FORBIDDEN = (r"/ground_truth", r"/leaf_states", r"/soft_joint_states", r"manifest_path", r"load_manifest", r"parse_manifest", r"aisle\.json", r"cut_point_world",
             r"FreeJointStateArray")


def violations(src):
    code = "\n".join(line.split("#", 1)[0] for line in src.splitlines())          # comments may name what is NOT used
    code = re.sub(r'"""(.*?)"""', "", code, flags=re.S)                             # so may docstrings
    return [pat for pat in FORBIDDEN if re.search(pat, code)]


def test_camera_gateway_reads_no_ground_truth():
    for f in FILES:
        v = violations(open(os.path.join(PKG, f)).read())
        assert v == [], f"{f} references ground truth: {v}"


def test_positive_control_a_leaky_gateway_is_flagged():
    leaky = 'self.create_subscription(Odometry, "/ground_truth", cb, 10)\nself.declare_parameter("manifest_path", "")\n'
    assert set(violations(leaky)) >= {r"/ground_truth", r"manifest_path"}
