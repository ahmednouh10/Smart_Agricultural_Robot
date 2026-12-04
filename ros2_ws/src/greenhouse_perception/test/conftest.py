"""pytest setup: run with the perception interpreter and a sourced ROS environment (message types, arm IK):
  source install/setup.bash; cd src/greenhouse_perception; ~/venvs/yolo/bin/python -m pytest -q test
"""
import os
import sys

os.environ.setdefault("PERCEPTION_RENDERER", "llvmpipe")      # tests: CPU rasteriser (deterministic, no GPU needed); the nodes default to NVIDIA EGL (amendment A2)
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))                                                         # greenhouse_perception
sys.path.insert(0, os.path.join(HERE, "..", "..", "greenhouse_robot_mujoco", "scripts"))             # leaf_photo_lib, tomato_aisle
