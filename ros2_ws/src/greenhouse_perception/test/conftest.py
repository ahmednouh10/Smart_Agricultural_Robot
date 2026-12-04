"""pytest setup: run with the perception interpreter and a sourced ROS environment (message types, arm IK):
  source install/setup.bash; cd src/greenhouse_perception; ~/venvs/yolo/bin/python -m pytest -q test
Mesa EGL is forced before mujoco is imported (never the NVIDIA GPU)."""
import os
import sys

os.environ.setdefault("MUJOCO_GL", "egl")
os.environ.setdefault("__GLX_VENDOR_LIBRARY_NAME", "mesa")
os.environ.setdefault("__EGL_VENDOR_LIBRARY_FILENAMES", "/usr/share/glvnd/egl_vendor.d/50_mesa.json")
os.environ.setdefault("LIBGL_ALWAYS_SOFTWARE", "1")                       # Mesa llvmpipe (CPU), see mirror.py
os.environ.setdefault("GALLIUM_DRIVER", "llvmpipe")
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))                                                         # greenhouse_perception
sys.path.insert(0, os.path.join(HERE, "..", "..", "greenhouse_robot_mujoco", "scripts"))             # leaf_photo_lib, tomato_aisle
