"""Perception next to mission_sim.launch.py (world:=tomato_aisle): simulated D405 + leaflet detector + petiole estimator.

  ros2 launch greenhouse_robot_mujoco mission_sim.launch.py world:=tomato_aisle headless:=true      # terminal 1
  ros2 launch greenhouse_perception perception_sim.launch.py                                          # terminal 2

The nodes need rclpy (system Python 3.10) AND mujoco / ultralytics / torch: they run with the interpreter of ~/venvs/yolo
(Python 3.10, --system-site-packages; mujoco 3.17, because mujoco 4.0.1 needs Python >= 3.11). Nothing is installed into the
system Python. Heavy work runs under `nice -n 19`, rendering is NVIDIA EGL by default (renderer:=llvmpipe for the CPU rasteriser), YOLO runs on CUDA (device:=cpu for the fallback); never the AMD iGPU, ROS_DOMAIN_ID is inherited.
mjcf / manifest default to the files mission_sim.launch.py writes to ~/.ros/greenhouse_mujoco_mission/."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration



def setup(context):
    arg = lambda n: os.path.expanduser(LaunchConfiguration(n).perform(context))
    cfg = os.path.join(get_package_share_directory("greenhouse_perception"), "config", "perception.yaml")
    py, mjcf = arg("python"), arg("mjcf"); manifest = os.path.splitext(mjcf)[0] + ".aisle.json"
    base = ["nice", "-n", "19", py, "-m"]; ros = ["--ros-args", "--params-file", cfg, "-p", "use_sim_time:=true"]
    env = dict(os.environ, PERCEPTION_RENDERER=arg("renderer"))
    nodes = [("greenhouse_perception.d405_sim_camera", ["-p", f"mjcf:={mjcf}", "-p", f"manifest:={manifest}", "-p", f"rate_hz:={arg('rate_hz')}"]),
             ("greenhouse_perception.leaf_detector", ["-p", f"model_path:={arg('model_path')}", "-p", f"device:='{arg('device')}'"]),
             ("greenhouse_perception.petiole_estimator", [])]
    return [ExecuteProcess(cmd=base + [m] + ros + extra, additional_env=env, output="screen", name=m.split(".")[-1]) for m, extra in nodes]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("python", default_value="~/venvs/yolo/bin/python", description="interpreter with rclpy + mujoco + ultralytics"),
        DeclareLaunchArgument("mjcf", default_value="~/.ros/greenhouse_mujoco_mission/robot_mission.xml", description="generated MJCF (tomato_aisle)"),
        DeclareLaunchArgument("model_path", default_value="~/Assem6_urdf/models/best.pt", description="AI team's YOLO26-L pose model"),
        DeclareLaunchArgument("renderer", default_value="nvidia", description="nvidia (NVIDIA EGL, default, amendment A2) | llvmpipe (CPU software rasteriser)"),
        DeclareLaunchArgument("device", default_value="0", description="YOLO device: 0 = CUDA, cpu"),
        DeclareLaunchArgument("rate_hz", default_value="2.0", description="camera frame rate"),
        OpaqueFunction(function=setup),
    ])
