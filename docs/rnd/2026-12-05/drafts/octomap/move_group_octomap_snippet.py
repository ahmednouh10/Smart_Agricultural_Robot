"""DRAFT, NOT INSTALLED, NOT RUN (Phase 1). Shows the changes a Phase-2 patch would make to
ros2_ws/src/greenhouse_robot_moveit_config/launch/move_group.launch.py. Everything is OFF by default (octomap:=false), so existing launches
(mock, gazebo, sim, torque view) stay identical.

Verified against: /opt/ros/humble/lib/python3.10/site-packages/moveit_configs_utils/moveit_configs_builder.py (MoveItConfigsBuilder.sensors_3d(file_path)
exists in the installed 2.5.10 stack; to_dict() merges the sensors dict into the move_group parameters).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder

# 1) new launch arguments (added to generate_launch_description)
EXTRA_ARGS = [
    DeclareLaunchArgument("octomap", default_value="false", description="true = load config/sensors_3d_d405.yaml (stock DepthImageOctomapUpdater)"),
    DeclareLaunchArgument("depth_info_topic", default_value="/camera/color/camera_info",
                          description="sim: the simulated camera has no /camera/aligned_depth_to_color/camera_info, so remap it to the colour info "
                                      "(aligned depth has the colour intrinsics). Real robot with align_depth: leave empty (realsense publishes it)."),
]


# 2) in moveit_config(): one extra builder call, only when the argument is true
def moveit_config_with_octomap(builder: MoveItConfigsBuilder, octomap: bool):
    if octomap:
        builder = builder.sensors_3d(file_path="config/sensors_3d_d405.yaml")   # relative to greenhouse_robot_moveit_config
    return builder


# 3) in launch_setup(): the move_group Node gets the remap and the software-GL environment (octomap only)
def move_group_node(cfg, use_sim_time, octomap, depth_info_topic):
    remaps = []
    if octomap and depth_info_topic:
        remaps.append(("/camera/aligned_depth_to_color/camera_info", depth_info_topic))
    env = {}
    if octomap:
        # mesh_filter (the self filter) links libglut/libGLEW/libGLX and opens a hidden GLUT window: move_group then needs an X display.
        # Force the CPU rasteriser (Mesa llvmpipe): never the AMD iGPU on the laptop (project rule), nothing special on the Pi.
        env = {"LIBGL_ALWAYS_SOFTWARE": "1"}
        # Headless Pi 4: start move_group under a virtual display, e.g. `xvfb-run -a ros2 launch ...` (package xvfb, not installed on the laptop).
    return Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                parameters=[cfg.to_dict(), {"use_sim_time": use_sim_time}], remappings=remaps, additional_env=env)
