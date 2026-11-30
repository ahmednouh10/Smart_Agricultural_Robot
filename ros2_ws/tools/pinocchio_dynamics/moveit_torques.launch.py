"""MoveIt 2 (mock motors) + RViz2 MotionPlanning panel + live Pinocchio torque / motor-load view, in one command.

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    cd ~/Assem6_urdf/ros2_ws
    ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py                  # 1 N approach design (cut-cycle model: datasheet motors, guide friction) + friction
    ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py tool_force:=2.0  # 2 N worst case
    ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py tool_force:=0.0  # motion + friction only

In RViz: MotionPlanning panel -> Planning tab -> Goal State: <random valid> -> Plan (the verdict appears) -> Execute.
Every planned motion is logged to ~/.ros/pinocchio_moveit_sessions/<start time>.csv.
Nothing in the existing MoveIt / controller / robot configuration is changed: mock_moveit.launch.py is included as is.
Laptop safety: RViz on Mesa (never the NVIDIA GPU), nice -n 10.
"""
import importlib.util
import os
import sys

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, GroupAction, IncludeLaunchDescription, OpaqueFunction, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))
MESA = {"__GLX_VENDOR_LIBRARY_NAME": "mesa", "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/50_mesa.json"}
MOVEIT_PKG = "greenhouse_robot_moveit_config"
VIEW = {"Distance": 3.4, "Focal Point": {"X": 0.25, "Y": -0.45, "Z": 1.0}, "Pitch": 0.35, "Yaw": 0.6}
MARKERS = {"Class": "rviz_default_plugins/MarkerArray", "Name": "Pinocchio torques (MJCF)", "Enabled": True, "Namespaces": {},
           "Topic": {"Depth": 5, "Durability Policy": "Volatile", "History Policy": "Keep Last", "Reliability Policy": "Reliable",
                     "Value": "/pinocchio/markers"}}


def moveit_config():
    """The same MoveItConfigs move_group.launch.py builds (mock, analytic IK, OMPL = mock_moveit.launch.py defaults)."""
    path = os.path.join(get_package_share_directory(MOVEIT_PKG), "launch", "move_group.launch.py")
    spec = importlib.util.spec_from_file_location("greenhouse_move_group_launch", path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod.moveit_config()


def merged_rviz_config():
    """The project's moveit.rviz + one MarkerArray display for the torque view, written to ~/.ros/pinocchio_moveit/."""
    cfg = yaml.safe_load(open(os.path.join(get_package_share_directory(MOVEIT_PKG), "config", "moveit.rviz")))
    cfg["Visualization Manager"]["Displays"].append(MARKERS)
    cfg["Visualization Manager"]["Views"]["Current"].update(VIEW)          # wider framing: robot + load bars + history + verdict
    out = os.path.expanduser("~/.ros/pinocchio_moveit/moveit_torques.rviz"); os.makedirs(os.path.dirname(out), exist_ok=True)
    yaml.safe_dump(cfg, open(out, "w"), sort_keys=False)
    return out


def setup(context):
    actions = [ExecuteProcess(cmd=["nice", "-n", "10", sys.executable, os.path.join(HERE, "moveit_torque_monitor.py"), "--ros-args",
                                   "-p", f"tool_force:={float(LaunchConfiguration('tool_force').perform(context))}",
                                   "-p", f"history_s:={float(LaunchConfiguration('history_s').perform(context))}"],
                              name="moveit_torque_monitor", output="screen")]
    if LaunchConfiguration("rviz").perform(context) == "true":
        cfg = moveit_config()
        actions.append(Node(package="rviz2", executable="rviz2", name="rviz2_torques", output="log", prefix="nice -n 10",
                            arguments=["-d", merged_rviz_config()], additional_env=MESA, on_exit=Shutdown(),
                            parameters=[cfg.robot_description, cfg.robot_description_semantic, cfg.robot_description_kinematics,
                                        cfg.planning_pipelines, cfg.joint_limits]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true", description="false = headless (smoke tests)"),
        DeclareLaunchArgument("tool_force", default_value="1.0", description="N at the tool, worst direction; default 1 = the approach design of the cut-cycle check; 2 = worst case; -1 = design value from results.json; 0 = motion + friction"),
        DeclareLaunchArgument("history_s", default_value="8.0", description="seconds of motor-load history shown in RViz"),
        # scoped: the include's rviz:=false must not overwrite this file's own `rviz` argument (Humble launch configurations
        # set by an include leak into the parent scope otherwise, and the torque RViz silently never started)
        GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(MOVEIT_PKG), "launch", "mock_moveit.launch.py")),
                                     launch_arguments={"rviz": "false"}.items())]),
        OpaqueFunction(function=setup),
    ])
