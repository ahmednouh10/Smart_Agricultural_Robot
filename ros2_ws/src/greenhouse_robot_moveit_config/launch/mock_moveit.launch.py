"""Mock hardware + controllers + move_group in one command.

ros2 launch greenhouse_robot_moveit_config mock_moveit.launch.py [rviz:=true]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory("greenhouse_robot_bringup")
    here = get_package_share_directory("greenhouse_robot_moveit_config")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false", description="true = start RViz"),
        DeclareLaunchArgument("kinematics", default_value="kinematics_analytic_plugin.yaml", description="IK config in config/: kinematics_analytic_plugin.yaml (exact 4-DOF, default) | kinematics.yaml (KDL position-only) | kinematics_kdl_pitchlock.yaml | kinematics_pick_ik*.yaml"),
        DeclareLaunchArgument("pipelines", default_value="ompl", description="comma-separated planning pipelines, first = default (ompl, chomp, ompl_chomp, pilz_industrial_motion_planner)"),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "mock.launch.py"))),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, "launch", "move_group.launch.py")),
                                 launch_arguments={"rviz": LaunchConfiguration("rviz"), "kinematics": LaunchConfiguration("kinematics"),
                                                   "pipelines": LaunchConfiguration("pipelines")}.items()),
    ])
