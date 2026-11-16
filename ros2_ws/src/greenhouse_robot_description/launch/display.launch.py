"""robot_state_publisher + joint_state_publisher(_gui) + RViz for inspecting the description.

ros2 launch greenhouse_robot_description display.launch.py [gui:=false] [rviz:=false]
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare("greenhouse_robot_description")
    gui = LaunchConfiguration("gui")
    rviz = LaunchConfiguration("rviz")

    robot_description = ParameterValue(
        Command([
            "xacro ", PathJoinSubstitution([pkg, "urdf", "greenhouse_robot.urdf.xacro"]),
            " use_ros2_control:=false",
            " steering_linkage_visuals:=", LaunchConfiguration("steering_linkage_visuals"),
        ]),
        value_type=str,
    )

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true", description="joint_state_publisher_gui sliders"),
        DeclareLaunchArgument("rviz", default_value="true", description="true = start RViz"),
        DeclareLaunchArgument("steering_linkage_visuals", default_value="true", description="true = show the steering rack and tie rods"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}], output="screen"),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui", condition=IfCondition(gui)),
        Node(package="joint_state_publisher", executable="joint_state_publisher", condition=UnlessCondition(gui)),
        Node(package="rviz2", executable="rviz2", arguments=["-d", PathJoinSubstitution([pkg, "rviz", "display.rviz"])],
             condition=IfCondition(rviz), output="screen"),
    ])
