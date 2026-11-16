"""ros2_control with mock_components/GenericSystem (no physics) + all controllers.

ros2 launch greenhouse_robot_bringup mock.launch.py [rviz:=true] [use_ekf:=false]

Topics:  /cmd_vel (geometry_msgs/Twist) -> ackermann_steering_controller, /odom, /tf (odom->base_footprint)
Actions: /arm_controller/follow_joint_trajectory, /blade_controller/gripper_cmd
use_ekf:=true -> the controller does NOT publish odom->base_footprint (robot_localization will own it).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

# controller topics -> conventional names (sim uses the same names via <ros><remapping> in the gazebo xacro)
BASE_REMAPS = [
    ("/ackermann_steering_controller/tf_odometry", "/tf"),
    ("/ackermann_steering_controller/odometry", "/odom"),
    ("/ackermann_steering_controller/reference_unstamped", "/cmd_vel"),
]


def controller_spawners(bringup, use_ekf, timeout="30", use_sim_time=False):
    """Spawners for all controllers; the ackermann one gets the EKF overlay when use_ekf is true."""
    common = ["--controller-manager", "/controller_manager", "--controller-manager-timeout", timeout]
    ekf_overlay = PathJoinSubstitution([bringup, "config", "ekf_odom_tf_off.yaml"])
    params = [{"use_sim_time": use_sim_time}]
    nodes = [Node(package="controller_manager", executable="spawner", output="screen", parameters=params,
                  arguments=[c] + common)
             for c in ["joint_state_broadcaster", "arm_controller", "blade_controller"]]
    nodes.append(Node(package="controller_manager", executable="spawner", output="screen", parameters=params,
                      arguments=["ackermann_steering_controller"] + common,
                      condition=UnlessCondition(use_ekf)))
    nodes.append(Node(package="controller_manager", executable="spawner", output="screen", parameters=params,
                      arguments=["ackermann_steering_controller", "--param-file", ekf_overlay] + common,
                      condition=IfCondition(use_ekf)))
    return nodes


def generate_launch_description():
    desc = FindPackageShare("greenhouse_robot_description")
    bringup = FindPackageShare("greenhouse_robot_bringup")
    controllers_file = PathJoinSubstitution([bringup, "config", "controllers.yaml"])
    use_ekf = LaunchConfiguration("use_ekf")

    robot_description = {"robot_description": ParameterValue(
        Command(["xacro ", PathJoinSubstitution([desc, "urdf", "greenhouse_robot.urdf.xacro"]), " sim_mode:=mock"]),
        value_type=str)}

    nodes = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description], output="screen"),
        # Humble 2.5x: controller_manager reads the URDF from robot_state_publisher's topic
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[controllers_file],
             remappings=BASE_REMAPS + [("~/robot_description", "/robot_description")], output="screen"),
        Node(package="rviz2", executable="rviz2", condition=IfCondition(LaunchConfiguration("rviz")),
             arguments=["-d", PathJoinSubstitution([desc, "rviz", "display.rviz"])]),
    ] + controller_spawners(bringup, use_ekf)

    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="false", description="true = start RViz"),
        DeclareLaunchArgument("use_ekf", default_value="false",
                              description="true: robot_localization owns odom->base_footprint (controller TF off)"),
    ] + nodes)
