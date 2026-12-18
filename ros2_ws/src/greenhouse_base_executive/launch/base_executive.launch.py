"""Base executive of the A5 migration (Phase 2, NOT yet run in simulation, NOT included by any existing launch file).

Starts: twist_mux (priorities teleop 100, row 50, /cmd_vel_hold 255, lock /hold_chassis 255; output remapped to /cmd_vel),
row_drive (DriveSegment server) and safety_supervisor (/safety/status).

Start-up rule (decision 14): twist_mux locks the chassis until /hold_chassis false is published. With the BT absent nothing moves,
teleop included. Bench override:  ros2 launch greenhouse_base_executive base_executive.launch.py bench_override:=true
(the same as: ros2 topic pub -r 10 /hold_chassis std_msgs/msg/Bool "{data: false}").
Existing teleop/scripts must publish /cmd_vel_teleop (not /cmd_vel) once this launch file is used.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    cfg = PathJoinSubstitution([FindPackageShare("greenhouse_base_executive"), "config"])
    fused = ParameterValue(LaunchConfiguration("use_ekf"), value_type=bool)
    use_sim_time = {"use_sim_time": LaunchConfiguration("use_sim_time")}
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("use_ekf", default_value="false",
                              description="true: row_drive stops on /odometry/filtered (real.launch.py use_ekf:=true); false: on the wheel odometry"),
        DeclareLaunchArgument("bench_override", default_value="false",
                              description="true: publish /hold_chassis false at 10 Hz (bench teleop without the BT). Never with the BT."),
        Node(package="twist_mux", executable="twist_mux", name="twist_mux", output="screen",
             parameters=[PathJoinSubstitution([cfg, "twist_mux.yaml"]), use_sim_time],
             remappings=[("cmd_vel_out", "/cmd_vel")]),
        Node(package="greenhouse_base_executive", executable="row_drive", name="row_drive", output="screen",
             parameters=[PathJoinSubstitution([cfg, "row_drive.yaml"]), use_sim_time,
                         {"along_row": fused, "odom_topic": PythonExpression(["'/odometry/filtered' if '", LaunchConfiguration("use_ekf"), "' == 'true' else '/odom'"])}]),
        Node(package="greenhouse_base_executive", executable="safety_supervisor", name="safety_supervisor", output="screen",
             parameters=[PathJoinSubstitution([cfg, "safety_supervisor.yaml"]), use_sim_time]),
        ExecuteProcess(cmd=["ros2", "topic", "pub", "-r", "10", "/hold_chassis", "std_msgs/msg/Bool", "{data: false}"],
                       condition=IfCondition(LaunchConfiguration("bench_override")), output="screen"),
    ])
