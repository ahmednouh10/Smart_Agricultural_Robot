"""F2 rig (MUJOCO_BASE_PLAN.md §13): robot_state_publisher + mujoco_ros2_control's ros2_control_node (headless) +
the base controllers, chained as in sim.launch.py. Run make_rig.py first. Source /opt/ros/humble, ~/mujoco_ws/install
and Assem6_urdf/ros2_ws/install (for greenhouse_robot_controllers)."""
import os
from launch import LaunchDescription
from launch.actions import Shutdown
from launch_ros.actions import Node

HERE = os.path.dirname(os.path.abspath(__file__))


def generate_launch_description():
    desc = open(os.path.join(HERE, "rig_description.urdf")).read()
    return LaunchDescription([
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both", emulate_tty=True,
             parameters=[{"use_sim_time": True}, os.path.join(HERE, "rig_controllers.yaml")],
             remappings=[("~/robot_description", "/robot_description"),
                         ("/ackermann_steering_controller/reference_unstamped", "/cmd_vel")],
             on_exit=Shutdown()),
        # order matters: the differential controller must be active before ackermann is chained into it
        Node(package="controller_manager", executable="spawner", output="both",
             arguments=["joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller",
                        "--controller-manager-timeout", "60"]),
    ])
