"""Interactive MoveIt in RViz driving the arm in Gazebo, with the hybrid method's exact IK (M2b.2 analytic plugin).

  ros2 launch greenhouse_robot_moveit_config gazebo_moveit.launch.py [scene:=true] [world:=<file>]

- Gazebo (GUI) runs the robot in effort mode with the sized motor limits (greenhouse_robot_bringup/sim.launch.py).
- move_group uses the closed-form 4-DOF IK plugin (kinematics_analytic_plugin.yaml): dragging the RViz marker gives an exact
  pose with the requested pitch; the heading follows from the position (it is not free on this arm).
- Planning pipelines (RViz 'Planning Pipeline' drop-down): ompl_chomp (default, hybrid's planner), ompl (fallback when CHOMP
  fails in tight spots), pilz_industrial_motion_planner (LIN for straight approaches), chomp.
- scene:=true loads the Stage B greenhouse obstacles (beds, stems, leaves) into MoveIt and shows them in Gazebo.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    bringup = get_package_share_directory("greenhouse_robot_bringup")
    here = get_package_share_directory("greenhouse_robot_moveit_config")
    ws = os.path.abspath(os.path.join(here, "..", "..", "..", ".."))               # <ws>/install/<pkg>/share/<pkg>
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "sim.launch.py")),
                                   launch_arguments={"mode": "effort", "gui": "true", "world": LaunchConfiguration("world")}.items())
    mg = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(here, "launch", "move_group.launch.py")),
                                  launch_arguments={"use_sim_time": "true", "sim_mode": "gazebo", "rviz": "true",
                                                    "kinematics": "kinematics_analytic_plugin.yaml",
                                                    "pipelines": "ompl_chomp,ompl,pilz_industrial_motion_planner,chomp"}.items())
    scene = ExecuteProcess(cmd=["python3", os.path.join(ws, "tools", "moveit_demo", "load_scene.py")], output="screen",
                           condition=IfCondition(LaunchConfiguration("scene")))
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value=os.path.join(bringup, "worlds", "flat_30m.world"), description="Gazebo world file"),
        DeclareLaunchArgument("scene", default_value="true", description="true = load the greenhouse planning scene into MoveIt and Gazebo"),
        sim,
        TimerAction(period=15.0, actions=[mg]),          # after Gazebo, robot_state_publisher and the controllers are up
        TimerAction(period=30.0, actions=[scene]),
    ])
