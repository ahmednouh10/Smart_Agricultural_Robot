"""RViz2 view of the arm's required torques (Pinocchio RNEA on the MJCF, live).

    source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
    ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py            # cycle through the 30 reach moves
    ros2 launch tools/pinocchio_dynamics/rviz_torques.launch.py target:=7 speed:=0.5

Laptop safety (greenhouse-deployable-sim skill): RViz is forced onto Mesa, never the NVIDIA GPU.
Run analyze.py first (it writes sim_results/pinocchio_dynamics/trajectories.npz).
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, Shutdown
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration

HERE = os.path.dirname(os.path.abspath(__file__))
MESA = {"__GLX_VENDOR_LIBRARY_NAME": "mesa", "__EGL_VENDOR_LIBRARY_FILENAMES": "/usr/share/glvnd/egl_vendor.d/50_mesa.json"}


def generate_launch_description():
    args = [DeclareLaunchArgument("target", default_value="-1", description="target id 0-29, -1 = cycle all"),
            DeclareLaunchArgument("speed", default_value="1.0", description="replay speed factor"),
            DeclareLaunchArgument("rviz", default_value="true", description="false = replay node only (headless test)"),
            DeclareLaunchArgument("tool_force", default_value="-1.0", description="N, stalk pushes back along the approach; -1 = design F_TCP; 0 = motion only")]
    replay = ExecuteProcess(
        cmd=[sys.executable, os.path.join(HERE, "rviz_torque_replay.py"), "--ros-args",
             "-p", ["target:=", LaunchConfiguration("target")], "-p", ["speed:=", LaunchConfiguration("speed")],
             "-p", ["tool_force:=", LaunchConfiguration("tool_force")]],
        name="pinocchio_torque_replay", output="screen", on_exit=Shutdown())
    rviz = ExecuteProcess(cmd=["nice", "-n", "10", "rviz2", "-d", os.path.join(HERE, "rviz_torques.rviz")],
                          name="rviz2", output="screen", additional_env=MESA, on_exit=Shutdown(),
                          condition=IfCondition(LaunchConfiguration("rviz")))
    return LaunchDescription(args + [replay, rviz])
