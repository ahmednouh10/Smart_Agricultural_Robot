"""Watch the mobile base drive in Gazebo with live plots (real motor limits from motors.yaml).

ros2 launch greenhouse_robot_bringup base_demo.launch.py [scenario:=row|manual|ramp|hillstart|flat|steer|e1|e2] [drive:=sg775|ideal|...]
                                                         [final_drive:=..] [tank_fill:=0..1] [mu:=0.5]

Starts Gazebo with its window (effort mode), the live plot window and the chosen scenario:
  row   : (default) tomato greenhouse (worlds/greenhouse.world): lift up, drive down the aisle, stop at stations, reach the
          plant lines on both sides at full height, reverse back to the start
  manual: tomato greenhouse, drive it yourself:  ros2 run teleop_twist_keyboard teleop_twist_keyboard
  ramp  : 0.2 m/s up the ramp of worlds/ramp_5deg.world (flat x = 0..3 m, 5 deg ramp to x = 11 m)
  flat  : forward / reverse on the flat approach (row pattern)
  steer : steering sweeps standing and rolling
  e1    : reference-paper Fig. 10 test on worlds/flat_30m.world: constant wheel speed 111.25 deg/s (0.2 m/s), 120.8 s
  e2    : reference-paper Fig. 11 test: CONSTANT motor torque = the drive's rated torque (motors.yaml), 120.8 s
e1/e2 show the paper's 5 signals (plot layout "paper"); the others the 6-panel "base" layout.
"""
import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    bringup = get_package_share_directory("greenhouse_robot_bringup")
    motors = yaml.safe_load(open(os.path.join(bringup, "config", "motors.yaml")))
    drive = arg("drive") or motors["default_drive"]
    scenario = arg("scenario"); paper = scenario in ("e1", "e2")
    sim_args = {"mode": "effort", "gui": "true", "mu": arg("mu"), "tank_fill": arg("tank_fill"), "drive": drive,
                "final_drive": arg("final_drive"),
                "world": os.path.join(bringup, "worlds", "flat_30m.world" if paper else
                                      "greenhouse.world" if scenario in ("row", "manual") else "ramp_5deg.world")}
    if scenario == "e2":
        sim_args.update(drive_input="torque", motor_torque=str(motors["drive_options"][drive]["rated"]))
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(bringup, "launch", "sim.launch.py")),
                                   launch_arguments=sim_args.items())
    later = [Node(package="greenhouse_robot_bringup", executable="live_plot.py", output="screen",
                  arguments=[drive, arg("final_drive"), "paper" if paper else "base"])]
    if scenario != "manual":
        later.append(Node(package="greenhouse_robot_bringup", executable="base_scenario.py", output="screen",
                          arguments=[scenario]))
    return [sim, TimerAction(period=25.0, actions=later)]   # wait for Gazebo and the controllers


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("scenario", default_value="row", description="row | manual | ramp | hillstart | flat | steer | e1 | e2"),
        DeclareLaunchArgument("drive", default_value="", description="rear drive name from motors.yaml (empty = default_drive in motors.yaml)"),
        DeclareLaunchArgument("final_drive", default_value="", description="differential final drive (empty = motors.yaml)"),
        DeclareLaunchArgument("mu", default_value="0.5", description="wheel-soil friction coefficient"),
        DeclareLaunchArgument("tank_fill", default_value="0", description="fill level 0..1 of all 4 pesticide tanks"),
        OpaqueFunction(function=setup),
    ])
