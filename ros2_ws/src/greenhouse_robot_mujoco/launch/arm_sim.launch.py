"""Arm simulation in MuJoCo: the arm joint trajectory controller (effort, the APPROVED gains; shoulder/elbow retuned in MuJoCo 2026-11-22) on mujoco_ros2_control.

  ros2 launch greenhouse_robot_mujoco arm_sim.launch.py                 # MuJoCo window
  ros2 launch greenhouse_robot_mujoco arm_sim.launch.py headless:=true  # batch runs (tools/mujoco_arm)

What runs:
- the MJCF is generated from the URDF at launch (scripts/generate_mjcf.py --track A --arm effort): `motor` actuators on
  lift, shoulder, elbow and wrist pitch (force range = URDF effort limits, motors.yaml); the shear stays held by its
  position actuator; flat ground (world:=flat, default) with the same tyre-soil inputs as the base sims;
- the base is free on its wheels with ZERO drive command: no base controller runs, so the rear-wheel and steering-nut
  actuators stay at 0 (the base is parked while the arm works; the arm's reactions act on it);
- mujoco_ros2_control with joint_state_broadcaster and arm_controller (joint_trajectory_controller, effort) whose
  gains and constraints are copied UNCHANGED from greenhouse_robot_bringup/config/controllers_effort.yaml. Overrides:
  the published state rate (state_rate:=, measurement only, not part of the control law) and, only when given,
  arm_gains:=<yaml> ({joint: {p, i, d, i_clamp}}) for gain candidates awaiting approval (default: none);
- ground truth of the base on /ground_truth.
Template: teleop_sim.launch.py (ros2_control block generation)."""
import os, subprocess, yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]


def ros2_control_block(mjcf, headless, no_world_cameras=False):
    """Only the arm joints are exported: unexported actuators (wheels, nut) keep their keyframe ctrl (0); the shear's
    hold actuator keeps its keyframe set point."""
    def joint(n):
        return (f'    <joint name="{n}">\n      <command_interface name="effort"/>\n'
                f'      <state_interface name="position"/>\n      <state_interface name="velocity"/>\n'
                f'      <state_interface name="effort"/>\n    </joint>\n')
    return ('  <ros2_control name="MujocoSystem" type="system">\n    <hardware>\n'
            '      <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>\n'
            f'      <param name="mujoco_model">{mjcf}</param>\n      <param name="headless">{headless}</param>\n'
            '      <param name="initial_keyframe">home</param>\n'
            '      <param name="odom_free_joint_name">base_free</param>\n      <param name="odom_topic">/ground_truth</param>\n'
            # tomato_aisle: its MJCF cameras are for offline rendering (tools/tomato_aisle/replay.py); do not let
            # mujoco_ros2_control auto-publish them (16 cameras at 5 Hz)
            + ('      <param name="auto_register_cameras">false</param>\n' if no_world_cameras else '')
            + '    </hardware>\n' + "".join(joint(n) for n in ARM) + '  </ros2_control>\n')


def controllers_yaml(path, state_rate, arm_gains=""):
    """controller_manager + joint_state_broadcaster + arm_controller of controllers_effort.yaml (unchanged gains unless
    arm_gains names a candidate file)."""
    b = os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "config")
    cfg = yaml.safe_load(open(os.path.join(b, "controllers_effort.yaml")))
    cm = cfg["controller_manager"]["ros__parameters"]
    arm = cfg["arm_controller"]
    arm["ros__parameters"]["state_publish_rate"] = float(state_rate)     # measurement only
    if arm_gains:                                                         # candidate gains (not approved)
        for j, g in yaml.safe_load(open(os.path.expanduser(arm_gains))).items():
            arm["ros__parameters"]["gains"][j].update({k: float(v) for k, v in g.items()})
    out = {"controller_manager": {"ros__parameters": {"update_rate": cm["update_rate"],
                                                      **{k: cm[k] for k in ("joint_state_broadcaster", "arm_controller")}}},
           "arm_controller": arm}
    yaml.safe_dump(out, open(path, "w"), sort_keys=False)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    out = os.path.expanduser(arg("out_dir")); os.makedirs(out, exist_ok=True)
    mjcf = os.path.join(out, "robot_arm.xml")
    gen = os.path.join(get_package_share_directory("greenhouse_robot_mujoco"), "scripts", "generate_mjcf.py")
    cmd = ["python3", gen, "--track", "A", "--arm", "effort", "--world", arg("world"), "--tank-fill", arg("tank_fill"),
           "--out", mjcf]
    if arg("visual") == "true": cmd.append("--visual")
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    desc = open(os.path.splitext(mjcf)[0] + ".urdf").read().replace("</robot>", ros2_control_block(mjcf, arg("headless"), arg("world") == "tomato_aisle") + "</robot>")
    ctrl = os.path.join(out, "controllers_arm.yaml"); controllers_yaml(ctrl, arg("state_rate"), arg("arm_gains"))
    return [
        LogInfo(msg=f"MuJoCo arm model: {mjcf} (tank fill {arg('tank_fill')}); controllers: {ctrl}"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both", emulate_tty=True,
             parameters=[{"use_sim_time": True}, ctrl], remappings=[("~/robot_description", "/robot_description")],
             on_exit=Shutdown()),
        Node(package="controller_manager", executable="spawner", output="both",
             arguments=["joint_state_broadcaster", "arm_controller", "--controller-manager-timeout", "60"]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="true = no MuJoCo window"),
        DeclareLaunchArgument("tank_fill", default_value="0", description="pesticide tank fill 0..1 (Gazebo arm tests: 0)"),
        DeclareLaunchArgument("world", default_value="flat", choices=["flat", "greenhouse", "tomato_aisle"],
                              description="ground (tomato_aisle: plants + cuttable leaves, needs greenhouse_mujoco_plugins)"),
        DeclareLaunchArgument("visual", default_value="false", description="true = CAD meshes in the MuJoCo window"),
        DeclareLaunchArgument("state_rate", default_value="1000", description="arm_controller state publish rate [Hz] (measurement)"),
        DeclareLaunchArgument("arm_gains", default_value="", description="candidate gains yaml {joint: {p, i, d, i_clamp}}; empty = approved"),
        DeclareLaunchArgument("out_dir", default_value="~/.ros/greenhouse_mujoco_arm", description="generated model + controller files"),
        OpaqueFunction(function=setup),
    ])
