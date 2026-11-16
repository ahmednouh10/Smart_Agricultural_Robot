"""Gazebo Classic 11 + gazebo_ros2_control: spawn the robot and start all controllers.

ros2 launch greenhouse_robot_bringup sim.launch.py [mode:=effort|position] [drive:=sg775|ideal|...] [mu:=0.5] [kp:=500000] [kd:=3000]
    [world:=<file>] [tank_fill:=0..1] [enable_camera:=true] [use_ekf:=false] [gui:=false] [rviz:=false]

mode:=position  joints are moved kinematically (sim_mode gazebo, controllers.yaml): fast, no torques.
mode:=effort    joints are torque/force driven with real motor limits (sim_mode gazebo_effort,
                controllers_effort.yaml): use it to measure joint torques and wheel loads.
world           default worlds/greenhouse.world: tomato greenhouse, soil mu 0.40 (Gazebo uses the smaller of the tyre mu and
                the soil mu, so mu:= above 0.40 has no effect there). Other worlds: flat_30m.world, ramp_5deg.world (tyre mu decides).
mu, kp, kd      wheel-soil friction, contact stiffness [N/m], contact damping [N s/m] (defaults: reference paper).
mu_rear_left/right  optional friction of one rear tyre (empty = mu), for the open-differential unequal-grip test.
drive           sg775 | ideal | twin_36gp555 | 32gp31zy_30rpm (default: default_drive in motors.yaml): rear drive from motors.yaml drive_options.
drive_input     speed (default: speed PID on the mean rear-wheel speed) | torque (open loop: constant motor torque
                motor_torque [N m] while a forward/backward speed is commanded; still clamped by the motor curve).
final_drive     differential final-drive ratio (default: the drive's ratio in motors.yaml). The drive and steering motor
                data in motors.yaml are the single source: they set the base controller's motor curves and the rear-wheel
                joint limits (effort = stall x final_drive x efficiency / 2, velocity = no-load speed / final_drive).
crr             rolling resistance coefficient (default 0.10, math model). It is an INPUT: applied as a Coulomb friction
                torque C_rr x N_i x r on each wheel joint, N_i = static wheel load for the chosen tank_fill.
Topics: /cmd_vel, /odom, /joint_states (with effort), /ground_truth, /ft/<joint>, /camera/*, /clock
"""
import os
import tempfile

import xacro
import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument, EmitEvent, IncludeLaunchDescription,
                            OpaqueFunction, RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def strip_comments(node):
    """gazebo_ros2_control 0.4.x passes the URDF as a --param override and rcl rejects XML comments: remove them."""
    for child in list(node.childNodes):
        if child.nodeType == child.COMMENT_NODE:
            node.removeChild(child)
        else:
            strip_comments(child)


def wheel_friction(crr, fill):
    """Rolling-resistance torque per wheel [N m] = C_rr * N_i * r, N_i = static load (math model props(), same numbers)."""
    g, r, L = 9.81, 0.103, 0.390
    M_e, X_e, M_f, X_f = 35.6, 0.167, 35.6 + 4 * 3.08, 0.111
    M = M_e + fill * (M_f - M_e)
    X = X_e if fill <= 0 else (M_e * X_e + (M - M_e) * (M_f * X_f - M_e * X_e) / (M_f - M_e)) / M
    n_front, n_rear = M * g * X / L / 2, M * g * (L - X) / L / 2
    return crr * n_rear * r, crr * n_front * r


def motor_setup(bringup, controllers_file, drive_name, final_drive, drive_input, motor_torque, arm_ff=""):
    """Copy controllers_effort.yaml with the drive/steering motor data from motors.yaml and the chosen final drive."""
    motors = yaml.safe_load(open(os.path.join(bringup, "config", "motors.yaml")))
    drive = motors["drive_options"][drive_name or motors["default_drive"]]
    steer = motors["steering"]
    fd = float(final_drive) if final_drive else float(drive["ratio"])
    cfg = yaml.safe_load(open(controllers_file))
    p = cfg["differential_effort_controller"]["ros__parameters"]
    p["drive_motor"] = {"stall_torque": float(drive["torque"]), "no_load_speed": float(drive["max_speed"]),
                        "ratio": fd, "efficiency": float(drive["efficiency"])}
    p["drive_input"] = drive_input
    p["motor_torque"] = float(motor_torque)
    p["steer_motor"] = {"holding_torque": float(steer["torque"]), "max_speed": float(steer["max_speed"]),
                        "ratio": float(steer["ratio"]), "efficiency": float(steer["efficiency"])}
    # optional velocity feed-forward for the arm controller (test only; the tuned gains file is not changed): "joint=value,..."
    for item in [x for x in (arm_ff or "").split(",") if "=" in x]:
        j, v = item.split("="); cfg["arm_controller"]["ros__parameters"]["gains"][j.strip()]["ff_velocity_scale"] = float(v)
    out = os.path.join(tempfile.mkdtemp(prefix="gh_ctrl_"), "controllers_effort.yaml")
    yaml.safe_dump(cfg, open(out, "w"))
    wheel_effort = drive["torque"] * fd * drive["efficiency"] / drive.get("shared_by", 2)
    return out, wheel_effort, drive["max_speed"] / fd


def set_rear_wheel_limits(doc, effort, velocity):
    for j in doc.getElementsByTagName("joint"):
        if j.getAttribute("name") in ("rear_left_wheel_joint", "rear_right_wheel_joint"):
            for lim in j.getElementsByTagName("limit"):
                lim.setAttribute("effort", f"{effort:.4g}"); lim.setAttribute("velocity", f"{velocity:.4g}")


def running_gzserver():
    """PIDs of gzserver processes already running (a second launch would attach its tools to the old simulation)."""
    pids = []
    for d in os.listdir("/proc"):
        if d.isdigit():
            try:
                if open(f"/proc/{d}/comm").read().strip() == "gzserver": pids.append(int(d))
            except OSError:
                pass
    return pids


def shutdown_on_failure(event, context):
    """Stop the whole launch when the simulator exits or the robot/controllers fail to come up, so no orphan
    robot_state_publisher / launch process is left behind for a later run to attach to."""
    name = event.action.name or ""
    if "gzserver" in name or (("spawn_entity" in name or "spawner" in name) and event.returncode != 0):
        return [EmitEvent(event=Shutdown(reason=f"{name} exited with code {event.returncode}"))]
    return None


def launch_setup(context):
    arg = lambda name: LaunchConfiguration(name).perform(context)
    if arg("allow_running_gazebo") != "true" and running_gzserver():
        raise RuntimeError(f"gzserver already running (pid {running_gzserver()}): stop it first, or pass "
                           "allow_running_gazebo:=true. Two simulations share one Gazebo master and one ROS graph.")
    desc = get_package_share_directory("greenhouse_robot_description")
    bringup = get_package_share_directory("greenhouse_robot_bringup")
    effort = arg("mode") == "effort"
    controllers_file = os.path.join(bringup, "config", "controllers_effort.yaml" if effort else "controllers.yaml")
    if effort:   # motor data from motors.yaml + chosen final drive
        controllers_file, wheel_effort, wheel_velocity = motor_setup(
            bringup, controllers_file, arg("drive"), arg("final_drive"), arg("drive_input"), arg("motor_torque"), arg("arm_ff"))

    fr_rear, fr_front = wheel_friction(float(arg("crr")), float(arg("tank_fill")))

    # robot description
    doc = xacro.process_file(os.path.join(desc, "urdf", "greenhouse_robot.urdf.xacro"), mappings={
        "sim_mode": "gazebo_effort" if effort else "gazebo",
        "controllers_file": controllers_file,
        "enable_camera": arg("enable_camera"),
        "mu": arg("mu"), "kp": arg("kp"), "kd": arg("kd"), "mu_rear_left": arg("mu_rear_left"), "mu_rear_right": arg("mu_rear_right"), "wheel_slip": arg("wheel_slip"),
        "wheel_friction_rear": f"{fr_rear:.4f}", "wheel_friction_front": f"{fr_front:.4f}",
        **{f"tank_fill_{k}": arg("tank_fill") for k in (1, 2, 3, 4)}})
    strip_comments(doc)
    if effort:
        set_rear_wheel_limits(doc, wheel_effort, wheel_velocity)
    rsp = Node(package="robot_state_publisher", executable="robot_state_publisher", output="screen",
               parameters=[{"robot_description": doc.toxml(), "use_sim_time": True}])

    gzserver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gzserver.launch.py")),
        launch_arguments={"world": arg("world"), "verbose": "true"}.items())
    nodes = [gzserver, rsp]
    if arg("gui") == "true":
        nodes.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("gazebo_ros"), "launch", "gzclient.launch.py"))))

    nodes.append(Node(package="gazebo_ros", executable="spawn_entity.py", output="screen",
                      arguments=["-topic", "robot_description", "-entity", "greenhouse_robot",
                                 "-x", arg("spawn_x"), "-y", arg("spawn_y"), "-z", arg("spawn_z"), "-timeout", "60"]))

    # controllers (the controller_manager runs inside gzserver). Order matters for the effort chain:
    # differential_effort_controller must be active before ackermann_steering_controller is chained into it.
    base = (["differential_effort_controller"] if effort else []) + ["ackermann_steering_controller"]
    spawner_args = ["joint_state_broadcaster", "arm_controller", "blade_controller"] + base
    if arg("use_ekf") == "true":   # robot_localization will own odom->base_footprint
        spawner_args += ["--param-file", os.path.join(bringup, "config", "ekf_odom_tf_off.yaml")]
    nodes.append(Node(package="controller_manager", executable="spawner", output="screen",
                      arguments=spawner_args + ["--controller-manager-timeout", "120"]))

    if arg("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", parameters=[{"use_sim_time": True}],
                          arguments=["-d", os.path.join(desc, "rviz", "display.rviz")]))
    return nodes


def generate_launch_description():
    bringup = get_package_share_directory("greenhouse_robot_bringup")
    desc = get_package_share_directory("greenhouse_robot_description")
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="effort", description="effort (torque-driven) | position (kinematic)"),
        DeclareLaunchArgument("mu", default_value="0.5", description="wheel-soil friction coefficient"),
        DeclareLaunchArgument("wheel_slip", default_value="0", description="ODE force-dependent slip of the tyres [(m/s)/N], 0 = off (stick/slide)"),
        DeclareLaunchArgument("mu_rear_left", default_value="", description="rear-left tyre friction (empty = mu); unequal-grip test"),
        DeclareLaunchArgument("mu_rear_right", default_value="", description="rear-right tyre friction (empty = mu); unequal-grip test"),
        DeclareLaunchArgument("kp", default_value="500000", description="wheel-soil contact stiffness [N/m]"),
        DeclareLaunchArgument("kd", default_value="3000", description="wheel-soil contact damping [N s/m]"),
        DeclareLaunchArgument("crr", default_value="0.10", description="rolling resistance coefficient (input)"),
        DeclareLaunchArgument("drive", default_value="", description="rear drive from motors.yaml drive_options (empty = default_drive in motors.yaml)"),
        DeclareLaunchArgument("drive_input", default_value="speed", description="speed (PID) | torque (constant motor_torque)"),
        DeclareLaunchArgument("motor_torque", default_value="0", description="drive_input:=torque: motor torque [N m]"),
        DeclareLaunchArgument("final_drive", default_value="", description="differential final drive (empty = motors.yaml)"),
        DeclareLaunchArgument("world", default_value=os.path.join(bringup, "worlds", "greenhouse.world"),
                              description="default: the tomato greenhouse (tools/make_greenhouse.py); also flat_30m.world, ramp_5deg.world"),
        DeclareLaunchArgument("tank_fill", default_value="0", description="fill level 0..1 of all 4 pesticide tanks"),
        DeclareLaunchArgument("enable_camera", default_value="false", description="depth camera (needs a display/GPU)"),
        DeclareLaunchArgument("use_ekf", default_value="false", description="true = robot_localization owns odom->base_footprint (odometry TF off)"),
        DeclareLaunchArgument("spawn_z", default_value="0.02", description="drop height of base_footprint [m]"),
        DeclareLaunchArgument("spawn_x", default_value="0", description="start position along the rows [m]"),
        DeclareLaunchArgument("spawn_y", default_value="0", description="start aisle: greenhouse aisles are at y = 1.6, 0, -1.6, -3.2 m"),
        DeclareLaunchArgument("gui", default_value="false", description="true = start the Gazebo client window"),
        DeclareLaunchArgument("arm_ff", default_value="", description="test only: arm velocity feed-forward 'joint=value,...' (ff_velocity_scale)"),
        DeclareLaunchArgument("rviz", default_value="false", description="true = start RViz with the robot display"),
        AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.dirname(desc)),  # resolves package://...meshes
        AppendEnvironmentVariable("GAZEBO_MODEL_PATH", os.path.join(bringup, "models")),  # model://greenhouse
        AppendEnvironmentVariable("GAZEBO_PLUGIN_PATH", os.path.join(get_package_prefix("greenhouse_robot_gazebo"), "lib")),  # leaf cut plugin
        DeclareLaunchArgument("allow_running_gazebo", default_value="false",
                              description="true = start even if a gzserver is already running (not recommended)"),
        RegisterEventHandler(OnProcessExit(on_exit=shutdown_on_failure)),
        OpaqueFunction(function=launch_setup),
    ])
