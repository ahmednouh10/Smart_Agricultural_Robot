"""Drive the mobile base yourself in MuJoCo, on greenhouse soil with the Gazebo 5 deg ramp, with live plots.

  ros2 launch greenhouse_robot_mujoco teleop_sim.launch.py tank:=empty      # or tank:=full
  ros2 run teleop_twist_keyboard teleop_twist_keyboard                     # second terminal: drive (publishes /cmd_vel)

What runs:
- the MJCF is generated from the URDF at launch (scripts/generate_mjcf.py, Track A, --world greenhouse, CAD visuals):
  soil ground and ramps with the same tyre-soil parameters as Gazebo (mu, rolling resistance C_rr, from
  config/mujoco_model.yaml or the launch arguments); tanks empty (0) or full (1);
- mujoco_ros2_control (MuJoCo window, or headless:=true) with the SAME base controllers as Gazebo:
  ackermann_steering_controller chained into DifferentialEffortController (SG775 motor line, open differential);
- steering:=linkage (default): the CAD closed-loop steering linkage (lead-screw nut, coupler, bell-crank, tie rods;
  config/steering_linkage.yaml) driven by ONE stepper on the nut (steering_mode nut, config/steering_controller.yaml);
  the kingpins are passive. steering:=kingpin = the URDF/Gazebo model (two actuated kingpins);
- force/torque sensors on the rear wheels (as Gazebo's joint FT sensors) and ground truth on /ground_truth;
- live_plot.py (greenhouse_robot_bringup), the same live window as the Gazebo base demo.
Sourcing: /opt/ros/humble, ~/mujoco_ws/install, Assem6_urdf/ros2_ws/install. The robot starts at x = 0; the ramp
starts at x = 3 m (5 deg, 8 m, rises 0.70 m), then a 3 m platform and a 5 deg down-ramp back to the ground."""
import json, os, subprocess, yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, TimerAction, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

REAR = ["rear_right_wheel_joint", "rear_left_wheel_joint"]
STEER = ["front_right_steering_joint", "front_left_steering_joint"]
PASSIVE = ["front_right_wheel_joint", "front_left_wheel_joint"]


def ros2_control_block(mjcf, headless, nut_joint=None, no_world_cameras=False):
    cmd = REAR + ([nut_joint] if nut_joint else STEER)            # linkage: ONE commanded steering joint (the nut)
    state_only = (STEER if nut_joint else []) + PASSIVE
    def joint(n, commanded):
        c = '      <command_interface name="effort"/>\n' if commanded else ""
        return (f'    <joint name="{n}">\n{c}      <state_interface name="position"/>\n'
                f'      <state_interface name="velocity"/>\n      <state_interface name="effort"/>\n    </joint>\n')
    def fts(jn):
        s = "".join(f'      <state_interface name="{a}.{x}"/>\n' for a in ("force", "torque") for x in "xyz")
        return (f'    <sensor name="{jn}_ft">\n      <param name="mujoco_type">fts</param>\n'
                f'      <param name="mujoco_sensor_name">{jn}_ft</param>\n{s}    </sensor>\n')
    return ('  <ros2_control name="MujocoSystem" type="system">\n    <hardware>\n'
            '      <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>\n'
            f'      <param name="mujoco_model">{mjcf}</param>\n      <param name="headless">{headless}</param>\n'
            '      <param name="initial_keyframe">home</param>\n'
            '      <param name="odom_free_joint_name">base_free</param>\n      <param name="odom_topic">/ground_truth</param>\n'
            # tomato_aisle: its MJCF cameras are for offline rendering (tools/tomato_aisle/replay.py); do not let
            # mujoco_ros2_control auto-publish them (16 cameras at 5 Hz)
            + ('      <param name="auto_register_cameras">false</param>\n' if no_world_cameras else '')
            + '    </hardware>\n' + "".join(joint(n, True) for n in cmd) + "".join(joint(n, False) for n in state_only)
            + "".join(fts(j) for j in REAR) + '  </ros2_control>\n')


def controllers_yaml(path, linkage=None):
    """Base part of controllers_effort.yaml + the motors.yaml drive data (as sim.launch.py motor_setup) + 2 FT broadcasters."""
    b = os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "config")
    cfg = yaml.safe_load(open(os.path.join(b, "controllers_effort.yaml")))
    mot = yaml.safe_load(open(os.path.join(b, "motors.yaml")))
    drive, steer = mot["drive_options"][mot["default_drive"]], mot["steering"]
    p = cfg["differential_effort_controller"]["ros__parameters"]
    p["drive_motor"] = {"stall_torque": float(drive["torque"]), "no_load_speed": float(drive["max_speed"]),
                        "ratio": float(drive["ratio"]), "efficiency": float(drive["efficiency"])}
    p["drive_input"], p["motor_torque"] = "speed", 0.0
    p["steer_motor"] = {"holding_torque": float(steer["torque"]), "max_speed": float(steer["max_speed"]),
                        "ratio": float(steer["ratio"]), "efficiency": float(steer["efficiency"])}
    if linkage is not None:                              # ONE stepper on the nut of the CAD linkage
        sc = yaml.safe_load(open(os.path.join(get_package_share_directory("greenhouse_robot_mujoco"), "config", "steering_controller.yaml")))
        p["steering_mode"] = "nut"
        p["nut"] = {"joint": linkage["nut_joint"], "table_angle": linkage["table_angle"],
                    "table_position": linkage["table_position"], "screw_lead": float(steer["screw_lead"]),
                    "belt_ratio": float(steer["belt_ratio"]), "max_speed_fraction": float(sc["max_speed_fraction"]),
                    "max_accel": float(sc["accel_torque_fraction"]) * linkage["nut_force_max"] / linkage["nut_armature"]}
        p["nut_pid"] = {k: float(v) for k, v in sc["nut_pid"].items()}
    cm = cfg["controller_manager"]["ros__parameters"]
    out = {"controller_manager": {"ros__parameters": {
        "update_rate": cm["update_rate"], **{k: cm[k] for k in ("joint_state_broadcaster", "differential_effort_controller",
                                                              "ackermann_steering_controller")}}},
        "differential_effort_controller": cfg["differential_effort_controller"],
        "ackermann_steering_controller": cfg["ackermann_steering_controller"]}
    for jn in REAR:
        name = jn.replace("_wheel_joint", "_ft_broadcaster")
        out["controller_manager"]["ros__parameters"][name] = {"type": "force_torque_sensor_broadcaster/ForceTorqueSensorBroadcaster"}
        out[name] = {"ros__parameters": {"sensor_name": f"{jn}_ft", "frame_id": jn.replace("_joint", "_link")}}
    yaml.safe_dump(out, open(path, "w"), sort_keys=False)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    fill = {"empty": "0", "full": "1"}[arg("tank")]
    out = os.path.join(os.path.expanduser(os.environ.get("ROS_HOME", "~/.ros")), "greenhouse_mujoco"); os.makedirs(out, exist_ok=True)
    mjcf = os.path.join(out, f"robot_{arg('tank')}.xml")
    gen = os.path.join(get_package_share_directory("greenhouse_robot_mujoco"), "scripts", "generate_mjcf.py")
    cmd = ["python3", gen, "--track", "A", "--world", arg("world"), "--tank-fill", fill, "--steering", arg("steering"), "--out", mjcf]
    if arg("visual") == "true": cmd.append("--visual")
    if arg("mu"): cmd += ["--mu", arg("mu")]
    if arg("crr"): cmd += ["--crr", arg("crr")]
    subprocess.run(cmd, check=True, capture_output=True, text=True)
    linkage = json.load(open(os.path.splitext(mjcf)[0] + ".linkage.json")) if arg("steering") == "linkage" else None
    desc = open(os.path.splitext(mjcf)[0] + ".urdf").read().replace(
        "</robot>", ros2_control_block(mjcf, arg("headless"), linkage["nut_joint"] if linkage else None, arg("world") == "tomato_aisle") + "</robot>")
    ctrl = os.path.join(out, f"controllers_{arg('tank')}.yaml"); controllers_yaml(ctrl, linkage)
    remaps = [("~/robot_description", "/robot_description"),
              ("/ackermann_steering_controller/reference_unstamped", "/cmd_vel"),
              ("/ackermann_steering_controller/odometry", "/odom"), ("/ackermann_steering_controller/tf_odometry", "/tf")]
    remaps += [(f"/{j.replace('_wheel_joint', '_ft_broadcaster')}/wrench", f"/ft/{j}") for j in REAR]
    spawn = ["joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller",
             "rear_right_ft_broadcaster", "rear_left_ft_broadcaster"]
    return [
        LogInfo(msg=f"MuJoCo model: {mjcf} (tank {arg('tank')}, fill {fill}). Drive with: "
                    "ros2 run teleop_twist_keyboard teleop_twist_keyboard"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both", emulate_tty=True,
             parameters=[{"use_sim_time": True}, ctrl], remappings=remaps, on_exit=Shutdown()),
        Node(package="controller_manager", executable="spawner", output="both",
             arguments=spawn + ["--controller-manager-timeout", "60"]),
        TimerAction(period=6.0, condition=IfCondition(arg("plot")), actions=[
            Node(package="greenhouse_robot_bringup", executable="live_plot.py", output="screen",
                 arguments=["", "", arg("layout")], parameters=[{"use_sim_time": True}])]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("tank", default_value="empty", choices=["empty", "full"], description="pesticide tanks empty or full"),
        DeclareLaunchArgument("headless", default_value="false", description="true = no MuJoCo window"),
        DeclareLaunchArgument("plot", default_value="true", description="true = live plot window (live_plot.py)"),
        DeclareLaunchArgument("layout", default_value="base", choices=["base", "paper"], description="live plot layout"),
        DeclareLaunchArgument("steering", default_value="linkage", choices=["linkage", "kingpin"],
                              description="linkage = CAD closed-loop linkage, one stepper on the nut; kingpin = URDF model"),
        DeclareLaunchArgument("world", default_value="greenhouse", choices=["greenhouse", "flat", "tomato_aisle"],
                              description="greenhouse = soil + ramps; tomato_aisle = aisle with plants and cuttable leaves"),
        DeclareLaunchArgument("visual", default_value="true", description="true = CAD meshes in the MuJoCo window"),
        DeclareLaunchArgument("mu", default_value="", description="tyre-soil friction (empty = config/mujoco_model.yaml)"),
        DeclareLaunchArgument("crr", default_value="", description="rolling-resistance coefficient (empty = config/mujoco_model.yaml)"),
        OpaqueFunction(function=setup),
    ])
