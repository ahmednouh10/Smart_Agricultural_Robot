"""Integrated mission simulation in MuJoCo: base + arm + shear in ONE mujoco_ros2_control process (Track A).

  ros2 launch greenhouse_robot_mujoco mission_sim.launch.py                       # MuJoCo window, flat ground
  LEAF_CUT_RECORD=<prefix> ros2 launch greenhouse_robot_mujoco mission_sim.launch.py world:=tomato_aisle headless:=true

Built from teleop_sim.launch.py (base) and arm_sim.launch.py (arm) by importing their generator functions; those two
launches are NOT changed. What runs:
- MJCF generated from the URDF (scripts/generate_mjcf.py --track A --arm effort --shear effort --steering linkage):
  `motor` actuators on the 2 rear wheels, the steering-linkage nut (ONE stepper), the 4 arm joints and the right blade
  (left blade = mimic equality); nothing is added to the robot;
- world:=tomato_aisle (aisle-builder's generator option): the tomato aisle (beds, plants, leaves welded to the plants,
  `greenhouse.leaf_cut` engine plugin) in the same MJCF; its manifest is the sidecar <model>.aisle.json. The plugin
  records the run (time, qpos, eq_active at 100 Hz) when the environment variable LEAF_CUT_RECORD=<prefix> is set;
- leaf states: FreeJointStatePublisherPlugin (mujoco_ros2_control_plugins) publishes the target leaf bodies of the
  manifest on /leaf_states (world frame, 50 Hz) -- measurement only;
- controllers, all from greenhouse_robot_bringup/config/controllers_effort.yaml with APPROVED gains, unchanged:
  joint_state_broadcaster; ackermann_steering_controller chained into differential_effort_controller (steering_mode
  nut, config/steering_controller.yaml, as teleop_sim); arm_controller (JTC, effort; state_rate = measurement only);
  blade_controller (effort GripperActionController);
- /cmd_vel -> ackermann_steering_controller, /odom, ground truth of the base on /ground_truth;
The rear-wheel FT broadcasters of teleop_sim are measurement-only and are not started here."""
import importlib.util, json, os, subprocess, yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, Shutdown, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = "greenhouse_robot_mujoco"
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
BLADE = "right_blade_joint"


def _load(name):
    path = os.path.join(get_package_share_directory(PKG), "launch", name)
    spec = importlib.util.spec_from_file_location(name.replace(".", "_"), path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod); return mod


def _joint(n, commanded):
    c = '      <command_interface name="effort"/>\n' if commanded else ""
    return (f'    <joint name="{n}">\n{c}      <state_interface name="position"/>\n'
            f'      <state_interface name="velocity"/>\n      <state_interface name="effort"/>\n    </joint>\n')


def ros2_control_block(tele, mjcf, headless, nut_joint, keyframe="home", cameras=True):
    cmd = tele.REAR + [nut_joint] + ARM + [BLADE]
    state_only = tele.STEER + tele.PASSIVE
    return ('  <ros2_control name="MujocoSystem" type="system">\n    <hardware>\n'
            '      <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>\n'
            f'      <param name="mujoco_model">{mjcf}</param>\n      <param name="headless">{headless}</param>\n'
            f'      <param name="initial_keyframe">{keyframe}</param>\n'
            + ('' if cameras else '      <param name="auto_register_cameras">false</param>\n')
            + '      <param name="odom_free_joint_name">base_free</param>\n      <param name="odom_topic">/ground_truth</param>\n'
            '    </hardware>\n' + "".join(_joint(n, True) for n in cmd) + "".join(_joint(n, False) for n in state_only)
            + '  </ros2_control>\n')


def controllers_yaml(tele, arm_mod, path, linkage, state_rate, leaf_bodies, soft=False):
    """Base part exactly as teleop_sim (minus the FT broadcasters) + arm_controller exactly as arm_sim + blade_controller."""
    tmp_b, tmp_a = path + ".base.yaml", path + ".arm.yaml"
    tele.controllers_yaml(tmp_b, linkage); arm_mod.controllers_yaml(tmp_a, state_rate)
    b, a = yaml.safe_load(open(tmp_b)), yaml.safe_load(open(tmp_a))
    cfg = yaml.safe_load(open(os.path.join(get_package_share_directory("greenhouse_robot_bringup"), "config", "controllers_effort.yaml")))
    cm = b["controller_manager"]["ros__parameters"]
    for k in [k for k in cm if k.endswith("_ft_broadcaster")]:
        cm.pop(k); b.pop(k, None)
    cm["arm_controller"] = a["controller_manager"]["ros__parameters"]["arm_controller"]
    cm["blade_controller"] = cfg["controller_manager"]["ros__parameters"]["blade_controller"]
    b["arm_controller"] = a["arm_controller"]; b["blade_controller"] = cfg["blade_controller"]
    if leaf_bodies:                                        # measurement-only plugin of mujoco_ros2_control's own node
        b["mujoco_ros2_control_node"] = {"ros__parameters": {"mujoco_plugins": {"leaf_states": {
            "type": "mujoco_ros2_control_plugins/FreeJointStatePublisherPlugin", "frame_id": "",
            "body_names": list(leaf_bodies), "topic": "/leaf_states", "publish_rate": 50.0}}}}
        if soft:                                           # realistic scene: bending of the touchable leaves, for the simulated camera
            b["mujoco_ros2_control_node"]["ros__parameters"]["mujoco_plugins"]["soft_joints"] = {
                "type": "greenhouse_mujoco_plugins/SoftJointPublisher", "prefixes": ["soft_", "leaf_", "petiole_"], "topic": "/soft_joint_states", "publish_rate": 10.0}
    yaml.safe_dump(b, open(path, "w"), sort_keys=False)
    os.remove(tmp_b); os.remove(tmp_a)


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    tele, arm_mod = _load("teleop_sim.launch.py"), _load("arm_sim.launch.py")
    out = os.path.expanduser(arg("out_dir")); os.makedirs(out, exist_ok=True)
    robot = os.path.join(out, "robot_mission.xml")
    gen = os.path.join(get_package_share_directory(PKG), "scripts", "generate_mjcf.py")
    cmd = ["python3", gen, "--track", "A", "--arm", "effort", "--shear", "effort", "--steering", "linkage",
           "--world", arg("world"), "--tank-fill", arg("tank_fill"), "--out", robot,
           "--scene", arg("scene"), "--scene-seed", arg("scene_seed")]
    if arg("visual") == "true": cmd.append("--visual")
    if arg("scene") == "real": cmd.append("--tyre-grip")       # RULES a5_camera_real amendment 24
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0: raise RuntimeError(f"generate_mjcf.py failed:\n{r.stdout}\n{r.stderr}")
    linkage = json.load(open(os.path.splitext(robot)[0] + ".linkage.json"))
    mjcf = robot; leaf_bodies = []; soft = False
    side = os.path.splitext(robot)[0] + ".aisle.json"
    if arg("world") == "tomato_aisle":
        man = json.load(open(side))
        leaf_bodies = [t["leaf_body"] for a in man["areas"] for s in ("left", "right") for t in a["sides"][s]]; soft = "soft_leaves" in man
    desc = open(os.path.splitext(robot)[0] + ".urdf").read().replace(
        "</robot>", ros2_control_block(tele, mjcf, arg("headless"), linkage["nut_joint"], arg("initial_keyframe"),
                                      cameras=arg("world") != "tomato_aisle") + "</robot>")   # aisle cameras: offline only
    ctrl = os.path.join(out, "controllers_mission.yaml")
    controllers_yaml(tele, arm_mod, ctrl, linkage, arg("state_rate"), leaf_bodies, soft)
    remaps = [("~/robot_description", "/robot_description"),
              ("/ackermann_steering_controller/reference_unstamped", "/cmd_vel"),
              ("/ackermann_steering_controller/odometry", "/odom"), ("/ackermann_steering_controller/tf_odometry", "/tf")]
    spawn = ["joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller",
             "arm_controller", "blade_controller"]
    return [
        LogInfo(msg=f"MuJoCo mission model: {mjcf}; controllers: {ctrl}"),
        Node(package="robot_state_publisher", executable="robot_state_publisher", output="both",
             parameters=[{"robot_description": desc, "use_sim_time": True}]),
        Node(package="mujoco_ros2_control", executable="ros2_control_node", output="both", emulate_tty=True,
             parameters=[{"use_sim_time": True}, ctrl], remappings=remaps, on_exit=Shutdown()),
        Node(package="controller_manager", executable="spawner", output="both",
             arguments=spawn + ["--controller-manager-timeout", "60"]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="false", description="true = no MuJoCo window"),
        DeclareLaunchArgument("tank_fill", default_value="0", description="pesticide tank fill 0..1"),
        DeclareLaunchArgument("visual", default_value="true", description="true = CAD meshes (rendering only)"),
        DeclareLaunchArgument("initial_keyframe", default_value="home", choices=["home", "stow", "ready"],
                              description="start pose of the arm (MJCF keyframes from the SRDF states)"),
        DeclareLaunchArgument("world", default_value="flat", choices=["flat", "tomato_aisle"], description="world"),
        DeclareLaunchArgument("scene", default_value="real", choices=["clean", "real"],
                              description="tomato_aisle: real (default since 2026-12-17) = field-like plants, soft leaves, imperfect D405 (config/tomato_aisle_real.yaml); clean = the original scene"),
        DeclareLaunchArgument("scene_seed", default_value="1", description="scene:=real: another number = another greenhouse"),
        DeclareLaunchArgument("state_rate", default_value="100", description="arm_controller state publish rate [Hz] (measurement)"),
        DeclareLaunchArgument("out_dir", default_value="~/.ros/greenhouse_mujoco_mission", description="generated model + controller files"),
        OpaqueFunction(function=setup),
    ])
