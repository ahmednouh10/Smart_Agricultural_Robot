"""The deployable stack in MuJoCo (roadmap step 3): the REAL Pi side (real.launch.py, unchanged: GreenhouseRobotSystem, JTC with
position + velocity, ackermann controller, blade controller) connected with transport:=serial to the two simulated ESP32s
(mujoco_esp32_sim: the same firmware core + honest stepper / servo / DC-drive models + MuJoCo behind two pseudo-terminals).

  ros2 launch greenhouse_esp32_sim deployable_sim.launch.py [world:=flat|greenhouse|tomato_aisle] [tank_fill:=0|1] [keyframe:=home]
        [log:=<run.bin>] [sets:="stepper.pullout_zero_speed=41.9;..."]   (sets: sim_plant overrides, ';'-separated dotted paths)
        [monitor:=true]   (opens the live data-flow window, flow_monitor; needs DISPLAY; default false)
Campaign runs use ONE fixed domain: export ROS_DOMAIN_ID=80 before launching (the same value the standalone monitor needs):
  ROS_DOMAIN_ID=80 ros2 run greenhouse_esp32_sim flow_monitor

Everything runs in WALL-CLOCK time (as on the robot): do not set use_sim_time. Run headless, one simulation at a time, under nice.
STEP3_DESIGN.md section 2. The effort-PID launches (arm_sim, teleop_sim, mission_sim) are not touched."""
import json, os, subprocess
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, LogInfo, Shutdown, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def setup(context):
    arg = lambda n: LaunchConfiguration(n).perform(context)
    out = os.path.expanduser(arg("out_dir")); os.makedirs(out, exist_ok=True)
    mjcf = os.path.join(out, "robot_deployable.xml"); link = os.path.join(out, "gh_sim_esp32")
    gen = os.path.join(share("greenhouse_robot_mujoco"), "scripts", "generate_mjcf.py")
    cmd = ["python3", gen, "--track", "A", "--world", arg("world"), "--tank-fill", arg("tank_fill"), "--steering", "linkage",
           "--actuation", "firmware", "--out", mjcf]
    if arg("visual") == "true": cmd.append("--visual")
    r = subprocess.run(cmd, capture_output=True, text=True)
    if r.returncode != 0: raise RuntimeError(f"generate_mjcf.py failed:\n{r.stdout}\n{r.stderr}")
    leaf = ""
    side = os.path.splitext(mjcf)[0] + ".aisle.json"
    if arg("world") == "tomato_aisle" and os.path.exists(side):
        man = json.load(open(side))
        leaf = ",".join(t["leaf_body"] for a in man["areas"] for s in ("left", "right") for t in a["sides"][s])
    motors = os.path.join(share("greenhouse_robot_bringup"), "config", "motors.yaml")
    exe = os.path.join(share("greenhouse_esp32_sim"), "..", "..", "lib", "greenhouse_esp32_sim", "mujoco_esp32_sim")
    sim = ["nice", "-n", "10", os.path.normpath(exe), "--model", mjcf, "--motors", motors, "--link", link, "--keyframe", arg("keyframe"),
           "--rtf-log", os.path.join(out, "rtf.csv")]
    if arg("log"): sim += ["--log", os.path.expanduser(arg("log"))]
    if leaf: sim += ["--leaf-bodies", leaf]
    for s in [x for x in arg("sets").split(";") if x]: sim += ["--set", s if s.startswith("sim_plant.") else "sim_plant." + s]
    from launch.actions import ExecuteProcess
    extra = []
    dom = os.environ.get("ROS_DOMAIN_ID", "0 (unset)")
    if arg("monitor") == "true":
        if not os.environ.get("DISPLAY"):
            extra.append(LogInfo(msg="monitor:=true but DISPLAY is not set: no window"))
        else:   # system python (matplotlib TkAgg, CPU only), niced like the simulation; closing the window does not stop the run
            mon = os.path.normpath(os.path.join(share("greenhouse_esp32_sim"), "..", "..", "lib", "greenhouse_esp32_sim", "flow_monitor"))
            extra.append(TimerAction(period=3.0, actions=[ExecuteProcess(cmd=["nice", "-n", "10", "/usr/bin/python3", mon], output="screen")]))
    return [
        LogInfo(msg=f"ROS_DOMAIN_ID={dom} (campaign runs use 80)"),
        LogInfo(msg=f"simulated ESP32s: {mjcf} on {link}_arm and {link}_base"),
        *extra,
        ExecuteProcess(cmd=sim, output="screen", on_exit=Shutdown()),
        TimerAction(period=2.0, actions=[IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share("greenhouse_robot_bringup"), "launch", "real.launch.py")),
            launch_arguments={"transport": "serial", "port": link + "_robot", "camera": "false", "use_ekf": arg("use_ekf")}.items())]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("world", default_value="flat", choices=["flat", "greenhouse", "tomato_aisle"]),
        DeclareLaunchArgument("tank_fill", default_value="0", description="pesticide tank fill 0..1"),
        DeclareLaunchArgument("keyframe", default_value="home", choices=["home", "stow", "ready"]),
        DeclareLaunchArgument("visual", default_value="false"),
        DeclareLaunchArgument("log", default_value="", description="binary truth log of the run (1 kHz); a .json describes its columns"),
        DeclareLaunchArgument("sets", default_value="", description="sim_plant overrides, e.g. stepper.pullout_zero_speed=41.9;axes.shoulder_joint.backlash=0.0026"),
        DeclareLaunchArgument("monitor", default_value="false", choices=["true", "false"], description="open the live data-flow window (flow_monitor)"),
        DeclareLaunchArgument("use_ekf", default_value="false", choices=["true", "false"], description="position estimate from wheel speed + gyro (robot_localization)"),
        DeclareLaunchArgument("out_dir", default_value="~/.ros/greenhouse_esp32_sim"),
        OpaqueFunction(function=setup),
    ])
