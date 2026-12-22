"""The leaf-trimming mission on the REAL robot: real.launch.py (ESP32, controllers, D405) + MoveIt + Servo + arm commander + aligner + base executive + camera
perception + BT executor. The same tree and the same numbers as the simulated camera mission (greenhouse_a5_bringup/mission_parts.py).

  ros2 launch greenhouse_a5_bringup real_mission.launch.py                                   # robot on /dev/esp32, D405 connected
  ros2 launch greenhouse_a5_bringup real_mission.launch.py transport:=fake camera:=false     # desk test: firmware core in this computer, no robot

NOT YET RUN ON HARDWARE. Before the first run: hand-eye calibration in the URDF (camera pose), battery limit from its datasheet (bt_executor.yaml), a working
homing routine and E-stop on the ESP32. Nothing moves by itself: the operator parks the robot at the first stop with /cmd_vel_teleop and answers the prompts of
/bt/status with "ack" on /bt/operator_command (std_msgs/String): START ROW (the arm is homed now, keep clear), CLEAR TO DRIVE; after a stop "reset".
The simulation's stand-ins and its switches that turn guards off do not exist here."""
import datetime
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from greenhouse_a5_bringup import mission_parts as M


def launch_setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    run_dir = os.path.expanduser(lc("run_dir") or os.path.join("~/.ros/real_runs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
    os.makedirs(run_dir, exist_ok=True)
    include = lambda pkg, name, **args: IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share(pkg), "launch", name)), launch_arguments=list(args.items()))
    cfg = M.moveit_config(M.PIPELINES)
    rd, ekf = cfg.robot_description, lc("use_ekf")
    urdf = os.path.join(run_dir, "robot.urdf")
    open(urdf, "w").write(rd["robot_description"])

    acts = [LogInfo(msg="[real_mission] run_dir %s  transport %s  port %s" % (run_dir, lc("transport"), lc("port")))]
    acts.append(include("greenhouse_robot_bringup", "real.launch.py", transport=lc("transport"), port=lc("port"), camera=lc("camera"), use_ekf=ekf))
    acts.append(include("greenhouse_base_executive", "base_executive.launch.py", use_sim_time="false", use_ekf=ekf))      # twist_mux, row_drive, safety_supervisor
    acts.append(include("greenhouse_robot_moveit_config", "move_group.launch.py", use_sim_time="false", octomap="false", pipelines=",".join(M.PIPELINES)))
    sp, aligner = M.servo_params(os.path.join(share("greenhouse_robot_moveit_config"), "config", "servo_arm.yaml"))
    acts.append(Node(package="moveit_servo", executable="servo_node_main", name="servo_node", output="screen",
                     parameters=[sp, rd, cfg.robot_description_semantic, cfg.robot_description_kinematics], remappings=M.SERVO_SCENE_REMAP))
    acts.append(Node(package="greenhouse_a5_bringup", executable="servo_init", output="screen", parameters=[{"answer_s": 60.0}], prefix=M.NICE))
    acts.append(Node(package="greenhouse_arm_commander", executable="move_arm_server", output="screen", parameters=[rd, {"ik_min_sin_phi": 0.05}], prefix=M.NICE))
    aligner.update(mode="oneshot", timeout_s=float(lc("camera_align_timeout")), first_sight_s=float(lc("camera_first_sight_s")),
                   accept_unseen=False)            # cutting without seeing the stalk was allowed for the simulation only (student 2026-12-19)
    acts.append(Node(package="greenhouse_arm_commander", executable="standoff_aligner", output="screen", parameters=[aligner], prefix=M.NICE))
    gateway = ["nice", "-n", "10", os.path.expanduser(lc("camera_python")), "-m", "greenhouse_a5_bringup.cam_perception_gateway", "--ros-args", "-p", "urdf_file:=" + urdf,
               "-p", "model_path:=" + os.path.expanduser(lc("model_path")), "-p", "device:='%s'" % lc("camera_device"), "-p", "debug_dir:=" + run_dir,
               "-p", M.plants_cam_config(lc("cut_start")), "-p", "stem_obstacles:=" + lc("stem_obstacles")]
    if ekf == "true":
        gateway += ["-r", "/odom:=/odometry/filtered"]
    acts.append(ExecuteProcess(cmd=gateway, output="screen", name="cam_perception_gateway", additional_env=M.perception_env()))
    if lc("logger") == "true":
        acts.append(Node(package="greenhouse_a5_bringup", executable="a5_event_logger", output="screen", prefix=M.NICE,
                         parameters=[{"run_dir": run_dir, "run_name": os.path.basename(run_dir), "meta": "robot=real transport=%s perception=camera cut_start=%s" % (lc("transport"), lc("cut_start"))}]))
    # the BT starts when everything answers; an arm without a position (power-up) is no reason to wait: the BT homes it after the operator's ack
    bt = M.bt_params(camera=True)
    bt.update(groot_port=int(lc("groot_port")), event_log_dir=run_dir, shear_empty_close_s=0.0, sim_safety_bypass=False,
              tree_file=M.mission_tree(run_dir, lc("camera_align_timeout"), True, lc("camera_angles"), lc("camera_align_tol_mm"), lc("camera_align_frames")))
    if lc("n_stations"):
        bt["n_stations"] = int(lc("n_stations"))
    if lc("station_spacing"):
        bt["station_spacing"] = float(lc("station_spacing"))
    executor = Node(package="greenhouse_bt", executable="bt_executor", output="screen", parameters=[os.path.join(share("greenhouse_bt"), "config", "bt_executor.yaml"), bt])
    gate = Node(package="greenhouse_a5_bringup", executable="ready_gate", output="screen", prefix=M.NICE, parameters=[{"accept_not_homed": True, "reset_arm_controller": False}])
    acts.append(gate)
    acts.append(RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=lambda ev, ctx: (
        [LogInfo(msg="[real_mission] ready: starting bt_executor"), executor] if ev.returncode == 0 else
        [LogInfo(msg="[real_mission] NOT READY (rc %s): bt_executor not started, see the line of ready_gate above" % ev.returncode)]))))
    return acts


def generate_launch_description():
    args = [("transport", "serial", "serial = the ESP32 on `port`; fake = the firmware core in this computer, no robot"),
            ("port", "/dev/esp32", "serial port of the ESP32"),
            ("camera", "true", "start the D405 driver (false: something else publishes /camera/...)"),
            ("use_ekf", "false", "true = position from wheels + gyro (/odometry/filtered) for driving and for the camera"),
            ("camera_python", "~/venvs/yolo/bin/python", "interpreter with rclpy + ultralytics"),
            ("camera_device", "0", "device of best.pt: 0 = first NVIDIA GPU | cpu"),
            ("model_path", "~/Assem6_urdf/models/best.pt", "YOLO model"),
            ("cut_start", "scan", "where the stalk tracer starts: scan (graded, default) | piece (option D of 2026-12-20)"),
            ("stem_obstacles", "false", "true = the main stems the camera measured are obstacles for the arm links and the lift"),
            ("camera_angles", "6", "viewing angles tried per leaf and attempt before it is skipped"),
            ("camera_align_tol_mm", "2.0", "the arm must stand this close to the cut point"),
            ("camera_align_frames", "2", "samples inside that tolerance"),
            ("camera_align_timeout", "15.0", "hang guard of the alignment, s"),
            ("camera_first_sight_s", "5.0", "no picture of the stalk within this time after the arm has stopped = hidden here, next angle"),
            ("n_stations", "", "stops in the row (empty = bt_executor.yaml)"),
            ("station_spacing", "", "m between the stops (empty = bt_executor.yaml)"),
            ("groot_port", "1667", "Groot2 monitor port (127.0.0.1)"),
            ("logger", "true", "record events.jsonl in run_dir"),
            ("run_dir", "", "output folder (default ~/.ros/real_runs/<timestamp>)")]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in args] + [OpaqueFunction(function=launch_setup)])
