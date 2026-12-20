"""A5 Phase 3 simulation: Track A MuJoCo (viewer ON by default) + MoveIt + Servo + arm commander + aligner + base executive + BT executor.

  ros2 launch greenhouse_a5_bringup a5_sim.launch.py                       # viewer on the NVIDIA GPU, Groot2 monitor on 127.0.0.1:1667
  ros2 launch greenhouse_a5_bringup a5_sim.launch.py operator:=auto        # simulated operator: drives to area 1 and acks
  ros2 launch greenhouse_a5_bringup a5_sim.launch.py aligner_mode:=servo   # Servo alignment (ground truth + noise target)
  The live BT window (tools/a5_sim/bt_live_view.py) opens with the MuJoCo viewer; bt_view:=false turns it off, headless:=true has none.

STAND-INS (RULES A5-P3, never perception or hardware evidence): sim_hw_status (/safety/status, homing ack) and gt_perception_gateway
(perception services from the aisle manifest + /leaf_states, petiole target = ground truth + N(0, sigma)).
Overrides of Phase 2 defaults (handoff I_HANDOFF.md section 3): cut_pitch_rad +1.0472 (nose down, M2), z_start 0.065 / z_max 0.415 (M3),
RefineTargetAtStandoff timeout 3 s (student decision, M4), ik_min_sin_phi 0.05 and planning pipelines (M5), Servo params without the
aligner block (M7). Existing launch/config files are NOT changed. Rendering: NVIDIA PRIME offload (never the AMD iGPU)."""
import datetime
import importlib.util
import json
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, OpaqueFunction, RegisterEventHandler,
                            SetEnvironmentVariable, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

SERVO_SERVICES = ["start_servo", "stop_servo", "pause_servo", "unpause_servo"]
# Servo keeps its own planning scene and offers it under the same service name as move_group. A client then gets either of the two answers (28 of 30 from Servo):
# in mission real_c16 the BT read the contact list of Servo, wrote it to move_group and so deleted the rule that the gripper may work beside a main stem.
SERVO_SCENE_REMAP = [("get_planning_scene", "/servo_node/get_planning_scene")]
GL_ENV = {"nvidia": {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"},
          "software": {"LIBGL_ALWAYS_SOFTWARE": "1"}}
# BT executor overrides (the Phase 2 file stays as it is)
BT_OVERRIDES = {"z_start": 0.065, "z_max": 0.415, "cut_pitch_rad": 1.0471976}
# SIM RELAY (live runs p3a_try5/6: 1 kHz /clock and /joint_states cost each rclpy node 20-45 % of a core, the stack heated the laptop
# to 86 C): Python nodes get these topics through greenhouse_sim_relay/topic_throttle. C++ nodes (controllers, MoveIt, Servo, BT)
# keep the full-rate topics. The real robot has no /clock and its joint states come at the link rate.
RELAY = [("/clock", "/clock_py", 250.0), ("/joint_states", "/joint_states_py", 100.0), ("/ground_truth", "/ground_truth_py", 100.0),
         ("/odom", "/odom_py", 100.0)]
PY_REMAPS = [(a, b) for a, b, _ in RELAY]
# live run p3a_try7: ~10 Python processes starting at once on the pinned CPUs starved the MuJoCo physics thread (/clock stalled 10 s).
# Our Python nodes run at lower priority; the simulation, MoveIt and Servo keep the normal priority.
NICE = "nice -n 10"


def _moveit_config(pipelines):
    """moveit_config() of move_group.launch.py, imported by path (same robot description, SRDF and kinematics as move_group)."""
    path = os.path.join(share("greenhouse_robot_moveit_config"), "launch", "move_group.launch.py")
    spec = importlib.util.spec_from_file_location("gh_move_group_launch", path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.moveit_config("mock", "kinematics_analytic_plugin.yaml", pipelines)


def servo_params(servo_yaml_path):
    """servo_arm.yaml without the standoff_aligner block, wrapped for servo_node_main; plus the aligner block separately."""
    raw = yaml.safe_load(open(servo_yaml_path))
    aligner = raw.pop("standoff_aligner", {}) or {}
    return {"moveit_servo": raw}, aligner


def tree_with_timeout(src, dst, timeout_s):
    """Copy the installed tree, changing ONLY the RefineTargetAtStandoff timeout (student decision: 3 s). Exactly one replacement."""
    xml = open(src).read()
    new, n = re.subn(r'(<RefineTargetAtStandoff\b[^>]*?\btimeout_s=")[0-9.]+(")', r"\g<1>%s\g<2>" % timeout_s, xml)
    if n != 1:
        raise RuntimeError("expected exactly one RefineTargetAtStandoff timeout_s in %s, found %d" % (src, n))
    open(dst, "w").write(new)
    return dst


SCAN_BAND_TREE = """
  <!-- camera mode (step 6, design D1 refined 2026-12-14): scan the band before inspecting it; the gateway hands out views until none
       is left (stem-finding views once per side, then views aimed at the stems at this band's height; none if the band is covered) -->
  <BehaviorTree ID="ScanBand">
    <ForceSuccess>
      <Sequence name="ScanBandBody">
        <Script code="scan_k := 0"/>
        <KeepRunningUntilFailure>
          <Sequence name="ScanStep">
            <MoveToScanView side="{side}" z_level="{z_level}" index="{scan_k}"/>
            <ForceSuccess><CaptureScan side="{side}" z_level="{z_level}" index="{scan_k}" timeout_s="60.0"/></ForceSuccess>
            <Script code="scan_k += 1"/>
          </Sequence>
        </KeepRunningUntilFailure>
      </Sequence>
    </ForceSuccess>
  </BehaviorTree>
"""


# camera mode (student 2026-12-19, RULES a5_camera_real amendment 21): go to an angle; stalk and path clear = cut, otherwise the next angle. A move, close-up or alignment
# that fails ends only this angle. The gateway never hands out the same angle twice for a leaf.
NEXT_ANGLE = """<RetryUntilSuccessful num_attempts="%d">
        <Sequence name="OneAngle">
          <MoveToLookPose leaf="{leaf}"/>
          <CloseUpConfirm leaf="{leaf}" cut_plan="{cut_plan}"/>
          <Fallback name="ReachOrBackOff">
            <Sequence name="ReachCutPoint">
              <MoveToPreCut cut_plan="{cut_plan}" tool="tcp"/>
              <RefineTargetAtStandoff cut_plan="{cut_plan}" tol_mm="%.1f" timeout_s="%s" n_frames="%d" max_correction_mm="6.0"/>
            </Sequence>
            <Sequence name="BackOff"><RecoverRetract side="{side}"/><AlwaysFailure/></Sequence>
          </Fallback>
        </Sequence>
      </RetryUntilSuccessful>"""


def next_angle_tree(path, angles, tol_mm, n_frames):
    """Camera mode: the steps from the look pose to the alignment become a loop over viewing angles. Exactly one replacement."""
    xml = open(path).read()
    t = re.search(r'<RefineTargetAtStandoff\b[^>]*?\btimeout_s="([0-9.]+)"', xml).group(1)
    loop = NEXT_ANGLE % (angles, tol_mm, t, n_frames)
    xml, n = re.subn(r'<MoveToLookPose leaf="\{leaf\}"/>(?:(?!<BehaviorTree)(?!<ScopedAllowOctomap).)*?<RefineTargetAtStandoff\b[^>]*/>', lambda _m: loop, xml, count=1, flags=re.S)
    if n != 1 or xml.count("<RefineTargetAtStandoff") != 1:
        raise RuntimeError("next_angle_tree: expected exactly one look-to-alignment block in CutLeaf")
    open(path, "w").write(xml)
    return path


def camera_tree(path):
    """Camera mode: insert ScanBand after SettlePose in ProcessLevel and add its definition. Exactly one insertion each."""
    xml = open(path).read()
    xml, n = re.subn(r'(<SettlePose settle_ms="300"/>\s*\n)(\s*)(<SubTree ID="Vantage")',
                     r'\g<1>\g<2><SubTree ID="ScanBand" side="{side}" z_level="{z_level}"/>\n\g<2>\g<3>', xml)
    if n != 1:
        raise RuntimeError("camera_tree: expected exactly one SettlePose -> Vantage in ProcessLevel, found %d" % n)
    xml, n = re.subn(r"</root>\s*$", SCAN_BAND_TREE + "</root>\n", xml)
    if n != 1:
        raise RuntimeError("camera_tree: no </root>")
    open(path, "w").write(xml)
    return path


def launch_setup(context):
    lc = lambda n: LaunchConfiguration(n).perform(context)
    gl = lc("gl")
    if gl not in GL_ENV:
        raise RuntimeError("gl must be nvidia or software (never the AMD iGPU)")
    perception = lc("perception")
    if perception not in ("gt", "camera"):
        raise RuntimeError("perception must be gt or camera")
    run_dir = os.path.expanduser(lc("run_dir") or os.path.join("~/.ros/a5_runs", datetime.datetime.now().strftime("%Y%m%d_%H%M%S")))
    model_dir = os.path.join(run_dir, "model")
    os.makedirs(model_dir, exist_ok=True)
    manifest = os.path.join(model_dir, "robot_mission.aisle.json")
    pipelines = ["ompl_chomp", "pilz_industrial_motion_planner", "ompl"]
    cfg = _moveit_config(pipelines)
    rd = cfg.robot_description
    sim_time = {"use_sim_time": True}

    acts = [LogInfo(msg="[a5_sim] run_dir %s  gl=%s  aligner=%s  STAND-INS: sim_hw_status, gt_perception_gateway" % (run_dir, gl, lc("aligner_mode")))]
    acts += [SetEnvironmentVariable(k, v) for k, v in GL_ENV[gl].items()]
    acts.append(SetEnvironmentVariable("LEAF_CUT_RECORD", os.path.join(run_dir, "leaf_cut")))

    # 1. Track A simulation (unchanged launch), viewer unless headless
    acts.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share("greenhouse_robot_mujoco"), "launch", "mission_sim.launch.py")),
        launch_arguments={"world": "tomato_aisle", "initial_keyframe": "stow", "headless": lc("headless"), "out_dir": model_dir,
                          "scene": lc("scene"), "scene_seed": lc("scene_seed")}.items()))
    if lc("relay") == "true":
        acts.append(Node(package="greenhouse_sim_relay", executable="topic_throttle", output="screen",
                         parameters=[{"routes": ["%s:%s:%g" % r for r in RELAY]}]))   # wall clock on purpose
    pyr = PY_REMAPS if lc("relay") == "true" else []
    gtd = (lambda raw, relayed: relayed if pyr else raw)        # gt_decimation of the 3 nodes that thin /ground_truth by count
    sim_acts, acts = acts, []      # staggered start (laptop thermal): group 1 = simulation, group 2 = MoveIt + Servo, group 3 = the rest
    # 2. move_group (unchanged launch; octomap switch default OFF)
    acts.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share("greenhouse_robot_moveit_config"), "launch", "move_group.launch.py")),
        launch_arguments={"use_sim_time": "true", "octomap": lc("octomap"), "octomap_gl": gl, "pipelines": ",".join(pipelines)}.items()))
    # 3. Servo (+ logging proxy of its 4 services)
    sp, aligner_block = servo_params(os.path.join(share("greenhouse_robot_moveit_config"), "config", "servo_arm.yaml"))
    proxy = lc("servo_proxy") == "true"
    remaps = [("/servo_node/%s" % s, "/servo_node_real/%s" % s) for s in SERVO_SERVICES] if proxy else []
    remaps = remaps + SERVO_SCENE_REMAP
    acts.append(Node(package="moveit_servo", executable="servo_node_main", name="servo_node", output="screen",
                     parameters=[sp, rd, cfg.robot_description_semantic, cfg.robot_description_kinematics, sim_time], remappings=remaps))
    if proxy:
        acts.append(Node(package="greenhouse_a5_bringup", executable="servo_proxy", output="screen", parameters=[sim_time], remappings=pyr, prefix=NICE))
    acts.append(Node(package="greenhouse_a5_bringup", executable="servo_init", output="screen", parameters=[sim_time], remappings=pyr, prefix=NICE))
    moveit_acts, acts = acts, []
    # 4. arm commander + aligner
    # DIAGNOSTIC (student request 2026-12-06 "bypass every safety guard for now"), SIMULATION ONLY: safety_bypass:=true turns the BT guards
    # (SystemHealthy, fault latch, homing gate) into log-only and switches move_arm_server's Servo-silence gate off. Context runs only.
    bypass = lc("safety_bypass").lower() in ("true", "1", "yes")
    if bypass:
        acts.append(LogInfo(msg="[a5_sim] DIAGNOSTIC SAFETY BYPASS: BT guards log-only, sim operator auto-resets SafeStop (max 5) (safety_bypass:=true) - not a valid Phase 3 run"))
    # The Servo-silence gate stays ON in bypass runs (live p3a_try16: with it off the next goal sampled a still-moving arm 54 ms after
    # the previous trajectory and CHOMP refused the start state, MoveGroup -17). Its refusals no longer stop the run: the latch is bypassed.
    mas = {"ik_min_sin_phi": 0.05}
    acts.append(Node(package="greenhouse_arm_commander", executable="move_arm_server", output="screen",
                     parameters=[rd, mas, sim_time], remappings=pyr, prefix=NICE))
    aligner = dict(aligner_block)
    aligner.update({"mode": lc("aligner_mode"), "timeout_s": float(lc("camera_align_timeout" if perception == "camera" else "align_timeout"))})
    aligner["accept_unseen"] = perception == "camera" and lc("align_unseen").lower() in ("true", "1", "yes")      # RULES a5_camera_real amendment 16 (CANDIDATE)
    # DIAGNOSTIC BYPASS (student request 2026-12-06 "bypass this guarded mission for now"): align_verify:=false skips the post-correction
    # 1.2 mm x 4 verification of the one-shot aligner (the correction move still runs). Runs with it are context only, never Phase 3 results.
    if lc("align_verify").lower() in ("false", "0", "no"):
        aligner["oneshot_verify"] = False
        acts.append(LogInfo(msg="[a5_sim] DIAGNOSTIC BYPASS: standoff alignment verification OFF (align_verify:=false) - not a valid Phase 3 run"))
    acts.append(Node(package="greenhouse_arm_commander", executable="standoff_aligner", output="screen", parameters=[aligner, sim_time],
                     remappings=pyr, prefix=NICE))
    # 5. base executive (twist_mux + row_drive; NOT safety_supervisor: sim_hw_status replaces it in Track A)
    bx = share("greenhouse_base_executive")
    acts.append(Node(package="twist_mux", executable="twist_mux", output="screen",
                     parameters=[os.path.join(bx, "config", "twist_mux.yaml"), sim_time], remappings=[("cmd_vel_out", "/cmd_vel")]))
    acts.append(Node(package="greenhouse_base_executive", executable="row_drive", output="screen",
                     parameters=[os.path.join(bx, "config", "row_drive.yaml"), sim_time], remappings=pyr, prefix=NICE))
    # 6. stand-ins + logger
    acts.append(Node(package="greenhouse_a5_bringup", executable="sim_hw_status", output="screen", parameters=[sim_time], remappings=pyr, prefix=NICE))
    perc_src = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share("greenhouse_a5_bringup"))))),
                            "src", "greenhouse_perception")
    if perception == "gt":
        acts.append(Node(package="greenhouse_a5_bringup", executable="gt_perception_gateway", output="screen",
                         parameters=[rd, {"manifest_path": manifest, "sigma_m": float(lc("sigma_m")), "seed": int(lc("seed")),
                                          "config_file": os.path.join(share("greenhouse_a5_bringup"), "config", "gateway.yaml"),
                                          "gt_decimation": gtd(10, 1)}, sim_time], remappings=pyr, prefix=NICE))
    else:
        # step 6 (RULES a5_camera): the CAMERA perception gateway - best.pt + depth; no manifest, no ground truth (K1). Yolo venv (torch).
        gw_cmd = ["nice", "-n", "10", os.path.expanduser(lc("camera_python")), "-m", "greenhouse_a5_bringup.cam_perception_gateway",
                  "--ros-args", "-p", "use_sim_time:=true", "-p", "urdf_file:=" + os.path.join(model_dir, "robot_mission.urdf"),
                  "-p", "model_path:=" + os.path.expanduser(lc("model_path")), "-p", "debug_dir:=" + run_dir]
        if lc("scene") == "real":                    # RULES a5_camera_real amendment 10: rows at 0.46 m, views close enough for best.pt in clutter
            gw_cmd += ["-p", "cam_config:='" + json.dumps(dict(stem_line_y=0.46, scan_standoff=[0.20, 0.18, 0.24], steep_look=[40.0, 0.20],
                                                                   **(dict(stem_thin=True, piece_start=True, max_out=0.007, max_out_room=0.012, start_gap=0.006, seed_min=3) if lc("cut_start") == "piece" else {}))) + "'"]
        else:                                        # clean scene: straight stalks, its true cut points lie 4-5 cm out (rule of 2026-12-04)
            gw_cmd += ["-p", "cam_config:='" + json.dumps(dict(cut_method="axis", scan_method="tube")) + "'"]
        gw_cmd += ["-p", "stem_obstacles:=" + lc("stem_obstacles")]
        if lc("relay") == "true":
            gw_cmd += ["-r", "/joint_states:=/joint_states_py", "-r", "/clock:=/clock_py", "-r", "/odom:=/odom_py"]
        acts.append(ExecuteProcess(cmd=gw_cmd, output="screen", name="cam_perception_gateway",
                                   additional_env={"PYTHONPATH": perc_src + os.pathsep + os.environ.get("PYTHONPATH", ""),
                                                   "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}))   # small matrices: more threads only cost time
    # 6b. live wrist camera (student request 2026-12-06: camera feed next to the BT view and the MuJoCo viewer). The existing D405 mirror
    # renderer (greenhouse_perception/d405_sim_camera: the run's MJCF, state from joints + ground truth + leaves, NVIDIA EGL) under the
    # yolo venv (rclpy + mujoco 3.17); its own 85 C render pause is off (student 2026-12-06). VIEW ONLY: nothing in the A5 stack reads it.
    # In camera mode (step 6) the renderer is the camera MODEL the gateway sees through (it reads the simulator state as a real camera sees
    # the scene); it gets no manifest there, so it publishes no /perception/truth. The image window only with camera:=true.
    if lc("camera") == "true" or perception == "camera":
        cam_cmd = ["nice", "-n", "10", os.path.expanduser(lc("camera_python")), "-m", "greenhouse_perception.d405_sim_camera", "--ros-args",
                   "-p", "use_sim_time:=true", "-p", "mjcf:=" + os.path.join(model_dir, "robot_mission.xml"),
                   "-p", "rate_hz:=" + lc("camera_rate_hz"), "-p", "thermal_guard:=false"]
        if lc("scene") == "real":                    # RULES a5_camera_real: longer view distance, imperfect colour and depth
            cam_cmd += ["-p", "zfar_m:=12.0", "-p", "noise_seed:=" + lc("scene_seed"), "-p", "width:=848", "-p", "height:=480"]   # size of real.launch.py and of the field recordings (amendment 13)
        if perception == "gt":
            cam_cmd += ["-p", "manifest:=" + manifest]
        if lc("relay") == "true":
            cam_cmd += ["-r", "/joint_states:=/joint_states_py", "-r", "/ground_truth:=/ground_truth_py", "-r", "/clock:=/clock_py"]
        env = {"PYTHONPATH": perc_src + os.pathsep + os.environ.get("PYTHONPATH", ""), "PERCEPTION_RENDERER": "nvidia"}
        acts.append(ExecuteProcess(cmd=cam_cmd, additional_env=env, output="screen", name="d405_sim_camera"))
        if lc("camera") == "true":
            acts.append(Node(package="rqt_image_view", executable="rqt_image_view", name="camera_view", output="screen",
                             arguments=["/camera/color/image_raw"]))
    if lc("logger") == "true":
        acts.append(Node(package="greenhouse_a5_bringup", executable="a5_event_logger", output="screen",
                         parameters=[{"run_dir": run_dir, "run_name": os.path.basename(run_dir), "manifest_path": manifest,
                                      "meta": "gl=%s aligner=%s align_verify=%s safety_bypass=%s octomap=%s relay=%s perception=%s" % (gl, lc("aligner_mode"), lc("align_verify"), lc("safety_bypass"), lc("octomap"), lc("relay"), perception)
                                              + (" scene=real scene_seed=%s cut_start=%s stem_obstacles=%s" % (lc("scene_seed"), lc("cut_start"), lc("stem_obstacles")) if lc("scene") == "real" else ""),
                                      "gt_decimation": gtd(100, 10)}, sim_time], remappings=pyr, prefix=NICE))
    # 7. BT executor, started only after the ready gate (a tree ticking before healthy goes straight to SafeStop)
    if lc("bt") == "true":
        tree = tree_with_timeout(os.path.join(share("greenhouse_bt"), "trees", "main_tree.xml"), os.path.join(run_dir, "main_tree.xml"),
                                 lc("camera_align_timeout" if perception == "camera" else "align_timeout"))
        bt_params = dict(BT_OVERRIDES)
        if perception == "camera":
            tree = next_angle_tree(camera_tree(tree), int(lc("camera_angles")), float(lc("camera_align_tol_mm")), int(lc("camera_align_frames")))
            bt_params["cut_timeout_ms"] = 600000     # student D2 2026-12-14: no time limit fails a cut in camera mode (10 min hang guard only)
            bt_params["look_timeout_ms"] = 30000       # amendment 22: hang guard of planning one viewing angle (2 s lost 24 of 30 angles in real_c10)
            bt_params["refine_timeout_s"] = 60.0         # amendment 1: same rule, hang guard of one close-up fit
        bt_params.update({"groot_port": int(lc("groot_port")), "event_log_dir": run_dir, "tree_file": tree,
                          "sim_safety_bypass": lc("safety_bypass").lower() in ("true", "1", "yes")})
        bt = Node(package="greenhouse_bt", executable="bt_executor", output="screen",
                  parameters=[os.path.join(share("greenhouse_bt"), "config", "bt_executor.yaml"), bt_params, sim_time])
        gate = Node(package="greenhouse_a5_bringup", executable="ready_gate", output="screen", parameters=[sim_time], remappings=pyr, prefix=NICE)
        acts.append(gate)
        acts.append(RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=lambda ev, ctx: (
            [LogInfo(msg="[a5_sim] ready gate passed: starting bt_executor"), bt] if ev.returncode == 0 else
            [LogInfo(msg="[a5_sim] READY GATE FAILED (rc %s): bt_executor NOT started" % ev.returncode)]))))
    # 7b. live BT window (tools/a5_sim/bt_live_view.py, tkinter, no ROS): follows bt_tree.xml + bt_events.jsonl in run_dir, waits until the
    # executor writes them. Started with the simulation (not after the ready gate) so the window is there from the start.
    # bt_view auto = on when the MuJoCo viewer is on (headless runs open no windows).
    bt_view = lc("bt_view")
    if bt_view == "true" or (bt_view == "auto" and lc("headless") != "true"):
        ws_root = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share("greenhouse_a5_bringup")))))
        view_py = os.path.join(ws_root, "tools", "a5_sim", "bt_live_view.py")
        if os.path.isfile(view_py):
            sim_acts.append(ExecuteProcess(cmd=["python3", view_py, run_dir], output="screen", name="bt_live_view"))
        else:
            sim_acts.append(LogInfo(msg="[a5_sim] bt_view: %s not found, BT window not started (run it by hand: python3 <ws>/tools/a5_sim/bt_live_view.py %s)" % (view_py, run_dir)))
    if lc("operator") == "auto":
        acts.append(Node(package="greenhouse_a5_bringup", executable="sim_operator", arguments=["auto", "--manifest", manifest] + (["--auto-reset", "5"] if bypass else []),
                         output="screen", parameters=[sim_time, {"gt_decimation": gtd(10, 1)}], remappings=pyr, prefix=NICE))
    st = float(lc("stagger_s"))
    return sim_acts + [TimerAction(period=st, actions=moveit_acts), TimerAction(period=2 * st, actions=acts)]


def generate_launch_description():
    args = [("headless", "false", "true = no MuJoCo viewer (the student asked for the viewer: default false)"),
            ("gl", "nvidia", "nvidia (PRIME offload, default) | software (Mesa CPU fallback); never the AMD iGPU"),
            ("octomap", "false", "MoveIt OctoMap from the D405 (no camera in the aisle world yet: gap G1)"),
            ("aligner_mode", "oneshot", "oneshot (default, student decision) | servo"),
            ("align_unseen", "false", "true = CANDIDATE: when the stalk is hidden at the pre-cut pose, align on the close-up's cut point (camera missions only)"),
            ("cut_start", "scan", "camera, scene:=real: where the stalk tracer starts: scan (graded, default) | piece (option D of 2026-12-20, frozen in commit 2c0f813)"),
            ("stem_obstacles", "false", "camera missions: true = the main stems the camera measured are obstacles for the arm links and the lift"),
            ("align_timeout", "3.0", "alignment timeout s (student decision 3 s)"),
            ("camera_angles", "6", "camera mode: viewing angles tried per leaf and attempt before it is skipped (student 2026-12-19)"),
            ("camera_align_tol_mm", "2.0", "camera mode: the arm must stand this close to the cut point (was 1.2; the present jaws catch a stalk within about 2.4 mm)"),
            ("camera_align_frames", "2", "camera mode: samples inside that tolerance (was 4)"),
            ("camera_align_timeout", "15.0", "the same in camera mode: a hang guard (student D2; RULES a5_camera amendment 1). Accuracy check unchanged"),
            ("camera", "false", "true = live wrist D405 view (mirror renderer, NVIDIA EGL) in an rqt_image_view window; view only"),
            ("camera_rate_hz", "5.0", "camera frame rate (Hz)"),
            ("scene", "real", "real (default since 2026-12-17) = field-like plants, soft leaves, imperfect D405 (RULES a5_camera_real); clean = the original greenhouse"),
            ("scene_seed", "1", "scene:=real: another number = another greenhouse"),
            ("camera_python", "~/venvs/yolo/bin/python", "interpreter with rclpy + mujoco 3.17 for the camera"),
            ("safety_bypass", "false", "true = DIAGNOSTIC: every BT safety guard log-only + the sim operator auto-resets SafeStop (sim only; context only)"),
            ("align_verify", "true", "false = DIAGNOSTIC BYPASS of the 1.2 mm x 4 post-correction check (run is context only)"),
            ("groot_port", "1667", "Groot2 monitor port (127.0.0.1)"),
            ("perception", "gt", "gt = ground-truth stand-in gateway (default, Phase 3 A5) | camera = best.pt + depth gateway (step 6)"),
            ("model_path", "~/Assem6_urdf/models/best.pt", "YOLO model for perception:=camera"),
            ("bt_view", "auto","live BT window (tools/a5_sim/bt_live_view.py): auto = on unless headless | true | false"),
            ("run_dir", "", "output folder (default ~/.ros/a5_runs/<timestamp>)"),
            ("servo_proxy", "true", "log every Servo service call (evidence for 'Servo paused before every goal')"),
            ("operator", "none", "none | auto (simulated operator: drive to the area, ack)"),
            ("bt", "true", "start the BT executor after the ready gate"),
            ("sigma_m", "0.0003", "petiole target noise (m), S's design value"),
            ("seed", "1", "noise seed"),
            ("logger", "true", "record events.jsonl in run_dir"),
            ("relay", "true", "Python nodes get /clock 250 Hz, /joint_states, /ground_truth, /odom 100 Hz (laptop CPU; C++ nodes full rate)"),
            ("stagger_s", "30.0", "start MoveIt+Servo this long after the simulation, the rest twice as long (laptop thermal)")]
    return LaunchDescription([DeclareLaunchArgument(n, default_value=v, description=d) for n, v, d in args] +
                             [OpaqueFunction(function=launch_setup)])
