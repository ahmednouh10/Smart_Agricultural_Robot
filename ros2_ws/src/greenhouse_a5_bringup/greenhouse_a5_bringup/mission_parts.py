"""What the simulated mission (a5_sim.launch.py) and the mission of the real robot (real_mission.launch.py) have in common: the tree with the steps of the
camera mode, and the numbers of the nodes. One copy, so that the robot runs what was tested. No nodes are made here."""
import importlib.util
import json
import os
import re

import yaml
from ament_index_python.packages import get_package_share_directory as share

PIPELINES = ["ompl_chomp", "pilz_industrial_motion_planner", "ompl"]
# Servo keeps its own planning scene and offers it under the same service name as move_group. A client then gets either of the two answers (28 of 30 from Servo):
# in mission real_c16 the BT read the contact list of Servo, wrote it to move_group and so deleted the rule that the gripper may work beside a main stem.
SERVO_SCENE_REMAP = [("get_planning_scene", "/servo_node/get_planning_scene")]
# BT executor overrides (the Phase 2 file stays as it is)
BT_OVERRIDES = {"z_start": 0.065, "z_max": 0.415, "cut_pitch_rad": 1.0471976}
# live run p3a_try7: ~10 Python processes starting at once on the pinned CPUs starved the MuJoCo physics thread (/clock stalled 10 s).
# Our Python nodes run at lower priority; the simulation, MoveIt and Servo keep the normal priority.
NICE = "nice -n 10"


def moveit_config(pipelines):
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


def one_look_tree(path):
    """Camera mode (amendment 30): the look from the cut pose never saw anything (0 of 35), so go to the view that showed the stalk and look once. Exactly one replacement."""
    xml = open(path).read()
    xml, n = re.subn(r'<Fallback name="Detached">.*?</Fallback>', '<MoveToLookPose leaf="{leaf}" after_cut="true"/>\n      <VerifyDetached leaf="{leaf}"/>', xml, flags=re.S)
    if n != 1:
        raise RuntimeError("one_look_tree: expected exactly one Detached block in CutLeaf, found %d" % n)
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


def mission_tree(run_dir, align_timeout_s, camera, angles=6, tol_mm=2.0, n_frames=2):
    """Write <run_dir>/main_tree.xml: the installed tree with the alignment time, in camera mode also with the scan, one look after a cut and the next-angle loop."""
    tree = tree_with_timeout(os.path.join(share("greenhouse_bt"), "trees", "main_tree.xml"), os.path.join(run_dir, "main_tree.xml"), align_timeout_s)
    return next_angle_tree(one_look_tree(camera_tree(tree)), int(angles), float(tol_mm), int(n_frames)) if camera else tree


def bt_params(camera):
    p = dict(BT_OVERRIDES)
    if camera:
        p["cut_timeout_ms"] = 600000       # student D2 2026-12-14: no time limit fails a cut in camera mode (10 min hang guard only)
        p["look_timeout_ms"] = 30000       # amendment 22: hang guard of planning one viewing angle (2 s lost 24 of 30 angles in real_c10)
        p["refine_timeout_s"] = 60.0       # amendment 1: same rule, hang guard of one close-up fit
    return p


def plants_cam_config(cut_start):
    """CamConfig of the camera gateway for real plants and the realistic scene (RULES a5_camera_real amendment 10: rows at 0.46 m, views close enough for best.pt in clutter)."""
    piece = dict(stem_thin=True, piece_start=True, max_out=0.007, max_out_room=0.012, start_gap=0.006, seed_min=3) if cut_start == "piece" else {}
    return "cam_config:='" + json.dumps(dict(stem_line_y=0.46, scan_standoff=[0.20, 0.18, 0.24], steep_look=[40.0, 0.20], **piece)) + "'"


def perception_env():
    """Environment of the gateway in the yolo venv: the perception package from the sources, one thread for small matrices (more only cost time)."""
    src = os.path.join(os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(share("greenhouse_a5_bringup"))))), "src", "greenhouse_perception")
    return {"PYTHONPATH": src + os.pathsep + os.environ.get("PYTHONPATH", ""), "OPENBLAS_NUM_THREADS": "1", "OMP_NUM_THREADS": "1"}
