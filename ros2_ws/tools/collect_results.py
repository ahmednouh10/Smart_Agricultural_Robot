#!/usr/bin/env python3
"""Copy the important reports, results and pictures into one folder of the main project folder, with an index (README.md). Run again after a step; only adds or refreshes its own copies.
usage: collect_results.py [target folder, default ~/Assem6_urdf/Results_and_Reports]"""
import glob, os, shutil, subprocess, sys, time

WS = os.path.dirname(os.path.dirname(os.path.abspath(__file__))); TOP = os.path.dirname(WS); DST = os.path.abspath(os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else "~/Assem6_urdf/Results_and_Reports"))
S, R, D = "ros2_ws/sim_results/", "ros2_ws/real_results/", "docs/rnd/"; MARK = "<!-- made by ros2_ws/tools/collect_results.py -->"
# folder, where the data comes from, what it is, [(source pattern, new name or None, what it shows)]
PLAN = [
    ("1_Reports", "simulation", "Finished reports: start here", [
        (S + "fault_injection/Fault_Test_Report.pdf", None, "does the robot stop safely when something breaks? 66 runs"),
        (D + "2026-12-16/REPORT.md", "Report_steps_3_to_6.md", "deployable simulation, IMU, smooth motion, camera mission"),
        (D + "2026-12-22/REVIEW.md", "Software_review_2026-12-22.md", "second software review: bugs fixed, what the mission logs say, recommendations"),
        ("docs/thesis_sections/ch3_software_standards.pdf", None, "thesis chapter 3: software standards")]),
    ("2_Architecture", "design", "System pictures", [
        ("docs/architecture/robot_architecture_deployment.p*", None, "the robot as it will be deployed"), ("docs/architecture/ros_system_diagram.p*", None, "all ROS 2 nodes and topics"),
        ("docs/architecture/flow_monitor.png", None, "live data-flow window")]),
    ("3_Real_field_data", "REAL recordings (tomato field, D405 camera)", "Cut point on real tomato plants", [
        (R + "d405_field_2026-12-17/*", None, "marks, measured gaps, sample frames of the two recordings"), (R + "stalk_tracer/*", "Cut_point_", "grading of the cut-point method on the unseen recording, and the tuning"),
        ("docs/rnd/2026-12-16/figures/stalk_model_exam_real_photos.jpg", None, "why the learned stalk model was not used")]),
    ("4_Fault_tests", "simulation", "Fault table", [(S + "fault_injection/" + f, None, w) for f, w in (("results_seed1.json", "all runs"), ("results_seed1_SUMMARY.md", "table"), ("moments_seed1.json", "what the robot was doing at each fault"), ("RULES.md", "pass rules and all changes"))]),
    ("5_Camera_mission_and_cutting", "simulation", "Camera-guided missions and cut tests in the realistic greenhouse", [
        ("docs/rnd/2026-12-16/figures/cut_point_and_blade_pose.png", None, "cut point and blade pose"), ("docs/rnd/2026-12-16/figures/realistic_scene_*", None, "the realistic greenhouse"),
        ("docs/rnd/2026-12-16/figures/real_vs_sim_field.jpg", None, "real field next to the simulated one"), ("docs/rnd/2026-12-16/figures/stem_and_stalk.png", None, "stem and stalk"),
        (S + "a5_camera/*/SUMMARY.md", "Mission_", "result of each mission run"), (S + "a5_camera/CUTS.md", "Right_and_wrong_cuts_all_missions.md", "right and wrong cuts of every camera mission"), (S + "a5_camera/CUT_TIMES.md", "Time_per_cut_leaf_all_missions.md", "time per cut leaf of every camera mission (rule K7)"),
        (S + "cut_point_set/SUMMARY.md", "Cut_point_test_set_scores.md", "fixed test set: score of the present program and of trial G"),
        (S + "a5_camera_real/waits/SUMMARY.md", "Where_the_missions_waited.md", "shear closing times, looks after a cut, alignment times"), (S + "a5_camera/real_c1/close_ups.jpg", "Mission_real_c1_", "the 8 refused close-ups: green = true stalk, red = the program's guess"), (S + "a5_camera_real/cut_test*.json", None, "cut tests with true positions"), (S + "a5_camera_real/GAP_REPORT.md", None, "cuts by gap size, and whether the gripper fits beside the stem"), (S + "a5_camera_real/RULES.md", "Rules_realistic_scene.md", "pass rules and all changes"),
        (S + "a5_camera/RULES.md", "Rules_camera_mission.md", "pass rules and all changes")]),
    ("6_Robot_controller_and_sensors", "simulation", "ESP32 link, motors, IMU, smooth motion, steering encoders", [
        (S + "mujoco_deployable/SUMMARY.md", "Deployable_simulation.md", "full robot with honest motors"), (S + "mujoco_two_boards/SUMMARY.md", "Two_boards_campaign.md", "older design with two ESP32s"), (S + "imu_model/SUMMARY.md", "IMU.md", "IMU path"),
        (S + "real_mission_desk/SUMMARY.md", "Real_mission_desk_test.md", "the real robot's mission program on a fake ESP32 with an empty aisle"),
        (S + "motion_quality/SUMMARY.md", "Motion_quality.md", "smooth drive, steering and arm"), (S + "steering_encoders/RULES.md", "Steering_encoders.md", "rules and results")]),
    ("7_Position_estimate", "simulation", "Stopping on wheels + gyro (step 6b)", [(S + "base_ekf/" + f, None, w) for f, w in (("RULES.md", "pass rules"), ("SUMMARY.md", "results"), ("SUMMARY_set1.md", "first set of runs, not valid"), ("position_estimate.png", "true path, estimate, wheels alone"), ("results.json", "all numbers"))]),
    ("8_Design_documents", "design", "How it is built", [(D + p, None, w) for p, w in (("2026-12-05/BT_DESIGN.md", "behaviour tree and fault table"), ("2026-12-14/CAMERA_MISSION_DESIGN.md", "camera mission"), ("2026-12-16/STEP4_IMU_DESIGN.md", "IMU"),
        ("2026-12-16/STEP5_MOTION_DESIGN.md", "smooth motion"), ("2026-12-18/STEERING_ENCODERS_DESIGN.md", "steering encoders"), ("2026-11-26/SYNTHESIS.md", "roadmap"))]),
]
idx = os.path.join(DST, "README.md")
if os.path.isdir(DST) and os.listdir(DST) and not (os.path.isfile(idx) and MARK in open(idx).read()): sys.exit(f"{DST} exists and was not made by this script: nothing copied")
commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=WS, capture_output=True, text=True).stdout.strip(); n = size = 0
L = [MARK, "# Results and reports", "", f"Copies made {time.strftime('%Y-%m-%d %H:%M')} from the working copy (commit {commit}). Do not edit here: the originals are in the project, and this folder is refreshed by `ros2_ws/tools/collect_results.py`.",
     "", "**Only folder 3 holds results from real plants. Everything else is simulation, software or design. Nothing has run on the real robot.**", ""]
for folder, origin, title, items in PLAN:
    rows = []
    for pat, name, what in items:
        for src in sorted(glob.glob(os.path.join(TOP, pat))):
            if not os.path.isfile(src): continue
            base = os.path.basename(src)
            if name and name.endswith("_"): base = name + (os.path.basename(os.path.dirname(src)) + ".md" if base == "SUMMARY.md" else base)
            elif name: base = name
            os.makedirs(os.path.join(DST, folder), exist_ok=True); shutil.copy2(src, os.path.join(DST, folder, base)); assert os.path.getsize(src) == os.path.getsize(os.path.join(DST, folder, base))
            n += 1; size += os.path.getsize(src); rows.append(f"| [{base}]({folder}/{base}) | {what} |")
    L += [f"## {folder.replace('_', ' ')}", "", f"{title}. Source: **{origin}**.", "", "| File | What it shows |", "|---|---|", *rows, ""]
L += ["## Videos", "", "Not copied (about 0.8 GB, the disk is nearly full). They are in `~/Videos/greenhouse_robot` (simulation) and `~/Videos/d405_field` (real recordings).", ""]
open(idx, "w").write("\n".join(L)); print(f"{n} files, {size / 1e6:.1f} MB -> {DST}")
