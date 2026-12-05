# A5 + BT migration, Phase 2 plan (student go: 2026-12-05, "Accept all recommendations, go Phase 2")

Phase 2 = implementation + unit tests on branches. **No MuJoCo campaign, no simulation run, no video** (Phase 3, after the next go).
Base for every branch: `a5-integration` at the commit that adds this file (Phase 1 branches merged, `greenhouse_interfaces` built).

## 1. Decisions accepted by the student (all reviewer recommendations of PHASE1_REVIEW.md section 4)

| # | Decision (binding for Phase 2) |
|---|---|
| 1 | 4 s motor-only gate stays 4.0 s with S's boundaries (A5_REFINEMENT_DESIGN.md section 6.1); every miss reported by name; real shear time = bench item. D writes **A5-T1** now. |
| 2 | D405 on the laptop; wired Gigabit laptop-Pi; depth to the Pi only on request (<= 5 Hz). |
| 3 | OctoMap load on the Pi measured first (Phase 3); xvfb virtual display on the Pi for the self filter; on the laptop NVIDIA GLX, CPU renderer only as fallback. |
| 4 | Hybrid alignment approved: one-shot IK correction fallback built FIRST, then the Servo aligner. |
| 5 | Servo collision checking stays ON during alignment. |
| 6 | Exit = lateral error <= 1.2 mm for 4 consecutive fresh frames (already the defaults of `AlignAtStandoff.action`). |
| 7 | Height band = 5 cm. BT parameter `band_height_m: 0.05`; `mission.yaml` band 0.15 -> 0.05 with a dated comment (D). |
| 8 | Re-home after every E-stop (incremental encoders); operator ack covers the blind homing sweep, the ack text names the sweep. |
| 9 | Operator ack before every DriveSegment. |
| 10 | Cut timeout 15 s (= camera-included hard maximum). |
| 11 | Chart v2 (3 new failure-path edges) = dated RULES amendment, written before any A5 run (B drafts, D files it in `sim_results/a5/RULES.md`). |
| 12 | OctoMap: padding 10 mm, near 0.08 m, far 0.5 m, resolution 10 mm, ACM relaxed for `<octomap>` vs the two blade links only. |
| 13 | One publisher line in `d405_sim_camera.py` (aligned-depth `camera_info`) allowed if the remap fails (sim camera only). |
| 14 | twist_mux lock engaged at start-up when the BT is absent; bench override command documented. Plus `/cmd_vel_hold` priority 255 (board B2). |
| 15 | Deck/thesis edit list approved (D lists exact edits; the thesis itself is edited only through the greenhouse-thesis-overleaf workflow, later); xacro comment "NEMA11 direct drive" -> MG995. |
| 16 | Real camera-to-blade extrinsic = roadmap step 10 (bench HIL). Sim uses the xacro value. |

## 2. Agents, packages, file ownership (one owner per file; others propose on the board)

| Agent | Branch | Owns |
|---|---|---|
| **B** behavior tree | `a5p2/bt` | `ros2_ws/src/greenhouse_bt/` (C++ BT.CPP 4.11.1 executor, thin ROS wrapper nodes, ArmOwnership, ScopedAllowOctomap, tree XML, Groot2 model, mocked-server gtests), `docs/rnd/2026-12-05/BT_DESIGN.md` updates |
| **M** arm commander | `a5p2/arm` | `ros2_ws/src/greenhouse_arm_commander/` except `standoff_aligner*` and `servo_gate*`: `move_arm_server` (MoveArm action: M3d-cal = analytic IK goal -> MoveGroup plan only -> calibrated DLS retime -> FollowJointTrajectory; LINE = Pilz LIN or M3d-cal joint line), parity test vs `ros2_ws/tools/comparison/run_compare.py` (`dls_line`, `run_m3d_cal`, `sim_results/comparison/dls_calibration.json`) |
| **S** refinement | `a5p2/servo` | in `greenhouse_arm_commander`: `standoff_aligner*` (AlignAtStandoff server), `servo_gate*` (pause + silence check, shared with M), one-shot IK fallback; `greenhouse_robot_moveit_config/config/servo_arm.yaml` (new file); `ros2_ws/tools/a5_analysis/` |
| **O** OctoMap | `a5p2/octomap` | new `greenhouse_robot_moveit_config/config/sensors_3d_d405.yaml`; launch flag `octomap:=false` (default OFF) in the move_group launch, the camera_info remap; `docs/rnd/2026-12-05/OCTOMAP_DESIGN.md`; light launch/param tests |
| **D** docs + base | `a5p2/docs` | `docs/SYSTEM_OVERVIEW.md`, `docs/architecture/*`, `ros2_ws/sim_results/a5/RULES.md` (A5-T1, chart v2), `mission.yaml` band, xacro comment; base side: twist_mux YAML, `row_drive` (DriveSegment server), `safety_supervisor` (/safety/status) in a new package `greenhouse_base_executive` |

Package creation: M creates `greenhouse_arm_commander` (ament_python unless M shows C++ is needed) and S adds files in it; to avoid conflicts S
commits only its own files and M owns `setup.py`/`package.xml` (S asks M on the board for entry points). `greenhouse_interfaces` is owned by
the reviewer: interface changes are requested on the board, not edited by agents.

## 3. Rules for every agent (verbatim project rules)
1. Do NOT change approved gains (arm PIDs, drive PID/PI, steering PD) or add CAD hardware.
2. Do NOT break proven subsystems: analytic IK plugin, M3d-cal numbers, `motors.yaml` single source, ESP32 firmware, `blade_controller`, MuJoCo + mirror renderer. Existing controllers/params unchanged; new things are new files or default-OFF flags.
3. Pass rules first; generated numbers only.
4. No step beyond Phase 2. STOP and report at the end of Phase 2.
5. Laptop: every `colcon build` / `colcon test` through `ros2_ws/tools/a5_build_guard.sh` (one heavy job at a time, 65 C start, 78 C freeze). No MuJoCo, no rendering, no YOLO in Phase 2. NVIDIA only, never the AMD iGPU.
6. Existing tests are never edited or weakened.
7. Commit trailer: `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>`.
