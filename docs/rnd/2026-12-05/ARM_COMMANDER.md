# Arm commander (`greenhouse_arm_commander`, agent M, Phase 2)

Branch `a5p2/arm`. Pass rules: `PHASE2_TESTS_M.md` (written before the first run, two dated amendments). Code only, no simulation was run.

## What it is
`move_arm_server` (Python, ament_python) serves `/arm_commander/move_arm` (`greenhouse_interfaces/action/MoveArm`). It is the only process that sends goals to `/arm_controller/follow_joint_trajectory`. One goal at a time: a second goal gets `ARM_BUSY` and does not disturb the first.

Per goal: (1) servo gate: S's `servo_gate.ServoGate.confirm_silent()` (blocking, run in a worker thread of the MultiThreadedExecutor; pause_servo + no `/arm_controller/joint_trajectory` message for 68 ms + joints at rest); any refusal (`no_servo_service`, `pause_failed`, `not_silent`, `joints_moving`, ...) gives `SERVO_NOT_SILENT` with the reason in the message. Parameter `servo_required` (default true): a missing servo_node refuses the goal; `servo_gate_enabled:=false` swaps in an always-OK stub for bench use only. (2) read fresh `/joint_states` (older than 0.5 s gives `START_STATE_INVALID`). (3) build the motion, (4) execute, (5) result. `timeout_s` covers the whole goal; cancel and timeout cancel the MoveGroup and JTC sub-goals (also a goal accepted late).

| mode | path |
|---|---|
| POSE | `tcp_position` (frame `base_footprint` or `base_link`) + `pitch` -> closed-form analytic IK (`kinematics.py`, port of `tools/arm_ik.py`, nearest branch to the current joints, or `ik_branch` 0 = phi>0, 1 = phi<0) -> MoveGroup plan only (`/move_action`, `ompl_chomp`, `RRTConnectkConfigDefault`, octomap respected when present) -> `retime_to_limits` (no-op when inside the limits) -> JTC |
| JOINTS / NAMED | same plan + retime path; named targets are the SRDF group states |
| LINE | acceleration ratio of the straight line at the Pilz Cartesian acceleration (`pilz_accel_ratio`, same formula as `tools/singularity`). Ratio <= 0.9 and limiting joint not the lift: Pilz LIN via MoveGroup (`method = "pilz_lin"`; if Pilz fails it falls back with a note). Otherwise the M3d-cal line: `dls_line` with the calibrated damping, time stretched to the joint limits, acceptance rule of `calibrate_dls`, dense `/check_state_validity` (`collision_check`) (`method = "m3d_line"`). LINE goals carry the `cut_tolerances.yaml` path/goal tolerances |

Numbers are read, not typed: joint and Cartesian limits, SRDF, cut tolerances from the config files; geometry and the tool frames from the URDF; the DLS damping from `config/dls_selected.json` (exported from `dls_calibration.json`, test P5 keeps them equal).

## Tool transform
`tool_transform.py` reads `tcp_joint` / `tool0_joint` from the URDF. A target for another tool frame (parameter `tool_frame`, default `tcp`) is converted upstream with the full tip rotation; MoveGroup, the IK and JTC only see `tcp`. Default is `tcp`, so MoveArm POSE means the TCP.

## Decisions and deviations (for the reviewer)
1. "Calibrated DLS retime": in the offline tool only the straight approach is DLS; transit moves use MoveIt's trajectory as is. I kept that. For the transit path `retime_to_limits` only stretches time if a limit is exceeded. For the DLS line the same stretch is needed: at 60 deg nose-down the raw line needs 1.69 x the speed and 1.94 x the acceleration limit (S's 1.73 ratio reproduced, 1.732). Retimed duration 1.56 s versus S's measured 1.26 s (`mission.py line()` uses a different quintic profile; informational).
2. IK is the local closed form (same solution set as the plugin and as the tool), not a `/compute_ik` call. `ik_branch` encoding 0 / 1 is mine; the action file only defines -1.
3. MoveGroup is called through the action `/move_action` (plan_only) so a cancel reaches the planner; the offline tool used the `/plan_kinematic_path` service with the same request.
4. `collision_check = false` only skips my dense validity check of the DLS line; MoveGroup always checks its own plans.
5. `final_tcp_error_m` is the distance between the FK of the final measured joints and the FK of the goal joints; `duration_s` is wall time from goal start to result.
6. Servo gate: the real one (S's), since the merge of a5p2/servo; test B5b exercises it against mocks (pause refused, Servo still publishing).

## ik_branch encoding (MoveArm.action, request `ik_branch`)
`-1` = choose the closed-form solution nearest to the current joints (default); `0` = branch phi > 0 (sin phi > 0); `1` = branch phi < 0. phi is the elbow angle of the planar 2R problem in `tools/arm_ik.py` (`solve`: branch +1 / -1). Any other value gives `IK_FAILED`.

## Not done / open
No run against a real move_group, JTC or MuJoCo (Phase 3). The octomap relaxation (`ScopedAllowOctomap`) is B's; the commander does not touch the ACM.
