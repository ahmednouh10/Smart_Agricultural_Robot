# Phase 2 pass rules, agent M (greenhouse_arm_commander / MoveArm server)

Written 2026-12-05 BEFORE any test of the package was run. Scope: code + unit tests only (no MuJoCo, no simulation, no rendering).
Numbers in the report come from the generated output of `ros2_ws/src/greenhouse_arm_commander/test/` (pytest, run through
`tools/a5_build_guard.sh`), never typed by hand. Labels: P = parity with the offline M3d-cal tool (independent code path: the tool
itself, or its recorded output), U = unit test of new logic (by construction, no independent reference unless stated), B = behaviour
with mocked action servers (in-process rclpy).

## Parity (most important)

The offline tool is `ros2_ws/tools/comparison/run_compare.py` (`dls_line`, `line_metrics`) with `tools/arm_ik.py` and
`tools/singularity/manip.py`; the calibrated damping is `selected.prm` of `sim_results/comparison/dls_calibration.json`.
The port is `greenhouse_arm_commander/m3d_cal.py` + `kinematics.py`; the arithmetic is copied, so exact agreement is expected.

| ID | Check | Input (recorded) | Pass rule (fixed now) |
|---|---|---|---|
| P1 | Port vs the LIVE tool function | the 30 targets of `sim_results/stage_b/b2_plan.json` (q_pre, pre, cut, pitch), calibrated prm | same number of samples; max abs difference of T, Q, V, A and of `lambda_max_used`, `duration_nominal` <= 1e-9 for every target |
| P2 | Port vs the live tool on the calibration set | the 300 approaches stored in `dls_calibration.json` (`apps`), calibrated prm | same as P1 for all 300; AND the number of approaches accepted by my `line_ok` equals `round(success x n)` of the `selected` row (261 of 300 expected from the file), AND the accepted set equals the tool's `calibrate_dls.evaluate` flags one by one |
| P3 | Port vs the RECORDED M3d-cal output | `compare.json` -> `M3d-cal` -> S1[i].approach (traj T,Q,V,A, `line_dev_mm`, `end_pos_err_mm`, `end_pitch_err_deg`, `lambda_max_used`, `duration_nominal`) for the 30 targets | same number of samples; max abs diff of T <= 1e-9; of Q, V, A <= 1e-6; of the five scalar metrics <= 1e-6. If this fails while P1 passes, the cause is a change of the URDF or tools since the recording: it is reported as a finding with the cause, the tolerance is NOT relaxed |
| P4 | Kinematics vs `ArmIK` / `manip` | 2000 random joint vectors inside the limits (seed 7), plus 2000 random reachable targets | FK position and rotation, `solve` solutions (q, branch, sin_phi), `task`: max abs diff <= 1e-12; `J4` <= 1e-9 |
| P5 | Selected parameters file | `config/dls_selected.json` vs `dls_calibration.json` | eps, lmax, K identical to the `selected.prm` of the calibration file |
| P6 | Pilz acceleration ratio vs the recorded singularity results | `sim_results/singularity/results.json` targets[i].acc_ratio / acc_joint (30 targets, same formula, cut pose only) | my `pilz_accel_ratio(q_cut, q_cut)` equals `acc_ratio` within 1e-6 relative and the limiting joint name is identical for all 30 |

## Unit tests (U)

| ID | Check | Pass rule |
|---|---|---|
| U1 | Tool transform round trip | for 1000 random joint vectors: `tcp_to_flange` then `flange_to_tcp` returns the TCP pose, position error <= 1e-12 m and rotation error <= 1e-12 (Frobenius); the flange pose equals `ArmKinematics.wrist_pose(q)` (pitch-axis frame of tool0) within 1e-9; the static frame poses equal the origins of `tcp_joint` / `tool0_joint` parsed independently from the URDF XML |
| U2 | IK for a flange (tool0) target | for 200 random reachable poses: the position of the flange target given to `ik_other_tool` is reproduced by `wrist_pose` of the solution within 1e-6 m (no heading is passed in; it is found by the fixed point) |
| U3 | Pilz / M3d line selection | table: ratio 0.80 on elbow -> pilz_lin; 0.90 exactly -> pilz_lin; 0.91 -> m3d_line; 0.50 on lift_joint -> m3d_line; inf -> m3d_line. At the 60 deg nose-down pitch the line is lift-limited at three reaches (limiting joint = lift_joint, method m3d_line); the ratio there is compared with S's 1.73 (A5_REFINEMENT_DESIGN.md 4.1) and reported; pass = lift-limited at all three, the numeric comparison is informational (tolerance 5 %) |
| U4 | DLS line acceptance rule | the recorded M3d-cal approaches of the 30 targets are all accepted by `line_ok` (they were found valid in the recording); a trajectory with a doubled time step is rejected for the right reason |
| U5 | Retime | a trajectory inside the limits is returned unchanged (same object, scale 1.0); a trajectory made 2 x faster comes back with v and a ratios <= 1.0 + 1e-9 and the same path |
| U6 | Config readers | named target `stow` from the SRDF equals the `group_state` of the file; limits equal `joint_limits.yaml`; cut tolerances equal `cut_tolerances.yaml` |
| U7 | Dense validity states | consecutive states differ by <= step in every joint, first waypoint and last waypoint included |

## Behaviour with mocked servers (B), in-process rclpy, own DDS domain, localhost only

Mocks: MoveGroup action (`/move_action`), FollowJointTrajectory action, `/check_state_validity`, `/joint_states` publisher, servo gate.

| ID | Scenario | Pass rule |
|---|---|---|
| B1 | second goal while one runs | second result `ARM_BUSY` (4), the first goal still ends `OK`; the mock JTC saw exactly 1 goal |
| B2 | cancel during execution | JTC mock sees a cancel request; result `CANCELED` (5); a new goal afterwards is accepted and succeeds (busy flag released) |
| B3 | cancel during planning | MoveGroup mock sees the cancel; result `CANCELED`; JTC mock saw 0 goals |
| B4 | `timeout_s` shorter than the JTC execution | result `TIMEOUT` (6); JTC mock saw a cancel; duration_s <= timeout_s + 1.5 s |
| B5 | gate refuses | result `SERVO_NOT_SILENT` (8); MoveGroup mock 0 requests, JTC mock 0 goals |
| B6 | error mapping | MoveGroup -1 -> `PLAN_FAILED`; MoveGroup START_STATE_IN_COLLISION -> `START_STATE_INVALID`; unreachable pose -> `IK_FAILED` with 0 MoveGroup requests; JTC result error -> `EXECUTION_FAILED`; stale joint states -> `START_STATE_INVALID` |
| B7 | POSE end to end | MoveGroup request carries joint constraints equal to the IK solution (1e-9), pipeline `ompl_chomp`; the JTC goal is the mocked plan without its t = 0 point; result OK, `method == "m3d_cal"`, `final_tcp_error_m` <= 1e-3 with the mock reaching the goal |
| B8 | feedback | phases seen are a subsequence of servo_pause, plan, retime, execute and include servo_pause first and execute last |
| B9 | LINE selection end to end | pose with ratio <= 0.9 and not lift-limited: MoveGroup request is Pilz `LIN` for link `tcp`, result method `pilz_lin`; 60 deg nose-down pose: MoveGroup mock gets 0 requests, JTC goal has `path_tolerance` equal to the cut tolerances, result method `m3d_line`; Pilz failure -> falls back to `m3d_line` with a note |
| B10 | collision check on LINE | validity mock says invalid -> `PLAN_FAILED` and 0 JTC goals; `collision_check=false` -> goal is sent |
| B11 | NAMED | request for `stow` carries the SRDF joint values |
| B12 | zero motion | goal equal to the current state -> `OK`, 0 JTC goals |

## Verdict rules
- A test that is skipped or errors for an environment reason counts as NOT PASSED and is reported as such.
- No tolerance is changed after the first run; if a rule is wrong it is amended by a dated entry below, the original stays.
- The Servo gate is a STUB in all tests unless S's `servo_gate.py` is present on the branch; the report says which.

## Amendments
- 2026-12-05 (after the first mock run, B tests only; parity tests not yet run): the first run showed that the raw DLS line at the Pilz
  Cartesian profile exceeds the joint limits for a lift-limited stroke (speed ratio 1.69, acceleration ratio 1.93 at 60 deg nose-down), so
  the M3d-cal line needs the time-stretch retime of the commander (`retime_to_limits`, path unchanged) before the acceptance rule
  `line_ok`. Added rule U8: for the lift-limited stroke the retimed line is accepted by `line_ok`, its duration is reported next to S's
  1.26 s (informational, 10 % band). Parity rules P1-P6 are unchanged (they compare the raw `dls_line`). Two server bugs were fixed
  (sub-goal handles were cleared before the cancel on timeout/cancel; a goal accepted after the wait was abandoned stayed running); the
  rules B2-B4 were not changed.
- 2026-12-05 amendment 2 (after the first full run: P1-P6 passed with zero difference): rule U4 as written ("all 30 recorded M3d-cal lines are
  accepted by `line_ok`") was a wrong assumption of mine: the first run showed a recorded line with acceleration ratio 1.03 (> 1.01). The
  recorded set is not the calibration set, so the calibration acceptance rule does not have to hold for every recorded line. U4 is replaced
  by: the verdict of my `line_ok` equals the live tool's `calibrate_dls.evaluate` flag for each of the 30 recorded lines (0 mismatches), the
  count accepted is reported, and the time-halved line is rejected for speed/acceleration. Nothing else changed.
