# A5 Phase 2, agent S: pass rules for the unit tests (written BEFORE the first test run)

Written 2026-12-05 by S, before any test of `servo_gate`, `align_core` or `standoff_aligner` was executed. Scope: Phase 2 = code + unit tests only
(in-process `rclpy`, mocked Servo / MoveArm / TF / camera stream). **No MuJoCo, no simulation, no rendering, no YOLO.** A pass here is level L1/L2
(software); it says nothing about hardware or the real Servo behaviour (bench tests S-V1, S-V2 stay open).

Labels: **gate** = the test fails the build if violated. **reported** = number is printed, no gate. Every number quoted in the report and in the
design note comes from `docs/rnd/2026-12-05/drafts/servo/phase2/test_numbers.json` and the pytest result file written by the test run (generated, not typed).
If a gate is missed it is reported as missed; the gate is not relaxed afterwards (a change would be a dated amendment at the end of this file).

Inputs of the gates (all CANDIDATE unless marked): exit rule = student decision 2026-12-05 (lateral error <= 1.2 mm for 4 consecutive fresh frames,
distinct stamps, TCP speed <= 1 mm/s at the stamp, spread <= 0.6 mm); silence = 68 ms (2 Servo periods, 2 halt messages); max total correction 6 mm;
capture half-width 2.39 mm (verified, `jaw_capture.json`); loop delay case "typ" = 0.304 s (`latency_budget.json`).

## G. Servo gate (`servo_gate.py`)
| ID | gate |
|---|---|
| G1 | `SilenceTracker`: silent only when at least 68 ms have passed since the last `/arm_controller/joint_trajectory` message; each message restarts the window; a tracker that never saw a message counts from its creation time. |
| G2 | Joint speed: any arm joint above its speed limit blocks the confirmation; velocity missing in `/joint_states` falls back to a 0.2 s position difference; a stale joint state (older than 0.3 s) blocks with reason `no_joint_states`. |
| G3 | `ServoGate.confirm_silent` with a mocked `pause_servo`: success path returns `(True, "")`; `success=False` returns `(False, "pause_failed")`; no service returns `(False, "no_servo_service")`; a mock that keeps publishing returns `(False, ...)` within timeout + 0.5 s; a mock that publishes 2 halt messages after the pause and then stops returns `(True, "")` and the confirmation came at least 68 ms after the last halt message. |
| G4 | No deadlock: 4 threads calling `confirm_silent` together under a `MultiThreadedExecutor` all return within 3 s; the gate's own callbacks never block (a subscription callback takes less than 5 ms with the lock held by a waiter). |
| G5 | `unpause` returns `(True, "")` on success, `(False, "unpause_failed")` on `success=False`, `(False, "no_servo_service")` without a service. |

## E. Exit criterion (`align_core.ExitCriterion`)
| ID | gate |
|---|---|
| E1 | 4 fresh still frames at 1.0 mm: met at the 4th, not at the 3rd. |
| E2 | The tolerance is inclusive: 1.2 mm exactly passes, 1.2001 mm breaks the streak (and clears it). |
| E3 | Duplicate stamps and stamps older than the last accepted one do not count; frames older than the goal start do not count. |
| E4 | A frame with TCP speed above 1 mm/s breaks the streak. |
| E5 | Spread: values spanning 0.61 mm are not accepted, 0.60 mm is; the window slides (an old outlier leaves after one more good frame). |
| E6 | Monte-Carlo, noise sigma 0.3 mm per lateral axis (2000 seeds, 10 Hz frames): true error 0 mm -> fraction that exits within 10 frames >= 0.90 (gate); true error at the capture edge 2.39 mm -> fraction that exits (false accept) < 0.01 (gate). Fractions for true errors 0.5 / 1.0 / 1.2 mm and sigma 0.1 / 0.5 mm are **reported**. |

## P. Control law (`align_core.PLaw`, closed loop with latency)
| ID | gate |
|---|---|
| P1 | Output norm never above the speed cap (10 mm/s); per-tick change never above slew x dt; ramp-down reaches 0 in at most `cap/slew` + 1 tick. |
| P2 | Closed loop on a synthetic plant (delay 0.304 s total = "typ" case, first-order lag 0.03 s, 10 Hz noisy frames sigma 0.3 mm, 30 Hz command, K = 2/s, start error 4 mm along a random lateral direction, 20 seeds, the real `PLaw` + `ExitCriterion` classes): at least 18 of 20 exit within 2.0 s; at the exit instant the true error is <= 2.39 mm in 20 of 20; true overshoot past the target <= 1.0 mm in 20 of 20. Median exit time and the same numbers for the "max" delay case (0.467 s) are **reported**. |
| P4 | Dead band (added before the first test run, after the first design review of P2: the exit rule needs TCP speed <= 1 mm/s, and K x 0.3 mm noise alone is 0.6 mm/s): `PLaw(deadband_m=0.0005)` outputs exactly 0 for an error norm <= 0.5 mm, is continuous (no step) at the edge, and equals the plain law shifted by the dead band outside. |
| P3 | With zero delay and no noise the loop is monotone (no zero crossing) and exits. |

## O. One-shot correction geometry (`align_core.one_shot_correction`)
| ID | gate |
|---|---|
| O1 | Pre-cut pose pitch 60 deg, cut point displaced 3 mm along tcp y and -2 mm along tcp x from the nominal 30 mm standoff: the commanded TCP moves exactly the lateral delta (error < 1e-9 m); the commanded pitch equals the current pitch (< 1e-9 rad). |
| O2 | `lateral_only = true` leaves the axial component of the move at 0; `false` also corrects the 30 mm standoff. |
| O3 | A correction above 6 mm (norm) is refused (`within_limit = false`); at 6.0 mm it is accepted. |
| O4 | `aim_offset_y_m` shifts the goal by exactly that amount along tcp y. |
| O5 | A lateral error already <= the exit tolerance gives `needs_move = false`. |
| O6 | `pitch_from_axis`: axis (cos 60, 0, -sin 60) -> +60 deg; horizontal -> 0; round trip pose -> tcp frame error -> base frame is exact (< 1e-12) for 200 random rotations. |

## N. Aligner node, in process (`standoff_aligner.py`, fake world: servo mock, MoveArm mock, fake TCP provider, target stream)
| ID | gate |
|---|---|
| N1 | One-shot happy path: exactly ONE MoveArm goal (mode POSE, `tcp_position.header.frame_id = "base_link"`, position and pitch equal to the geometry of O1 within 1e-6), no other motion command; verified by fresh frames -> `aligned = true`, reason 0. |
| N2 | MoveArm result IK_FAILED -> `aligned = false`, reason 8 (MOVE_FAILED), message set. |
| N3 | Correction above 6 mm -> reason 3, **zero** MoveArm goals. |
| N4 | A FollowJointTrajectory goal EXECUTING on the status topic -> reason 6 (ARM_BUSY), zero MoveArm goals, zero twists. |
| N5 | Cancel while the MoveArm goal runs -> the MoveArm goal gets a cancel request, reason 5. |
| N6 | Servo mode, closed loop, 4 mm start error: `aligned = true`; `unpause_servo` was called before the first twist; every twist has `header.frame_id = "tcp"`, zero angular part and zero z part; speed <= cap; total TCP displacement <= 6 mm; drift dimensions set before the unpause (rx and rz true, the rest false). |
| N7 | Servo mode, arm frozen (plant does not move), 3 mm error -> reason 1 (TIMEOUT) after `timeout_s` (+0.5 s tolerance). |
| N8 | Servo mode, stream stops after 0.3 s -> reason 2 (TARGET_LOST). |
| N9 | Servo status 4 (and, separately, 2 and 5) published during the loop -> reason 4 (SERVO_HALT). |
| N10 | Servo mode without servo services -> reason 7 (NO_SERVO), zero twists. |
| N11 | Servo mode, initial lateral error 8 mm -> reason 3 before any twist. |
| N12 | **Result-always-paused guarantee**: for every exit path of N1..N11 (aligned, timeout, target lost, halt, limit, cancel, arm busy, no servo, move failed) the result has `servo_stopped = true` (except N10, where there is no Servo to confirm: `false` in servo mode, `true` in one-shot mode) AND the mock Servo is in the paused state AND the last `pause_servo` call is later than the last `unpause_servo` call AND the time between the last mock trajectory message and the result is >= 68 ms. |
| N13 | `pause_servo` answering `success = false` at the end: the result is still delivered, `servo_stopped = false`, reason unchanged. |
| N14 | A second goal while one is active is rejected. |
| N15 | Goal defaults: an empty goal uses 1.2 mm / 4 frames / 2.0 s / 6 mm (the `AlignAtStandoff.action` defaults). |

## Y. Servo config (`greenhouse_robot_moveit_config/config/servo_arm.yaml`)
| ID | gate |
|---|---|
| Y1 | The file parses; `check_collisions` is true (student decision 5); `publish_joint_positions` true and `publish_joint_velocities` false; `command_out_topic` = `/arm_controller/joint_trajectory`; `ee_frame_name` = `tcp`; `move_group_name` = `arm`; the `standoff_aligner` block equals the node's declared defaults (gain, cap, slew, dead band, tolerance 1.2 mm, 4 frames, limit 6 mm, mode `oneshot`). |
| Y2 | No existing file of `greenhouse_robot_moveit_config` is modified by the S branch (`git diff --name-status` against the Phase 2 base shows only added files there). |

## Overall
- Gate: every test above passes in one `colcon test`-equivalent run (`pytest` through `tools/a5_build_guard.sh`), 0 failed, 0 error, 0 skipped among the gates.
- Default mode of the node: **`oneshot`** (mode A). Reason, fixed before the run: the student asked for the one-shot fallback to be built first; mode B passes its unit
  tests only against a mock, and the real Servo behaviour with the analytic IK plugin (bench S-V1, S-V2) is not testable in Phase 2.
- Reported, not gated: line counts, wall time of the test run, Monte-Carlo fractions of E6 and the delay case "max" of P2.

## Amendment A1 (dated 2026-12-05, after the first run of E, P, O; the original rows above are NOT edited)
- Result of P2 **as written** (K = 2/s, delay case typ, 20 seeds, exit within 2.0 s): **12 of 20** (generated, `drafts/servo/phase2/test_numbers.json`, key `P2_typ_K2`). The gate is **missed**.
  The first version of the P2 test counted exits within a 3 s horizon instead of 2.0 s, so it passed by mistake; this was found while reading the generated numbers (median exit 1.94 s) and corrected before the amendment.
- Cause (read from the model, not a bug): the student's exit rule needs the TCP below 1 mm/s over a 0.2 s window before each of 4 stamps, the stamps lie 0.15 s behind the arrival time, and K = 2/s needs about 1 s to bring 4 mm below the 0.5 mm dead band.
- Amendment: the aligner default gain becomes **K = 3/s** (a parameter; CANDIDATE, chosen from the sweep in `P2_*` keys, not tuned on the gate seeds alone: K = 4 and 6 were worse or equal in the same sweep). Gate **P2'** = P2 with K = 3/s, same 20 seeds, same thresholds (>= 18 of 20 within 2.0 s, true error at exit <= 2.39 mm, overshoot <= 1.0 mm). The K = 2/s row and the delay case "max" (both K) are **reported, not gated**.
- Open finding for the student: the 2.0 s alignment time rule (S2, `timeout_s`) is tight for the 4-frame stillness rule: at the "max" delay case only a part of the seeds exit within 2.0 s (see `P2_max_K3`). A 3.0 s timeout would cover all seeds in these runs; this is a student decision (rule S2), not changed here.
