# Phase 2, agent B: unit-test pass criteria (written BEFORE the first test run, 2026-12-05)

Scope: package `ros2_ws/src/greenhouse_bt`. Phase 2 = code + unit tests only. Every ROS test runs in-process (rclcpp, two nodes: the mock world and
the BT context) against MOCKED servers (`test/mock_world.hpp`). No MuJoCo, no simulation, no real controller. So a pass here proves the BT side of
each rule against mocks, not the behaviour of the real servers (the real JTC hold-on-cancel, M's MoveArm, S's aligner, move_group are Phase 3).
Numbers in the report come from `colcon test-result --verbose` and the gtest output only. A skipped test is reported as skipped, never as a pass.
Labels: [S] = student requirement (1..7 of the Phase 2 brief), [R] = reviewer / board rule, [P] = my own proposal (BT_DESIGN.md B1-B14).

## Positive controls (a rule that cannot fail proves nothing)
| Control | Must FAIL |
|---|---|
| PC1 | a test node that calls `allowMotionSend` from `onHalted` must increase `halt_violations` (detector works) |
| PC2 | the nodes-model comparison must report a difference for a perturbed copy of `nodes_model.xml` (one port type changed) |
| PC3 | HaltArmTrajectory with a mock FJT server that ignores cancel must FAIL and raise the latch (confirmation is by state, not by "call returned") |
| PC4 | ScopedAllowOctomap with a world that refuses the restore must FAIL and raise the latch |

## test_logic (no ROS)
| ID | Rule | Pass criterion |
|---|---|---|
| L1 [S5] | ArmOwnership transitions | legal: Idle->Planned->Idle, Idle->Homing->Idle, Idle->Servo (only after setAtPreCut) ->Idle, Planned->Cancelling->Idle, any->Halted, Halted->Idle (reset). Illegal, each denied with a reason: Planned->Planned, Planned->Servo, Servo->Planned, Servo without at_precut, Halted->Planned, Homing->Planned, Cancelling->Planned (denied with retry=true), acquirePlanned clears at_precut, a stale token never releases a newer owner or a Halted arm. 100 % of the cases |
| L2 [S6] | ACM helpers | setAllowed adds names and keeps every other entry; the saved copy is unchanged; allowedAgainst finds row, column-only and default entries; clearAllowed makes all false; sameMatrix(restore, original) true after modify+restore; link list parser |
| L3 [R] | operator text (decision 8) | the start_row prompt with needs_homing contains "blind" and "sweep"; without needs_homing it does not |
| L4 | cut plan geometry | pre-cut point = cut point minus 30 mm along the approach axis (1e-9 m) for identity and a rotated quaternion |
| L5 [S] | band count | band 0.05, z 0.20..0.35 gives 4 bands; band 0.15 gives 2 |
| L6 | fault latch | keeps the FIRST reason, counts raises, clear() resets |

## test_safety_halt
| ID | Rule | Pass criterion |
|---|---|---|
| S1 [S1] | HaltArmTrajectory | with one FJT goal held (sent by ANOTHER client) and one MoveArm goal held: node SUCCESS; both goals CANCELED by a cancel-ALL request; pause_servo called at least once; arm state Halted; `needs_homing` true; no goal sent by the node |
| S2 [S1] | confirmation by state | each of (a) a goal still active, (b) Servo output still arriving or pause_servo refused, (c) joints still moving, alone makes the node FAIL within confirm_timeout_ms + 500 ms and raises the latch (PC3 = case a) |
| S3 [S1] | SafeStop subtree | loading `main_tree.xml` with SafeStop as main tree: the tree reaches WaitForOperatorReset (RUNNING), `/bt/status` carries the fault text, needs_homing true, valves stubs did not fail it; HaltArm failing still lets the later steps run (ForceSuccess); after `reset` with healthy hardware it ends SUCCESS, latch cleared, arm Idle |
| S4 [S1,P B1] | halt reaction | with a MoveArm goal running under `Fallback(ReactiveSequence(SystemHealthy, motion), SafeStop)`: from the moment the status message with estop=true is published to the moment the mock FJT/MoveArm record the cancel: 30 injections, max <= 100 ms (rule B1; fewer injections than the 100 of the draft rule: reduced) |
| S5 [S1] | needs_homing after E-stop | after S4-style stop the blackboard flag is true, and a following arm node is refused (FAILURE, no goal) until HomeArmIfNeeded cleared it |

## test_arm_nodes
| ID | Rule | Pass criterion |
|---|---|---|
| A1 [S2] | StopServo before EVERY MoveArm | for each of the 11 arm motion nodes (also LINE nodes, i.e. the Pilz/M3d line paths): the mock records exactly one pause_servo, then exactly one MoveArm goal, sequence number of pause < goal |
| A2 [S2] | pause refused / service missing | no MoveArm goal is sent; node FAILURE; ownership back to Idle |
| A3 [S3] | onHalted: no motion, non-blocking | halting in each phase (waiting for pause_servo, goal sent not yet accepted, goal running): halt returns in <= 50 ms with a server that never answers; exactly 1 cancel for a sent goal and 0 new goals; `halt_violations` stays 0; ownership Cancelling and then Idle when the cancelled result arrives; a late acceptance after the halt is cancelled at once |
| A4 [S3] | halt from the Timeout timer thread | `Timeout(200 ms)` around a motion: node halted from the timer thread, Timeout FAILURE, goal cancelled once, no new goal, `halt_violations` 0 |
| A5 [S3] | positive control PC1 | the detector counts a violation for a node that sends from onHalted |
| A6 [S5] | arm ownership in the tree | two arm nodes in a Parallel: never two goals, the Parallel FAILS and the latch is raised (the second node is refused); RefineTargetAtStandoff without a preceding MoveToPreCut FAILS and raises the latch; after MoveToPreCut it is granted ServoActive; while it runs another motion node is refused; at_precut is cleared by any other motion |
| A7 [S4] | HomeArmIfNeeded | needs_homing false and position valid: SUCCESS at once, no mode command; needs_homing true: mode 3 (HOME_ARM) published exactly once, RUNNING until homing was seen true then false and position_valid_arm true, then SUCCESS and needs_homing false; *(amended 2026-12-22: no homing seen within 2 s = FAILURE and mode 2; jaws that may hold a stalk are opened before mode 3)*; E-stop during homing: FAILURE and mode 2 (HOLD); position invalid with needs_homing false also homes |
| A8 [S4] | arm goals refused before homing | with needs_homing true or position_valid_arm false: motion node FAILURE, 0 MoveArm goals, latch raised |
| A9 | level geometry | MoveToLevel/StepUp goals: frame base_link, x 0.30, y +-0.26 (LEFT +), z = 0.2151 + lift, lift = 0.20 + level * 0.05, clamped at 0.35; StepUp writes z_level+1; RetractToSafe goes to the last level; LINE goals +0.030 / -0.030 |
| A10 | RecoverRetract | unhealthy: FAILURE, 0 goals, latch raised; healthy and goal fails: latch raised |
| A11 | RefineTargetAtStandoff | goal carries tol 0.0012 / 4 frames / 6 mm defaults; result servo_stopped=false makes the node call pause_servo before SUCCESS; aligned=false -> FAILURE; ownership Idle afterwards in all cases |
| A12 | ActuateShear | reached -> SUCCESS and event `jaws_through`; *(amended 2026-12-22: stalled -> event `shear_jammed` and FAILURE, it was SUCCESS: jaws that stopped on the stalk have not cut it)*; neither -> FAILURE; goal timeout cancels. After every FAILURE or halt the next arm motion first opens the jaws and waits for it; not open within 3 s = fault latch, no arm goal |

## test_octomap
| ID | Rule | Pass criterion |
|---|---|---|
| O1 [S6] | relax + restore, SUCCESS | while the child runs the mock ACM has `<octomap>` true against exactly right_blade_link and left_blade_link and every other entry equals the original; the apply carried the whole matrix (entry_names non-empty, is_diff true); after SUCCESS the ACM equals the saved original (sameMatrix); exactly 2 applies |
| O2 [S6] | FAILURE path | child FAILURE: restored, node FAILURE |
| O3 [S6] | halt by Timeout (timer thread) | restore reaches the mock within 1 s after the halt; final ACM == original; no latch |
| O4 [S6] | halt by ReactiveSequence | same, halt on the tick thread |
| O5 | relax refused | node FAILURE, ACM untouched, child never ticked |
| O6 [S6] PC4 | restore refused | node FAILURE and latch raised |
| O7 [S6] | halt while the relax is in flight (mock delays the apply 300 ms) | final ACM == original (restore ordered after the apply) |
| O8 | idempotent halt | halting an idle decorator sends nothing |
| O9 [S6] | VerifyAcmClosed | ACM with `<octomap>` true: node re-applies a closed matrix, publishes a fault text, final ACM has no `<octomap>` true, SUCCESS; clean ACM: 0 applies; also runs in SafeStop (S3) |
| O10 | link list parameter | `octomap_links` = {a,b} relaxes exactly a and b |

## test_base_operator
| ID | Rule | Pass criterion |
|---|---|---|
| B1 [S7] | HoldChassis | while holding: /hold_chassis true and a zero Twist on /cmd_vel_hold at 10 Hz (8..12 messages in 1 s, all fields 0); settles when odom speed < hold_v for settle_ms; moving odom -> FAILURE after timeout_s; ReleaseChassis: lock false and no zero Twist after 0.3 s; wait_settled=false returns SUCCESS at once with the lock engaged; halting keeps the lock |
| B2 | WaitForOperatorAck | enabled=false SUCCESS at once; an `ack` sent BEFORE the start is ignored; ack + OK hardware -> SUCCESS; ack with an E-stop -> stays RUNNING until the hardware is OK; start_row releases the lock; the start_row text with needs_homing names the blind sweep |
| B3 | DriveSegment | SUCCESS on success; FAILURE on abort, rejection and missing server; goal fields; halt sends exactly 1 cancel |
| B4 | WaitForOperatorReset | no reset command -> RUNNING; reset with fault -> mode 5 then, when cleared, mode 1 if not enabled; after healthy hardware: SUCCESS, latch cleared, arm Idle, needs_homing true; E-stop still pressed -> stays RUNNING |
| B5 | perception nodes | HasInfectedLeaf found / none; *(amended 2026-12-22: service missing or silent -> FAILURE and fault latch)*; HasRetryLeaf; CloseUpConfirm failure reasons -> FAILURE; mode backup request; VerifyDetached detached / not; InspectWindow output; RequeueBlacklisted 0 -> FAILURE; BlacklistTarget sends and returns SUCCESS also without the service; ClearOctomap; spray stubs SUCCESS when disabled, FAILURE when enabled |
| B6 | SettlePose / HandBack / IsArmStowed / RowEndReached | settle needs speed < limit for settle_ms; hand-back wait_for_ack; stow tolerance 2 mm / 1 deg |

## test_tree
| ID | Rule | Pass criterion |
|---|---|---|
| T1 [P B7a] | tree loads | `trees/main_tree.xml` loads with all nodes registered (ports and keys resolve) |
| T2 [P B7b] | node model | generated model equals `trees/nodes_model.xml` for every non-SubTree node: same IDs, port names, directions, types (namespace stripped); PC2 detects a perturbed copy |
| T3 [P B7c] | XSD | `xmllint --schema` with the generated XSD validates `main_tree.xml` (skipped, and reported as skipped, when xmllint is missing) |
| T4 [P] | happy path on mocks | Mission with 1 station, 2 bands, 2 leaves: ends SUCCESS; event order per leaf: look_arrived, look_done, align_start, acm_relaxed, jaws_through, acm_restored, verify_end; every MoveArm goal preceded by its pause_servo; final ACM == original; halt_violations 0; latch clear |
| T5 [P] | fault during the cut | safety goes unhealthy while ActuateShear runs: the gripper goal is cancelled, HaltArm and VerifyAcmClosed run, the tree waits in WaitForOperatorReset, needs_homing true, no MoveArm goal after the halt |
| T6 [P] | cut failure | CloseUpConfirm fails (and backup too): RecoverRetract then BlacklistTarget are called, the mission goes on |

Not tested in Phase 2 (stated so nobody reads a pass as more): ThreadSanitizer run (CMake option `GREENHOUSE_BT_TSAN` exists, run only if time allows),
mutation controls of draft rule B8, the 100-injection B1 campaign, the 1000-round stress of B11, real JTC hold-on-cancel, Groot2 GUI open, simulation.
