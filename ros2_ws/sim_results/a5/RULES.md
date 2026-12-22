# A5 campaign rules (close-range refinement, BT executive, OctoMap): header and dated amendments

Status: **header and dated amendments, updated 2026-12-05 (Phase 2).** The pass rules of the A5 runs (D*, O*, S*, B*) are drafts in the Phase 1 design notes
(`docs/rnd/2026-12-05/*_DESIGN.md`, section "Proposed pass rules (DRAFT)"). They are copied here only after the student approves them.
Until then this file holds the amendments the student has already approved.

## 9 Amendments

### A5-T (2026-12-05, BEFORE any A5 result): time rule, two budgets. Approved by the student (decision Q4, "accept all defaults", 2026-12-05)

*Superseded in part by A5-T1 below: only the measurement-boundary paragraph (the "Measurement boundaries" bullet and the wording of the Motor-only row). The text of A5-T is left unchanged and stays visible; the two gates (4.0 s, 10 s / 15 s) are unchanged.*

**Where the 4 s comes from (history, nothing below is changed):**
1. Student requirement of 2026-11-29: the arm reaches its target in an *average* of 4 s; the same day the student corrected it to a **hard maximum of 4 s for the whole process of each leaf** (deck slide 2 note; `ros2_ws/sim_results/pinocchio_dynamics/RULES.md` section 2 and amendment A1, in this branch).
2. Cut-cycle design of 2026-11-30 (student, 25 questions): budget transit <= 2.33 s + look 0.5 s + approach 0.77 s + cut 0.4 s.
3. The per-leaf gate itself is **RULES A5** of `ros2_ws/sim_results/pinocchio_dynamics/RULES.md`, which exists on branch `cut-cycle-dls` (commit fcf9f56, not merged into this branch):
   `t_cycle = t_transit + 0.5 s (look, ASSUMED) + t_approach + 0.4 s (cut, ASSUMED) <= 4.0 s`; repositioning steps (unstow, a lift climb of more than 5 cm, the side change) are reported outside the gate (A5, A9).
4. Perception rule **B6** (`ros2_ws/sim_results/perception/RULES.md` line 48): scan + close-up + re-look per leaf reported against the cut-cycle budget (look 0.5 s); **not gated**.

**Original verdicts (unchanged, stay visible; from `sim_results/cut_cycle/cycle_summary.md` on branch `cut-cycle-dls`, quoted in `docs/SYSTEM_OVERVIEW.md` 6.2):**
random-30 stress test, rule view: 21 of 24 leaf cycles <= 4 s (median 2.84 s, quoted from SYSTEM_OVERVIEW 6.2); tomato aisle: 0 cycle moves, all 12 moves are repositioning steps with cycle times of 5.4-7.9 s (lift 0.04 m/s).
These verdicts were obtained with the 0.5 s look term inside the 4 s. They are not re-labelled.

**Change (what is new):**

| Budget | Covers | Gate | Label |
|---|---|---|---|
| **Motor-only** | transit (previous cut pose to the pre-cut pose, TCP 30 mm from the cut point) + straight 30 mm approach (no camera feedback) + shear close | **<= 4.0 s** (the original per-leaf limit, kept) | [REC] same limit as A5 |
| **Camera-included leaf** | motor-only + image capture, YOLO, petiole fit, MoveIt Servo alignment at the pre-cut pose | **<= 10 s; hard maximum 15 s** | [P] student decision Q4 |

- Both budgets are judged **per leaf** (a maximum, not an average), as in A5.
- Repositioning steps (unstow, band change of more than 5 cm, side change) stay outside both gates and are reported with their times, as in A5/A9.
- Neither gate is relaxed after a result. Failing leaves are reported by name.
- **Measurement boundaries (phase start and end events):** owned by the S design note `docs/rnd/2026-12-05/A5_REFINEMENT_DESIGN.md`. Wording assumed by D until S confirms (board entry D1): motor-only runs from the start of the transit to the closed shear; camera-included runs from the previous leaf's shear closed (retract overlaps the transit) to this leaf's shear closed. If S defines other events, a further amendment (A5-T1, BEFORE results) replaces this paragraph.
- **Flagged to the student (decision needed, not made here):** the motor-only gate has no look term, so it is 0.5 s looser than the original 3.5 s motor part of A5. Question 3 in `docs/rnd/2026-12-05/DOCS_RECONCILIATION.md`.
- **Expected weak points (stated before any run, not rule changes):** (1) leaves more than about 7.6 cm apart in height cannot meet 4 s at the approved lift speed of 0.04 m/s; these are band changes, reported as repositioning steps; (2) the camera-included time has no measurement yet: the Servo alignment time is unknown; (3) the YOLO time on the real laptop link is unknown (57 ms per frame on the RTX 3050 was measured in simulation, `docs/rnd/2026-12-04/PERCEPTION_DESIGN.md` line 175).
- **Does not change:** gains, the 1.5 rad/s and 2.0 rad/s^2 gates, goal 2 mm / 1 deg, any earlier RULES file. Those files are not edited; this amendment applies to them from 2026-12-05 for the A5 campaign.

### A5-T1 (2026-12-05, BEFORE any A5 result): measurement boundaries of the two time budgets. Replaces the boundary paragraph of A5-T. Student decision 1 of Phase 2 (reviewer recommendation (i) of `PHASE1_REVIEW.md` section 4, accepted: "Accept all recommendations, go Phase 2")

**Why:** A5-T assumed the boundaries (board entry D1). The owner of the measurement, agent S, corrected them (board S1, S3; `docs/rnd/2026-12-05/A5_REFINEMENT_DESIGN.md` section 6.1): the arm DOES travel to the look pose, so that move is motor time. One behaviour-tree event log decides both budgets.

**Events** (logged by the BT executor with simulation or ROS time; rule B14 of `BT_DESIGN.md`):

| Event | Definition |
|---|---|
| `jaws_through(n)` | first sample after the close command with the right-blade joint below 0.02 rad (as `mission.py` does), or the `GripperCommand` result with `reached_goal` or `stalled`, for leaf n |
| `station_ready` | `HoldChassis` settled and the arm at the safe pose (first leaf of a station only) |
| `look_arrived` / `look_done` | arm at the look pose and still / last perception result (frame, YOLO, fits) returned |
| `align_start` / `align_end` | `AlignAtStandoff` goal accepted / result returned |
| `verify_start` / `verify_end` | `VerifyDetached` request sent / response returned |

**Budgets (per leaf, a maximum and not an average; every miss is reported by name, no gate is relaxed after a result):**

| Budget | Definition | Gate | Label |
|---|---|---|---|
| `T_leaf` camera-included | `jaws_through(n)` minus `jaws_through(n-1)`; first leaf of a station: from `station_ready`. The retract of leaf n-1, the move to the look pose and the verify frame are INSIDE | **<= 10 s; hard maximum 15 s** | [P] student decision Q4 |
| `T_cam` camera-only | [`look_arrived`, `look_done`] + the same for a backup view (its MOVE is motor time) + [`align_start`, `align_end`] + [`verify_start`, `verify_end`] | reported | by construction |
| `T_motor` motor-only | `T_leaf - T_cam` = retract 30 mm + move to the look pose + look-to-pre-cut move + 30 mm stroke + shear close (to `jaws_through`) | **<= 4.0 s (kept)** | [REC] same limit as A5 |

- The 0.5 s look allowance of the original rule A5 is replaced by the camera-only intervals. The original verdicts (A5-T "Original verdicts") are not re-labelled.
- **Repositioning steps stay outside both gates** and are reported with their times: unstow, side change, and a **band change** = a leaf whose cut-point lift differs from the previous leaf's by more than 5 cm (as in A5/A9). The look-pose move is NOT a repositioning step.
- **Approved Phase 2 parameters the gates rely on:** height band = 5 cm (decision 7; BT parameter `band_height_m: 0.05`, `mission.yaml` `levels` z_start 0.065, z_step 0.05, z_max 0.415 and `window_half` 0.025 (coverage-preserving: 8 windows, lift 0.04 to 0.42 m inside the lift limit, no uncovered lift; old 0.05 to 0.42 m, see the dated comment and `print_lift_coverage.py`)); cut timeout 15 s (decision 10, equal to the camera-included hard maximum, BT parameter).
- **Expected weak points, stated before any run (not rule changes; numbers quoted from `docs/rnd/2026-12-05/drafts/servo/analysis/leaf_time_budget.json`, generated by `ros2_ws/tools/a5_analysis/a5_leaf_time_budget.py`, sim model, unvalidated on hardware):**
  1. The motor-only gate is missed by design estimate: same-band motor-only typ 6.34 s (5.79 to 7.58 s) against 4.0 s. Shear close (median 1.656 s) plus the 30 mm stroke (median 1.255 s) alone are 2.91 s. The sim shear time is a property of the simulated cut model (the real shear time is a bench item); the stroke is lift-limited (0.026 m of lift at 0.04 m/s). Every miss is reported by name; the gate stays 4.0 s.
  2. The camera-included leaf is met typically (typ 8.39 s, max case 10.62 s, which exceeds 10 s but not 15 s); a 5 cm band change typ 10.04 s; a 12 cm band change typ 11.79 s (upper bounds: the lift time is added).
  3. Camera-only items (YOLO 57 ms measured in simulation; settle, alignment, DDS delays ASSUMED) have no hardware measurement.
- **Open point for the student (not decided here):** the band is 5 cm high and a band change is defined as a lift difference of MORE than 5 cm, so a step to the next 5 cm band is not a band change and would be gated at 4.0 s although its lift time alone is 1.65 s (S's table). Either the repositioning limit stays "more than 5 cm" (as in A5) and that step is reported as a miss, or it becomes ">= one band". Question 1 in the Phase 2 report.
- **Does not change:** gains, 1.5 rad/s and 2.0 rad/s^2 gates, goal 2 mm / 1 deg, any earlier RULES file.

### A5-CV2 (2026-12-05, BEFORE any A5 result): conformance chart v2 for the BT event log. Student decision 11 of Phase 2 (approved in principle; the exact edge list below is B's draft and B confirms it on the board before the first A5 run)

**Why:** the old chart (`ALLOWED` of `analyze.py`, check C1 of the integrated MuJoCo mission) was written for the happy path of `mission.py`. A dry run of the new tree with scripted outcomes (agent B, `docs/rnd/2026-12-05/drafts/bt/migration_map.md` section 5.2, BehaviorTree.CPP 4.11.1, dummy nodes) found edges outside the old chart on the failure paths only; the normal scenario had 0 such edges.

**Change:** the old edge table stays for the normal scenario. The following edges are added for failure paths (B's draft; the student's decision names "3 new failure-path edges", B's text lists them under three headings, so the final list is B's to confirm):
1. `Blacklist -> TargetedSpray` and `Blacklist -> LogWindowResult` (the tree does not re-inspect after a blacklist);
2. `SideDone -> MoveToPreCut`, `SideDone -> StowArm`, `RetractToSafe -> StowArm`, `RetractToSafe -> MoveToPreCut` (the once-only retry of blacklisted leaves runs after both sides);
3. `SafeStop -> OperatorAlign` (restart after the operator reset runs `WaitForOperatorAck` first).

**Unchanged:** checks 3 to 5 of C1 (base parked between `HoldChassis` and `StowArm`, arm at stow during `OperatorAlign` and every `DriveSegment`, LEFT then RIGHT); the `/cmd_vel` check reads the recorded `/cmd_vel` topic. Rule B6 of `BT_DESIGN.md` adds the tree-order check (positive control: swapped children must fail).
**Not allowed:** adding an edge after a result to turn a failing run into a pass; a new edge needs its own dated amendment, labelled after results, with the original verdict kept visible.

### A5-P2 (2026-12-05, BEFORE any A5 result): Phase 2 parameters that rules refer to (student decisions of 2026-12-05, `PHASE2_PLAN.md` section 1)

| Parameter | Value | Where it is used |
|---|---|---|
| Height band | 5 cm | band changes in A5-T1; BT `band_height_m` 0.05; `mission.yaml` `levels.z_step` |
| Cut timeout | 15 s (= camera-included hard maximum) | BT `Timeout` around `CutLeaf`; a timed-out leaf is a miss of both gates |
| Alignment exit | lateral error <= 1.2 mm for 4 consecutive fresh frames | camera-included time (`align_start` to `align_end`) |
| Servo collision checking | ON during alignment | S rules |
| OctoMap | padding 10 mm, near plane 0.08 m, far 0.5 m, resolution 10 mm; ACM relaxed for `<octomap>` against `right_blade_link` and `left_blade_link` only | O rules |
| E-stop | re-home after every E-stop; the operator ack names the blind homing sweep | B rules |
| Drive | operator ack before every `DriveSegment`; `row_drive` publishes an explicit zero Twist at every end | D rules (`PHASE2_TESTS_D.md`) |
| twist_mux | teleop 100, row 50, `/cmd_vel_hold` 255, lock `/hold_chassis` 255, timeouts 0.5 s; lock engaged at start-up when the BT is absent | D rules |

These are listed so a reviewer can see which decisions a rule depends on; each pass rule keeps its own source label.

### A5-CV2 note (2026-12-05, student decision, BEFORE any A5 result)
The student approved the edge list of A5-CV2 as written: **7 edges in the 3 failure-path groups** (blacklist ends the band loop: 2 edges;
once-only retry of blacklisted leaves: 4 edges; restart after SafeStop: 1 edge). This is the final list; "3 new edges" of decision 11 meant the
3 failure paths. The A5-CV2 text above is unchanged.

### A5-P3 (2026-12-05, BEFORE any Phase 3 run): Phase 3 pass rules. Student go for Phase 3 ("OK advance", live viewer + Groot2, not headless)
**Platform.** Track A integrated simulation (`greenhouse_robot_mujoco/mission_sim.launch.py`, world `tomato_aisle`, approved effort gains,
unchanged), MuJoCo **viewer ON** (student), rendering on the NVIDIA GPU (never the AMD iGPU), Groot2 attached to the BT executor
(`Groot2Publisher`), one simulation at a time, start at CPU <= 65 C (k10temp), stop the run at >= 78 C (a stopped run is INVALID, repeated
after cooling, never reported as a result).
**Stand-ins (labelled in every result, never counted as perception or hardware evidence).** (i) `sim_hw_status`: `/safety/status` from
controller states (no ESP32 in Track A); homing acknowledged at once (the arm position is known in sim). (ii) `gt_perception_gateway`: the
perception services answered from the aisle manifest + `/leaf_states` (ground truth), like `mission.py` manifest mode; `/perception/petiole_target`
= ground truth + Gaussian noise sigma 0.3 mm (S's design value) for the Servo campaign.
**Defaults taken for the 5 open Phase 2 questions (student may override before the run they affect):** K = 3/s CANDIDATE, re-checked on
fresh seeds (P3-c3); band change = lift jump > 5 cm (S, A5-T1); link delay 50 ms / blocked 3 s = CANDIDATE; `ik_min_sin_phi` = 0.05;
O's Phase 3 rules adopted (P3-b).

**P3-a Bring-up (1 area, oneshot alignment).**
- a1: every node of the A5 launch is up and every action/service server answers within 60 s of launch.
- a2: the BT reaches `StationReady` and finishes the area: ends SUCCESS or at the operator ack of the next drive; 0 SafeStop in a no-fault run.
- a3: only `move_arm_server` sends goals to `/arm_controller/follow_joint_trajectory` (goal senders counted from the BT/arm-commander logs); Servo
  paused before 100 % of MoveArm goals; `halt_violations` 0; the ACM has no `<octomap>` entry at the end.
- a4 (information): Groot2 shows the live tree; reported only.
**P3-b OctoMap (octomap:=true, arm static then the 26 poses of O's leak test).**
- b1: the depth updater receives >= 1 frame and the map is non-empty after `/camera/depth_request` (remap works without the decision-13 fallback, else
  the fallback is applied and labelled).
- b2: 0 occupied voxels inside the padded robot links at each of the 26 poses (O's leak test).
- b3: planning with the map: median plan time reported (Phase 1 baseline 0.64 s, information).
**P3-c A5 campaign (3 areas, 12 leaves, the scenario of `mujoco_integrated`).**
- c1 (oneshot): C2 of the integrated mission applies unchanged: cut / attempted >= 90 %, collateral 0; plus 0 cut points closer than 26 mm to the
  stem (B8); 0 halt violations; ACM restored after 100 % of strokes; Servo silent before 100 % of goals; chart conformance with A5-CV2.
- c2 (time, A5-T1): every leaf T_leaf <= 10 s and max <= 15 s (gate); T_motor <= 4.0 s per same-band leaf (gate, expected MISS by design
  estimate ~6.3 s: every miss reported by name); band changes and repositioning reported outside both gates.
- c3 (servo mode, ground-truth + noise target): same as c1 and c2, plus alignment exits by the 1.2 mm x 4-frame rule within 3 s for >= 90 %
  of leaves; K = 3/s CANDIDATE confirmed if this holds on these (fresh) runs.
**Validity.** A run is valid only if real-time factor >= 0.9 averaged over the run (reported per area), no thermal stop, and every process
of the launch stayed up. Invalid runs are repeated, never reported as results. Results and SUMMARY.md are generated from the logs.

#### A5-P3 amendment 1 (2026-12-06, student decision, BEFORE any valid Phase 3 run): thermal limit raised
Student: "You can make the laptop [run] to its limits normally with a temperature [that] exceeds 100 C." The A5-P3 platform text above
(start <= 65 C, stop >= 78 C) is kept visible and replaced for Phase 3 runs by: no start-temperature gate, no thermal pauses, full CPU (no
core pinning); the watchdog stops the run only when the 10 s mean of k10temp reaches **>= 105 C** (safety margin above the stated normal
range; the CPU also throttles itself). "No thermal stop" in **Validity** now means no stop at 105 C. Peak and mean temperature are recorded
per run (`thermal.log`). Context, not results: bring-up attempts p3a_try1..8 (2026-12-05) all ended under the old 78 C rule or on
integration bugs fixed since (servo_proxy name clash, BT first-tick race, Python 1 kHz topic load -> sim relay, CPU starvation, DDS lease
broken by long SIGSTOP pauses); none produced a Phase 3 result. Unchanged: NVIDIA GPU only, viewer ON, one simulation at a time.

#### A5-P3 amendment 2 (2026-12-06, student decision, BEFORE any valid Phase 3 run): height bands are scanned TOP -> BOTTOM
Student: "go with A" (bands top to bottom; "some leaves are overlapped or stay behind or below another leaf, making starting from top to
bottom more reliable"). **Why (context runs p3a_try12 and p3a_try13, not results):** area 1 has stacked leaves on one stem point (a1_L2 cut
point 133 mm above a1_L1). Scanning bottom -> top reached a1_L1 (band 1) while a1_L2 (band 4) was still attached; a kinematic replay of the
recorded scene puts the wrist collision box (CAD, 129 mm tall) inside the a1_L2 petiole at the a1_L1 pre-cut AND cut poses (path
independent). The arm stalled with the shoulder at its effort limit, `MoveToPreCut` aborted on the JTC goal time, `RecoverRetract` was
refused (arm not at rest) and the tree went to SafeStop as designed. The proven area-1 cut test
(`sim_results/tomato_aisle/cut_test_area1.json`: all pass, other leaves 0.0 mm drift) cut in the manifest order R2, L2, L1, R1 (upper leaf first).

**Change:** `ProcessRow` starts each side at the top band (`z_level := @n_levels - 1`, `MoveToLevel` to it) and goes down one band per
`StepDown` (skipped after band 0). `z_level` keeps its meaning (physical band index, 0 = lowest, lift = z_start + z_level * z_step), so the
gateway, `LogWindowResult` and the band-change counts of A5-T1 are unchanged. Inside a band the order is unchanged (manifest suggested_order).
**Chart (A5-CV2):** `StepDown` takes the place of `StepUp` with the same edges (`LogWindowResult -> StepDown`, `StepDown -> SettlePose`): the
same transition renamed, not a new failure-path edge; `StepUp` edges no longer occur in A5 runs. No other rule, gate or limit changes.
**Not changed:** `mission.py` (the earlier offline record, bottom -> top) and its results.

#### A5-P3 note 3 (2026-12-06, student request, BEFORE any valid Phase 3 run): diagnostic bypass of the alignment verification
Student: "can you bypass this guarded mission for now". Context run p3a_try14 (top -> bottom): a1_L2 failed at `RefineTargetAtStandoff`
(one-shot aligner reason TIMEOUT, verification frames 0 in tolerance, last error 1.461 mm) although an offline recomputation from the
recorded joints and the ground-truth cut point gives 0.142 mm after the correction (live TF tcp = FK to 0.00 mm); the cause of the
difference is OPEN. Launch switch `align_verify:=false` (default true) sets `oneshot_verify` false: the correction move still runs, the
1.2 mm x 4 verification is skipped. **A run with `align_verify=false` (recorded in the event-log `meta`) is DIAGNOSTIC: context only, never
a Phase 3 result**; the alignment exit gate (A5-P2, 1.2 mm x 4) and every pass rule are unchanged.

#### A5-P3 note 4 (2026-12-06, student request, BEFORE any valid Phase 3 run): diagnostic bypass of every safety guard (simulation only)
Student: "when the laptop is heated even a bit the system gives fault and the simulation stops, bypass that for now, every safety guard".
Recorded fact (context runs p3a_try12..15): no run stopped on temperature (peak about 89 C against the 105 C stop); every SafeStop came
from a BT guard reacting to an arm problem (jammed arm, cut timeout, refused or rejected retract). Launch switch `safety_bypass:=true`
(default false; `a5_sim.launch.py` only, the BT parameter `sim_safety_bypass` defaults false and no real-robot launch sets it): SystemHealthy,
the fault latch and the arm homing gate only LOG what they would have stopped; `move_arm_server` runs with `servo_gate_enabled` false; the
run script's 105 C stop is off (`THERMAL_STOP=0`; k10temp still logged; the CPU's own throttling stays). **A run with `safety_bypass=true`
(event-log `meta`) is DIAGNOSTIC: context only, never a Phase 3 result.** No pass rule, gate or limit changes; the 15 s cut timeout stays.
*Revision (same day, after context run p3a_try16):* the Servo-silence gate stays ON in bypass runs (with it off the next goal sampled a
still-moving arm 54 ms after the previous trajectory and CHOMP refused the start state, MoveGroup -17; its refusals no longer stop a run
because the latch is bypassed). Because any Mission failure (not only a guard) enters SafeStop, which waits for the operator, bypass runs also
start `sim_operator auto --auto-reset 5`: 3 s after a SAFE STOP it sends `reset` and acks the next START ROW (the approved restart path,
A5-CV2 edge `SafeStop -> OperatorAlign`), at most 5 times per run.

**Note 5 (2026-12-06, after context run p3a_try19, the first headless run, student: "continue headless").** In p3a_try19 `arm_controller`
latched the stow keyframe wrist angle (0.809 rad) before the arm settled with the blades resting on `base_link` (0.779 rad); the 0.031 rad
hold error during ~90 s of start-up wound up the wrist integral (control_toolbox clamps only the integral output), and OrientArmToRow stopped
0.092 rad short until it unwound (3 SafeStops, no contact at the stall: replayed in MuJoCo). The A5 `ready_gate` now restarts `arm_controller`
once before the BT starts (JTC `on_activate` resets its PIDs and holds the current position; the gate fails if the controller is not active
afterwards). Start-up procedure only: no gain, gate, tolerance or pass rule changes. CORRECTION (same day, recorder replay of p3a_try20 from t=0): the restart caused NO wrist sag; an earlier version of this note said 0.779 -> 0.432 rad, an assumption carried over from p3a_try19 and not checked. Measured start-up: the wrist is a torque motor (damping 0.02) and the keyframe starts it at stow 0 before arm_controller is active, so the tool falls nose-down until the controller catches it: p3a_try20 caught at 0.432 rad, no contact, hold error 0; p3a_try17 and p3a_try19 on the blades/base_link contact at ~0.78 rad (hold error 0 and 0.031 rad). Humble's controller_manager refuses a one-request restart ("not inactive"); the two-step restart passed in p3a_try20. p3a_try18 is void (move_group was crashed by a reviewer
probe that sent the MuJoCo-only `steering_nut_joint`, not by the stack).

**Note 5 decision (2026-12-06, student):** "keep the controllers restart". The `ready_gate` restart of `arm_controller` before the BT starts stays the start-up procedure (option a of the three offered: keep the restart / add antiwindup / other). The stow keyframe is unchanged; no gain, gate, tolerance or pass rule changes.

#### A5-P3 amendment 3 (2026-12-06, student decision "loosen the 'arm must be still' check before retract", written BEFORE the code change and BEFORE any run that uses it)

**Why (measured, context run p3a_try20, generated by the reviewer's `retract_rest.py` / `tcp_levers.py`):** before every LinearRetract the
Servo-silence gate's joints-at-rest check waited 0.65-0.99 s (12 of 12 cuts; the wrist, shaken by the shear, was the last joint in 11). The
per-joint limits (rotary 0.002 rad/s, lift 0.001 m/s, CANDIDATE, sized as "about 1 mm/s at the TCP for a 0.5 m reach") mean very different
TCP speeds through the real levers at the retract poses: lift 1.00, shoulder 0.91, elbow 0.58, **wrist 0.29 mm/s** (wrist lever 0.145 m).

**Change (CANDIDATE):** for a RETRACT only (MoveArm LINE goal with `line_length_m < 0`) the at-rest condition becomes
"TCP speed bound `sum_j lever_j * |qdot_j|` <= `retract_rest_tcp_speed_m_s` = 0.002 m/s", lever_j = |d TCP / d q_j| at the current joints
(the bound is never below the true TCP speed). Everything else of the gate is unchanged (Servo paused, 68 ms silence, fresh joint states,
gate timeout), and every other goal (transit, POSE/JOINTS/NAMED, approach line) keeps the per-joint 0.002 rad/s / 0.001 m/s check.
`retract_rest_tcp_speed_m_s` <= 0 restores the old check. Expected from p3a_try20 data: wait 0.13-0.30 s (median 0.195 s).

**Pass criteria of the live check (context run, safety_bypass as before):** (a) every retract gate passes, and each retract's gate time is
<= 0.35 s (the replay maximum 0.30 s + 0.05 s for logging/polling); (b) no START_STATE_INVALID / MoveGroup -17 / JTC abort on any retract;
(c) every non-retract goal's gate behaves as before (same limits); (d) nothing else changes: gains, 1.5 rad/s, 2.0 rad/s^2, goal 2 mm / 1 deg,
the 5 mm cut-path tolerance, the 15 s cut timeout. A failed criterion is reported as found, not fixed by moving a number.
*Amendment 3 result (context run p3a_try21, safety_bypass, headless; generated by `ros2_ws/tools/a5_sim/check_amend3.py`, output in
`amendment3_check_p3a_try21.txt`):* (a) PASS, (b) PASS, (c) unchanged, (d) 12/12 cut windows, no timeout. Context only (safety_bypass run),
not a Phase 3 result. The 0.002 m/s value stays CANDIDATE until the student approves it.

#### A5-P3 amendment 4 (2026-12-07, student go "continue phase 3 with the valid safety-on run", written BEFORE the first valid Phase 3 run)
**Platform (replaces the A5-P3 "Platform" sentence on the viewer and Groot2; the original text stays visible above).** Phase 3 runs are
**headless** (student 2026-12-06: "continue headless"): no MuJoCo viewer, no BT window, no camera window; nothing is rendered. Groot2 is not
attached; P3-a a4 (information only) is reported from the recorded tree (`bt_tree.xml` + `bt_events.jsonl`, replayable with
`tools/a5_sim/bt_live_view.py --replay`). Unchanged: one simulation at a time, thermal stop at a 10 s mean >= 105 C (amendment 1), NVIDIA only
if anything renders.
**Start-up procedure.** The `ready_gate` restart of `arm_controller` before the BT starts is the start-up procedure (Note 5 decision,
student 2026-12-06). It is not a fault and does not count against a1-a3.
**Run `p3_valid1` and what it counts for.** Launch `a5_sim.launch.py operator:=auto headless:=true` with the defaults
`safety_bypass=false`, `align_verify=true`, `aligner_mode=oneshot`, `octomap=false`, `seed=1`, `relay=true`; 3 areas, 12 target leaves
(the `mujoco_integrated` scenario). This one run is evaluated for **P3-a a1-a3** (a2 over the whole run, not only area 1) and **P3-c c1
and c2**. It does NOT count for P3-b (needs `octomap:=true`) or c3 (needs `aligner_mode:=servo`); those are separate runs with their own
names. A run with `safety_bypass=true` or `align_verify=false` in its event-log `meta` is never evaluated as a result (notes 3 and 4).
**Safe stops.** With safety on, `sim_operator auto` does NOT reset a SafeStop (no `--auto-reset`): a SafeStop leaves the tree waiting for the
operator until the run's time limit (40 min). Every SafeStop is an a2 FAIL and is reported with its `reason`; it is never reset by hand to
finish the row.
**Evidence and generation.** All verdicts are generated by `ros2_ws/tools/a5_sim/p3_report.py <run_dir>` (written before it reads any
p3_valid1 data) into `sim_results/a5/p3/<run>/results.json` and `SUMMARY.md`; no hand-typed numbers. Sources: `launch.log` (a1 process
start-up, ready gate, `SAFETY GUARD BYPASSED` count = 0), `bt_events.jsonl` (a2 tree states, SafeStop entries; c2 events of A5-T1),
`events.jsonl` (meta, validity, arm-commander goals and Servo gate records, cut results), `leaf_cut.events.jsonl` (c1 cut and collateral).
If a check's evidence is not in the logs, the check is reported **NOT EVALUATED** with the missing source named, never as a pass.
**Expected weak points (stated before the run, not rule changes).**
1. c2 `T_leaf <= 10 s` is expected to FAIL for most leaves: in the context run p3a_try21 the CutLeaf windows alone were 13.13-14.07 s, and
   `T_leaf` (A5-T1: jaws_through to jaws_through) also contains the previous leaf's retract and the re-scan. `T_leaf` may also exceed the
   15 s hard maximum although no CutLeaf timed out (the timeout bounds CutLeaf only); every such leaf is reported by name.
2. c2 `T_motor <= 4.0 s` is expected to MISS by design (A5-T1 weak point 1, typ 6.34 s).
3. The intermittent MoveGroup -27 on StepDown (context run p3a_try17, not seen since) may recur; with safety on it would end the run in SafeStop.
**Unchanged:** every pass rule and gate of A5-P3, A5-T1, A5-CV2 and A5-P2; gains; 1.5 rad/s, 2.0 rad/s^2; goal 2 mm / 1 deg; the 5 mm cut
path tolerance; the 15 s cut timeout; the CANDIDATE values (retract rest 0.002 m/s, K 3/s).

**Amendment 4 note (2026-12-07, BEFORE any p3_valid1 result; found by a dry run of `p3_report.py` on the context run p3a_try21).**
1. **c2 gates are empty in this scenario.** In the tomato-aisle scenario every leaf is a repositioning step under A5-T1: the first leaf of
   each side starts at `StationReady`, and the second leaf of each side is a band change (lift difference 0.12-0.16 m > 5 cm). So no leaf
   falls under the 10 s / 15 s / 4.0 s gates. `p3_report.py` reports these gates as **NOT EVALUATED (no gated leaf)**, never as PASS, and
   reports the repositioning leaves' `T_leaf` (they include scanning the bands between the two leaves of a side) and the CutLeaf windows
   against the tree's 15 s Timeout (A5-P2). Expected weak points 1 and 2 of amendment 4 therefore cannot be tested by this scenario.
   **Open for the student:** to evaluate the time gates, either a scenario with same-band leaves, or the band-change definition of the A5-T1
   open point (">= one band" instead of "more than 5 cm"). No gate or definition is changed here.
2. **a1 has two readings.** As written, 60 s counts from the launch; the launch starts the A5 stack at 2 x `stagger_s` = 60 s (laptop
   thermal, added after A5-P3 was written), so a1-as-written fails by design (p3a_try21: 62.5 s). `p3_report.py` reports both the as-written
   verdict and the verdict from the stack start; the second needs the student's approval to count.
3. **Chart mapping, Idle.** After `ReportRow` the tree waits at `WaitForOperatorAck(start_row)` for the next row; the mapping table of
   `migration_map.md` section 2 maps that wait to `Idle` ("end of the row, tree idle at WaitForOperatorAck"). `p3_report.py` maps it so; the
   first version mapped it to `OperatorAlign` (a generator bug, fixed before any p3_valid1 result, regression test `test_row_end_then_wait_is_idle`).

**Result p3_valid1 (2026-12-07, first valid Phase 3 run; generated: `sim_results/a5/p3/p3_valid1/SUMMARY.md`).** VALID (RTF 0.999, no thermal
stop, no process died). **a2 FAIL: the row never started** (the tree waited at `WaitForOperatorAck(start_row)` for the whole 40 min; 0
StationReady, 0 MoveArm goals, 0 cuts; a3, c1, c2 consequently NOT EVALUATED or FAIL as generated). a1 as written FAIL (62.6 s from launch),
a1 from stack start PASS (1.18 s). This verdict stays as recorded.
**Classification: bug, fixed.** The START ROW prompt is published once on `/bt/status` (std_msgs/String, volatile, reliable) at the tree's
first tick, 1.3 s after `bt_executor` started; the operator stand-in's subscription had not matched yet, so the only sample was lost and
`sim_operator auto` never acked. In the bypass context runs the same race was won by chance. Fix: `WaitForOperatorAck` re-sends the pending
prompt every 5 s while no ack has arrived (acks older than the node's start still never count); regression test
`OperatorAck.PromptIsRepeatedWhileWaiting`; `greenhouse_bt` tests 76/76. This also matters on the robot: an operator screen that connects
late would otherwise never see the prompt.
**Run hygiene (found in the same analysis, not the cause):** p3_valid1 mixed two builds of the same source (the Python nodes and
`greenhouse_interfaces` resolved from `~/Assem6_urdf/ros2_ws/install` through an inherited `AMENT_PREFIX_PATH`, `bt_executor` from the
worktree install). It cannot explain the lost prompt (`std_msgs/String` from ROS Humble in both builds; the Python-to-C++ direction,
`/safety/status`, worked). The run script now clears the inherited paths and sources only ROS Humble, `mujoco_ws` (local) and the worktree
install; the worktree install was rebuilt in that clean environment (its setup chain: humble, mujoco_ws, itself). Next run: `p3_valid2`,
same settings as amendment 4. No rule, gate or limit changes.

**p3_valid2 (2026-12-07): INVALID, setup error, repeated as p3_valid3; not a result.** With the clean run environment (p3_valid1 note) MuJoCo
could not load the `greenhouse.leaf_cut` engine plugin ("plugin greenhouse.leaf_cut not found"): the worktree had never built
`greenhouse_mujoco_plugins`, and every earlier worktree run (the context runs p3a_try* and p3_valid1) loaded the plugin built in
`~/Assem6_urdf/ros2_ws/install` through the inherited path. The simulation did not start, the controller spawner died and the ready gate
timed out (`bt_executor` never started). Fix: `greenhouse_mujoco_plugins` built in the worktree in the clean environment; the ament index now
resolves it from the worktree install. No rule, gate or limit changes.

**Result p3_valid3 (2026-12-07; generated: `sim_results/a5/p3/p3_valid3/SUMMARY.md`): first valid Phase 3 run with every safety guard
active that completed the row.** VALID (RTF 1.001 overall, 1.0 in each area; no thermal stop; no process died; stopped on request 20 s
after "row complete", 525 s after launch). Verdicts as generated: **a2 PASS** (6 StationReady, 0 SafeStop, 3 areas stowed, row complete),
**a3 PASS** (123 MoveArm goals, 123 JTC goals all inside a MoveArm goal, Servo paused before 100 % of goals, 0 halt violations, no octomap
ACM entry at the end), **chart conformance (A5-CV2) PASS** (0 bad states, 0 bad edges; base parked 3/3, stowed while driving 2/2, left
then right 3/3), **c1 PASS** (12 of 12 attempted and 12 of 12 targets cut, 0 collateral, 0 cuts closer than 26 mm to the stem, ACM
restored after all 12 strokes). **a1:** as written FAIL (63.2 s from launch, by design of the staggered start), from stack start PASS
(2.12 s): needs the student's decision (amendment 4 note 2). **c2:** gates NOT EVALUATED (no gated leaf in this scenario, amendment 4 note
1); reported: repositioning `T_leaf` median 28.05 s, max 29.37 s; CutLeaf windows median 13.61 s, **max 14.91 s (a1_L1) against the
tree's 15 s Timeout: margin 0.09 s** (reported, not a rule change; the context run p3a_try21 had max 14.07 s).
Correction of an earlier statement (handoff and student summary of 2026-12-06): a full row takes about 7.5 min of simulated time, not
about 25 min; the context runs lasted about 25 min because they idled after "row complete" until the run was stopped.
Not covered by this run: P3-b (OctoMap) and c3 (Servo alignment mode), per amendment 4.

#### A5-P3 amendment 5 (2026-12-07, student decision "1 yes", made AFTER the p3_valid3 result; original verdicts stay visible)
**a1 is measured from the start of the A5 stack**, i.e. the launch stage that starts it (`TimerAction` at 2 x `stagger_s`, the moment the
event logger starts): every server must answer within 60 s of that moment. Reason: the staggered start (laptop thermal, added after A5-P3 was
written) starts the stack 60 s after the launch, so the as-written reading (60 s from the launch) fails by design (amendment 4 note 2).
`p3_report.py` keeps reporting both readings; the verdict that counts is the stack-start reading. **Recorded verdicts are not re-labelled:**
p3_valid1 and p3_valid3 a1 as written FAIL (62.6 s, 63.2 s from launch) stay as generated; under this amendment their a1 verdict is PASS
(1.18 s, 2.12 s from the stack start). Nothing else changes.
**Student answer "2 b" on the c2 gates (recorded, not applied):** option (b) as offered ("count a one-band step as normal") would not make any
leaf of the aisle scenario a gated leaf, because the second leaf of every side is 2-3 bands (0.12-0.16 m) below the first and the first leaf
of a side always starts at StationReady. The reviewer framed the options wrongly; the question goes back to the student. No change to A5-T1.

### A5-T2 (2026-12-22, AFTER the ground-truth campaign, before any new run): the 10 s / 15 s limit is dropped
Student: "forget about the 15s limit I've set before for cutting a leaf", then "write the new rules accordingly".
- **Dropped:** the camera-included leaf at 10 s, hard maximum 15 s (A5-T, A5-T1, c2), and the 15 s cut timeout (A5-P2). The texts above stay as they were written.
- **New:** rule K7 of `sim_results/a5_camera/RULES.md`, amendment 5: median at most 30 s per cut leaf, no leaf over 60 s, timed over the `CutLeaf` attempt. The tree's cut timeout is 60 s (`bt_executor.yaml`).
- **Unchanged:** the 4 s gate on the motor-only part, A5-T1's definitions of T_leaf, T_cam and T_motor (T_leaf is reported), every accuracy and safety limit.
- **Old verdicts stay.** `p3_report.py --old-time-rule` grades a run of before this date again with the rule it was made under; without it the new rule applies.
