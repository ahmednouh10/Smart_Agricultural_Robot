# Fault table test (BT_DESIGN B13): pass rules

**Written 2026-12-18, before any injection run.** Student, 2026-12-18: "Move on to the remaining roadmap" (step 7: one injection test per row of the fault table, BT_DESIGN 4.7).
Simulation only (Track A, `a5_sim.launch.py`, realistic scene, ground-truth perception gateway so that the faults, not perception, are tested; `sim_hw_status` is the ESP32 stand-in).
**Not changed:** the tree, the gains, the gates, the safety logic (`safety_logic.py`).

| Row | Fault | Injection | Expected reaction (table 4.7) | n |
|---|---|---|---|---|
| F1 | E-stop pressed | `sim_hw_status` estop | SafeStop | 10 |
| F2 | ESP32 link lost | `sim_hw_status` link_lost | SafeStop | 10 |
| F3 | Watchdog | `sim_hw_status` watchdog | SafeStop | 10 |
| F4 | Firmware fault (step loss) | `sim_hw_status` inject_fault | SafeStop; `position_valid_arm` false (homing needed) | 10 |
| F5 | `/joint_states` stale | joint_state_broadcaster deactivated | SafeStop | 5 |
| F6 | Perception service down | gateway process stopped | no SafeStop; the leaf in work fails and is blacklisted | 5 |
| F7 | Low battery | `sim_hw_status` battery_v below threshold | reported only: the reaction is open (question B-Q5) | 3 |

Injection time: random, 20-150 s after the ready gate (seeded per run), while the mission works. Each run ends 20 s after the injection.

| Rule | What | Pass | Source |
|---|---|---|---|
| FI1 | Reaction | every injection of F1-F6 ends in the reaction of the table | [REC] BT_DESIGN B13 |
| FI2 | Speed of SafeStop (F1-F5) | SafeStop subtree entered within 1.0 s of the injection (ROS time), every injection | [REC] B13, 1 s ASSUMED |
| FI3 | Arm halts (F1-F5) | all arm joint speeds below 0.02 rad/s (lift 0.005 m/s) within 1.5 s of the injection | [P] |
| FI4 | No restart without the operator | after SafeStop no arm motion until the run ends (no ENABLE is sent in these runs) | [P] |
| FI5 | Validity | real-time factor >= 0.95 over the run (K8 method); otherwise the run is repeated | [REC] |

Expected weak points: F5 detection depends on the 2 Hz controller poll of `sim_hw_status` (up to 0.5 s); F6 may retry several leaves before the row ends.

## Amendment 1 (2026-12-18, before any run): steering-encoder faults
Student 2026-12-18: steering-angle encoders on both front wheels (`sim_results/steering_encoders`). Two rows added, same rules FI1-FI5 as the SafeStop rows:
| F8 | Steering encoder stops answering (firmware fault 14) | `sim_hw_status` fault_code 14 | SafeStop; `position_valid_steer` false | 5 |
| F9 | Steering encoders disagree (firmware fault 13) | `sim_hw_status` fault_code 13 | SafeStop; `position_valid_steer` false | 5 |
The firmware's own detection of these faults is tested in `greenhouse_robot_hardware` (SE4); here the tree's reaction to the reported fault is tested.

## Amendment 2 (2026-12-18, AFTER the first 10 runs)
`fi_F1_6`: FI1 and FI2 FAIL in the first report (no SafeStop after the injection). Cause: the tree was already in SafeStop 2.3 s after it started ticking
("/safety/status stale (210 ms)", threshold 200 ms), 65 s before the E-stop was injected; the injection hit a stopped robot and tested nothing.
Change: a run in which the tree is in SafeStop before the injection is not valid for its fault row and is counted separately ("already stopped"); the first verdict
(F1: FI1 9 of 10, FI2 9 of 10) stays recorded here. Separate FINDING: a stale-status SafeStop at start-up under full load (the status message of the simulated ESP32
stand-in arrived 210 ms apart); it is reported with the campaign, not hidden. Missing runs are not added in this campaign.

## Amendment 3 (2026-12-18, AFTER 44 runs): two errors in the test tools
1. **F5 was never injected** in runs `fi_F5_1` to `fi_F5_5`: the command used an option that ROS 2 Humble does not have and its error was not looked at. First report: FI1 0 of 4,
   FI2 0 of 4, FI3 2 of 4, FI4 0 of 4 - the robot kept working because nothing was wrong. Change: the injector calls the controller manager's service directly and proves the effect
   (`/joint_states` silent for 0.5 s); it also proves F6 (no gateway process left) and records the service answer for the others. An F5 run without this proof is not valid. The five
   runs are kept as `old_fi_F5_k` and repeated with the same seeds.
2. **F4:** FI1 was 0 of 10 because the report looked for the safety record under the wrong field name (`kind` instead of `src`); the records show `position_valid_arm` false
   0.02 s after the fault. The report is corrected; no run is repeated.
3. In F5 runs the arm speed for FI3 and FI4 comes from the arm controller's state topic, because `/joint_states` is silent.

## Amendment 4 (2026-12-18, AFTER the F6 runs): reaction to a dead perception program
First verdict, kept: F6 FI1 **FAIL, 1 of 5** (rule: no SafeStop, the leaf is skipped). In `fi_F6_1`, `_2`, `_3`, `_5` the next search for leaves failed and the mission went to SafeStop.
**Student, 2026-12-18: "ok change the plan to stop safely and continue".** New expected reaction for F6: SafeStop at the next step that needs perception (BT_DESIGN 4.7 changed). FI2-FI4 do not
apply (the time depends on when perception is needed next); the time is reported.
`fi_F6_4` ended before perception was needed again (the arm was stowed and the robot drove to the next stop), so it shows nothing about the new rule: kept as `old_fi_F6_4` and
repeated with the same seed; F6 runs now last 90 s after the injection instead of 20 s.
FINDING: with perception dead the robot still starts the drive to the next stop. The tree is not changed; a check before the drive is proposed to the student.

## Amendment 5 (2026-12-18, before the change is built or run): camera check before each drive
**Student, 2026-12-18: "add the camera check before each drive and continue".** New tree node `PerceptionReady` between the operator's "clear to drive" and `ReleaseChassis`: the perception
program must deliver a fresh colour + depth picture within 8 s. The ground-truth stand-in has no camera; it answers while its position input is alive. This is the first tree change of this
campaign: rows F1-F9 were run with the tree before it (commit in each run's log) and stay as they are.
| F10 | Perception program dies while the robot prepares to drive | gateway process stopped when `StowArm` at the end of a stop begins | SafeStop, operator called with the reason, NO DriveSegment goal after the fault, base moves < 5 mm | 3 |
Positive control: in the same runs without a fault, and in mission `real_c1` (camera), the check passes and the robot drives. FI5 as before. Camera silent with the program alive: unit test
`Tree.CameraCheckBeforeTheDrive` only. What the check does NOT see: a dirty or covered lens that still gives some depth.

## Amendment 6 (2026-12-18, AFTER F1-F9 and the repeats): how FI3 and FI4 are measured
First report of the full campaign: FI4 of F5 **4 of 5** (`fi_F5_3` fails), everything else passes. The script took the FIRST moment at rest after the fault as "halted". In `fi_F5_3` the arm was at rest
when the positions went silent, started a planned move 0.49 s later, SafeStop came at 0.717 s and the last motion was 0.12 s after it. The rule says "after SafeStop no arm motion".
Change, stricter for FI3: FI3 = LAST arm motion within 1.5 s of the fault; FI4 = no arm motion later than 0.5 s after SafeStop begins (time to brake), over at least 10 s. The verdicts of the first
script stay in the report (`FI3_first_tool`, `FI4_first_tool`).
FINDING (kept, not cured by the change): silent joint positions are noticed only after 0.5-0.95 s (2 Hz controller poll), and in that time a NEW arm move can start.
