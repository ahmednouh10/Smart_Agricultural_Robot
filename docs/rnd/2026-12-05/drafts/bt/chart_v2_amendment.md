## Amendment A5-C2 (2026-12-05): chart v2, three new failure-path edge groups (written BEFORE any A5 run; student decision 11)

Status: text drafted by agent B for D to file in `ros2_ws/sim_results/a5/RULES.md`. It changes no earlier verdict. The original chart `ALLOWED`
(analysis of the old mission, checks C1.1 and C1.2) stays visible and is still used for the happy path.

**Why.** The behaviour tree has failure paths that the old 25-state chart does not have. A dry run of the Phase 1 tree (BT_DESIGN.md section 7,
`migration_map.md` section 5.2) found exactly these edges outside `ALLOWED`. Without this amendment a correct failure path would be scored as a
violation of C1.2.

**New allowed edges (state names of the old chart).**

| Group | New edges | Cause in the tree |
|---|---|---|
| E-a: blacklist continues the band loop | `Blacklist -> TargetedSpray`, `Blacklist -> LogWindowResult` | after `RecoverThenBlacklist` the trim loop ends for the band (no re-inspect after a blacklist), the sprayer stubs and the window log follow |
| E-b: retry of blacklisted leaves once, at the end of a station | `SideDone -> MoveToPreCut`, `SideDone -> StowArm`, `RetractToSafe -> StowArm`, `RetractToSafe -> MoveToPreCut` | `RetryBlacklistedOnce` runs after both sides, a retried leaf goes through `CutLeaf` again |
| E-c: restart after a safe stop | `SafeStop -> OperatorAlign` | after the operator reset the mission re-enters `WaitForOperatorAck(start_row)`, then homing (always, student decision 8) |

**Unchanged.** C1.3 (base parked between `HoldChassis` and `StowArm`: at most 5 mm and 0.5 deg, no non-zero `/cmd_vel`; read from the recorded
`/cmd_vel` because the tree keeps no command log), C1.4 (arm stowed during `OperatorAlign` and every `DriveSegment`, 2 mm / 1 deg), C1.5
(LEFT then RIGHT in every area).

**Vocabulary added for the tree event log (not new chart states).** `HomeArmIfNeeded`, `HomeSteeringIfNeeded`, `ClearOctomap`, `VerifyAcmClosed`,
`MoveToLookPose`, `CloseUpConfirm`, `MoveToBackupView`, `ScopedAllowOctomap`, `LinearRetract`, `VerifyDetached`, `RecoverRetract`,
`RequeueBlacklisted`, `HaltArmTrajectory`, `WaitForOperatorReset`. They are mapped to the nearest old state by `chart_map.yaml` (Phase 3) or ignored by C1.1/C1.2.

**Falsifiability.** A log in which two children of a `Sequence` are swapped, or in which a retract motion starts inside a halt, must FAIL
rule B6 (positive control, Phase 3 analysis script). Edges outside this table and outside `ALLOWED` still fail C1.2.

Labels: edge list = verified by the Phase 1 dry run (dummy nodes, scripted outcomes); the claim that the real tree produces no other edge = NOT yet verified (Phase 3).
