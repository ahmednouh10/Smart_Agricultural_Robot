# Integrated mission test in MuJoCo (tomato aisle): pass rules (fixed before the runs)

**Fixed:** 2026-11-22, BEFORE any mission run. Later changes are added as dated amendments (§8), labelled as made after
results were known.
**Task (student brief, 2026-11-22):** the robot performs the mission in the aisle exactly as the mission flow chart
(`docs/thesis_sections/figures/mission_flow.png`) and the behavior tree (`behavior_tree.png`; XML in
`docs/system_architecture_review.md` §4.2) state, simplified: no perception, no spraying.
**Setup:** Track A (mujoco_ros2_control, MuJoCo 4.0.1), `greenhouse_robot_mujoco/launch/mission_sim.launch.py`:
base (ackermann_steering_controller → differential_effort_controller, steering_mode nut), arm_controller (JTC, effort),
blade_controller (GripperActionController, effort); all gains APPROVED and unchanged (`controllers_effort.yaml`).
World: aisle-builder's tomato aisle (`generate_mjcf.py --world tomato_aisle`), leaves welded to the plants and released
by the `greenhouse.leaf_cut` engine plugin when both jaws press the petiole (contact force, no logic cut).
Mission: `ros2_ws/tools/mujoco_mission/mission.py`. ROS_DOMAIN_ID 67.

## 1. Stand-ins (where the real system would act)
| Chart / BT element | Stand-in in this test |
|---|---|
| Operator drives manually until aligned; presses ALIGNED + START ROW | scripted drive from the start pose to the area-1 stop pose (logged `OperatorAlign`, stand-in), then `StartRow` |
| Preflight (e-stop, links, battery, tank) | logged `Preflight` = PASS: controllers active, clock running, manifest loaded (no e-stop/battery model) |
| Home arm against hard stops | `HomeArm`: MuJoCo joint encoders are absolute, so homing = arm at the SRDF `home` keyframe within the goal tolerance, then move to `stow` |
| InspectWindow (K frames, N-of-M), RefineTargetAtStandoff (D405) | ground truth: the manifest target list, filtered to the window's height band; no dwell beyond the BT `SettlePose` 300 ms and a 0.2 s inspect dwell (≈ K = 5 frames at 30 fps) |
| Spray (SelectPesticide, AimSprayer, SprayDose) | skipped, logged `TargetedSpray: SKIPPED (no spraying in this test)` |
| SystemHealthy / SafeStop fault path | monitored (controller action failures, clock stall); never triggered intentionally |
| Drop leaf in catch tray | the shear has no holding function; the cut leaf falls to the ground |

## 2. C1 — flow-chart conformance
The mission writes every state transition with sim time to `state_log` (results.json). The check is automatic:
1. **Vocabulary:** every state name is a chart/BT state (table in `mission.py`, `ALLOWED`).
2. **Order:** every transition is an edge of the chart (`ALLOWED` table = the arrows of mission_flow.png); the top-level
   order is `OperatorAlign → StartRow → Preflight → HomeArm → [Station k: HoldChassis → (OrientArmToRow → MoveToLevel →
   {SettlePose → InspectWindow → (CutLeaf | Blacklist → InspectWindow)* → TargetedSpray(skipped) → LogWindowResult →
   StepUp}*) for LEFT then RIGHT → StowArm (+release hold) → RowEndReached? → DriveSegment]* → ReportRow → Idle`.
   CutLeaf = `MoveToPreCut → RefineTargetAtStandoff → CartesianApproach → ActuateShear → RetractToSafe`.
3. **Base parked:** from `HoldChassis` to `StowArm` of an area, ground-truth base displacement from the pose at
   HoldChassis ≤ 5 mm and yaw change ≤ 0.5° (5 mm = the cut-approach path tolerance budget, cut_tolerances.yaml). No
   /cmd_vel other than zero is published in that interval (checked from the mission's own command log).
4. **Stowed while driving:** during `OperatorAlign` and every `DriveSegment` the arm is at `stow` within the goal
   tolerance (2 mm / 1° per joint).
5. **Both sides:** every area runs LEFT then RIGHT (`OrientArmToRow side=LEFT` before `side=RIGHT`), even if a side
   has no target.
C1 PASS = 1-5 all hold.

## 3. C2 — per-target success
A target counts as **cut** when all hold:
- **detached:** its weld equality `leaf_weld_<id>` goes inactive (recording eq_active and the plugin's events.jsonl)
  during that target's `ActuateShear` (not before, not in another target's cut);
- **fell:** the leaf body centre drops ≥ 0.10 m below its welded height within 5 s of the detach;
- **goal tolerances met:** every arm goal of the cut (pre-cut, approach, retract) returns SUCCESSFUL from arm_controller,
  i.e. the controller's goal tolerances (2 mm lift, 1° revolute as configured) held at the goal; the approach goal also
  carries the cut path/goal tolerances of `cut_tolerances.yaml` (5 mm TCP path budget). Independent check from
  /joint_states at the end of the approach: |error| ≤ the cut goal tolerance on every joint.
A target is **skipped** (not attempted) only when it is unreachable from the actual (measured) stop pose: no analytic IK
solution within the joint limits for the cut or the pre-cut point with |sin φ| ≥ 0.1 (away from the elbow singularity).
The base is NOT moved to reach it (project rule). Skips are listed with the reason.
A target that is attempted and fails is **blacklisted** (chart: "Blacklist target, log reason, retract to safe pose").
**Collateral:** a leaf that is not the current target must not detach (count must be 0).
C2 PASS = cut / attempted ≥ 90 %, collateral = 0. Every per-target result is reported.

## 4. C3 — stop accuracy
Per area, at HoldChassis (base speed < 5 mm/s for 300 ms), ground-truth pose of base_footprint vs the manifest
`stop_pose`: along-track |Δx| ≤ 20 mm, lateral |Δy| ≤ 20 mm, |Δyaw| ≤ 2°. The arm targets are computed from the
MEASURED stop pose, so the stop error only needs to keep targets inside the reach margin; 20 mm is well inside it.
Stopping uses ground truth; odometry (/odom) error at the stop is reported alongside. Drive speed ≤ 0.3 m/s.

## 5. C4 — mission completion
PASS = the mission ends in `ReportRow → Idle` (no SafeStop, no abort), all manifest areas (≥ 3) processed in order,
both sides each, every reachable target attempted, C1 and C2 PASS.

## 6. C5 — real-time factor and recording
- RTF = sim time / wall time over the whole mission (OperatorAlign start to Idle), reported; informational, no gate
  except that the run must finish (RTF ≥ 0.05).
- Recording (leaf_cut plugin, `raw/<run>.bin` + header + exact MJCF): rate ≥ 60 Hz sim time, no gap > 50 ms, covering
  [mission start − 1 s, Idle + 1 s]. PASS required for the video.

## 7. Pacing (footage)
No commanded wait longer than needed: BT dwell values only (SettlePose 300 ms, HoldChassis 300 ms, inspect 0.2 s, shear
close/open by the gripper action result). Idle gaps (no base, arm or blade motion) > 1.5 s sim time are listed in
SUMMARY.md. The recording is not trimmed; if a gap is trimmed for the video, only pure waiting is cut, and it is listed.

## 8. Amendments
**A1 (2026-11-22, after three dry runs on the FLAT world with a synthetic target list, before any aisle run):**
HoldChassis waits for |v| < 1 mm/s for 300 ms instead of 5 mm/s. Reason: in the dry runs the base was still creeping at
~4 mm/s when the 5 mm/s condition was met and then rolled another 3.5-4.5 mm in the first 2 s of OrientArmToRow (arm
reactions moved it < 0.1 mm afterwards), which would have consumed the C1.3 5 mm budget with base motion that is part
of stopping, not of parking. The C1.3 limit (5 mm from the pose at the END of HoldChassis) is unchanged. Dry-run
results are not part of the campaign (raw/dry_flat*).

**A2 (2026-11-22, before any aisle run; model change approved by main/coordinator):** with `--shear effort`, the blade
joints get armature 1.8e-3 kg m² each (ASSUMED FT5835M reflected rotor inertia, `config/mujoco_model.yaml` shear:) and
stiff stops (solreflimit 0.002 1, solimplimit 0.99 0.9999 0.001); the mimic equality gets solref 0.004 1 / solimp
0.99 0.999 0.001 (aisle-builder, approved). Default models byte-identical (checked). Blade gains, the 1.566 N m limit
and the 20 N cut threshold unchanged. Evidence (`tools/mujoco_mission/blade_armature_check.py`, approved
blade_controller law emulated at 1 kHz, petiole stand-in = blade stop raised to 0.05 rad for 2 s then released):
| | free close 10° (98 %) | peak speed | past closed stop | past open stop | past closed after a cut | peak speed after a cut | mimic violation |
|---|---|---|---|---|---|---|---|
| BEFORE (armature 0, default stops) | 0.039 s | 8.71 rad/s | 0.0164 rad | 0.0163 rad | 0.507 rad | 43.6 rad/s | 0.0002 rad |
| AFTER | 0.086 s | 3.36 rad/s | 0.0009 rad | 0.0008 rad | 0.0034 rad | 5.22 rad/s | < 0.0001 rad |
Spec: FT5835M no-load 0.192 s/60° = 5.454 rad/s (10° in 0.032 s at full speed; the free close is slower because of the
approved p = 1 law, not of the armature: 0.039 s with armature 0). Acceptance (≤ 0.01 rad past a stop, speed ≤ spec)
met in the emulation; confirmed in Track A by C2 (cut at 20 N/jaw) and the blade trace (reported in SUMMARY.md).
