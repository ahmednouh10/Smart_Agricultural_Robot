# Integrated mission in MuJoCo: run `aisle3`

Rules: `RULES.md` (fixed before the runs). Mission: `tools/mujoco_mission/mission.py`; scoring: `tools/mujoco_mission/analyze.py`. Sim time 272.39 s, wall 272.4 s, RTF 1.0.

| Check | Result |
|---|---|
| C1 flow-chart conformance | PASS (bad states 0, bad edges 0) |
| C2 per-target success | PASS: 12/12 cut, 0 blacklisted, 0 skipped (unreachable), collateral 0 |
| C3 stop accuracy | PASS |
| C4 mission completion | PASS (3/3 areas) |
| C5 recording (≥ 60 Hz, gaps ≤ 50 ms, coverage) | PASS: 100.0 Hz, max gap 0.01 s |

## Per area

| Area | drive [s] | stop err along / lat [mm], yaw [°] | odom − gt [mm] | base drift while parked [mm] | attempted | cut | skipped | mean cycle / leaf [s] |
|---|---|---|---|---|---|---|---|---|
| 1 | OperatorAlign | 5.52 / 0.15, 0.012 | [5.34, -0.95] | 0.934 | 4 | 4 | 0 | 9.05 |
| 2 | 10.0 | 5.49 / 0.18, 0.01 | [12.38, -4.95] | 0.924 | 4 | 4 | 0 | 9.24 |
| 3 | 10.1 | 5.45 / 0.19, 0.009 | [19.43, -12.04] | 0.929 | 4 | 4 | 0 | 9.52 |

## Per target

| Target | area | side | result | t detach [s] | drop in 5 s [m] | goals OK | cycle [s] |
|---|---|---|---|---|---|---|---|
| a1_L2 | 1 | left | cut | 33.46000000001272 | 0.5753 | True | 8.838 |
| a1_L1 | 1 | left | cut | 42.80999999999093 | 0.3062 | True | 9.137 |
| a1_R2 | 1 | right | cut | 66.8399999999551 | 0.4535 | True | 8.888 |
| a1_R1 | 1 | right | cut | 76.3500000000005 | 0.4331 | True | 9.339 |
| a2_L2 | 2 | left | cut | 123.4300000002253 | 0.5678 | True | 8.683 |
| a2_L1 | 2 | left | cut | 133.05000000027124 | 0.2871 | True | 9.441 |
| a2_R2 | 2 | right | cut | 157.75000000038918 | 0.4415 | True | 9.192 |
| a2_R1 | 2 | right | cut | 167.58000000043612 | 0.2953 | True | 9.642 |
| a3_L2 | 3 | left | cut | 215.09000000066297 | 0.4585 | True | 9.089 |
| a3_L1 | 3 | left | cut | 225.25000000071148 | 0.2756 | True | 9.992 |
| a3_R2 | 3 | right | cut | 249.85000000082894 | 0.5803 | True | 8.942 |
| a3_R1 | 3 | right | cut | 260.0800000007618 | 0.2665 | True | 10.042 |

## Moments for the video (sim time = recording column 0)

| kind | t0 [s] | t1 [s] | what |
|---|---|---|---|
| driving | 7.35 | 15.2 | OperatorAlign to area 1 |
| area_parked | 17.73 | 95.31 | area 1: HoldChassis to StowArm end |
| cut | 27.67 | 36.51 | a1_L2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 33.46 | 34.34 | a1_L2: weld released to leaf at rest height |
| cut | 36.71 | 45.85 | a1_L1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 42.81 | 43.05 | a1_L1: weld released to leaf at rest height |
| cut | 61.04 | 69.93 | a1_R2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 66.84 | 67.14 | a1_R2: weld released to leaf at rest height |
| cut | 70.13 | 79.47 | a1_R1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 76.35 | 77.08 | a1_R1: weld released to leaf at rest height |
| driving | 95.31 | 105.32 | DriveSegment to area 2 |
| area_parked | 107.86 | 186.53 | area 2: HoldChassis to StowArm end |
| cut | 117.78 | 126.47 | a2_L2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 123.43 | 126.97 | a2_L2: weld released to leaf at rest height |
| cut | 126.67 | 136.11 | a2_L1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 133.05 | 133.29 | a2_L1: weld released to leaf at rest height |
| cut | 151.65 | 160.84 | a2_R2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 157.75 | 158.05 | a2_R2: weld released to leaf at rest height |
| cut | 161.04 | 170.68 | a2_R1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 167.58 | 167.82 | a2_R1: weld released to leaf at rest height |
| driving | 186.53 | 196.58 | DriveSegment to area 3 |
| area_parked | 199.11 | 279.73 | area 3: HoldChassis to StowArm end |
| cut | 209.03 | 218.12 | a3_L2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 215.09 | 215.39 | a3_L2: weld released to leaf at rest height |
| cut | 218.32 | 228.31 | a3_L1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 225.25 | 225.49 | a3_L1: weld released to leaf at rest height |
| cut | 244.00 | 252.95 | a3_R2: MoveToPreCut to RetractToSafe end |
| leaf_fall | 249.85 | 250.56 | a3_R2: weld released to leaf at rest height |
| cut | 253.15 | 263.19 | a3_R1: MoveToPreCut to RetractToSafe end |
| leaf_fall | 260.08 | 260.31 | a3_R1: weld released to leaf at rest height |

## Flow-state timeline (sim time)

```
    7.346  OperatorAlign            {"detail": "stand-in: scripted drive from the start pose to the area-1 stop pose"}
   15.196  StartRow                 
   15.196  Preflight                {"result": "PASS", "checks": "5 controllers active, clock running, manifest loaded"}
   15.196  HomeArm                  {"detail": "stand-in: sim encoders are absolute (no hard-stop homing); arm moved to stow"}
   15.248  HoldChassis              {"area": 1}
   17.727  OrientArmToRow           {"side": "LEFT"}
   21.703  MoveToLevel              {"level_index": 0, "lift": 0.2}
   27.167  SettlePose               
   27.469  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   27.672  MoveToPreCut             {"target": "a1_L2"}
   30.383  RefineTargetAtStandoff   {"target": "a1_L2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
   30.585  CartesianApproach        {"target": "a1_L2", "length_m": 0.03}
   31.842  ActuateShear             {"target": "a1_L2"}
   33.596  RetractToSafe            {"target": "a1_L2"}
   36.510  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   36.714  MoveToPreCut             {"target": "a1_L1"}
   39.824  RefineTargetAtStandoff   {"target": "a1_L1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
   40.026  CartesianApproach        {"target": "a1_L1", "length_m": 0.03}
   41.281  ActuateShear             {"target": "a1_L1"}
   42.937  RetractToSafe            {"target": "a1_L1"}
   45.851  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   46.053  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
   46.054  LogWindowResult          {"level_index": 0, "cut": ["a1_L2", "a1_L1"], "blacklisted": []}
   46.054  StepUp                   {"level_index": 1, "lift": 0.35}
   51.966  SettlePose               
   52.267  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   52.467  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
   52.467  SideDone                 {"side": "LEFT"}
   52.467  OrientArmToRow           {"side": "RIGHT"}
   56.325  MoveToLevel              {"level_index": 0, "lift": 0.2}
   60.536  SettlePose               
   60.837  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   61.040  MoveToPreCut             {"target": "a1_R2"}
   63.854  RefineTargetAtStandoff   {"target": "a1_R2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
   64.055  CartesianApproach        {"target": "a1_R2", "length_m": 0.03}
   65.310  ActuateShear             {"target": "a1_R2"}
   66.964  RetractToSafe            {"target": "a1_R2"}
   69.928  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   70.129  MoveToPreCut             {"target": "a1_R1"}
   73.390  RefineTargetAtStandoff   {"target": "a1_R1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
   73.591  CartesianApproach        {"target": "a1_R1", "length_m": 0.03}
   74.847  ActuateShear             {"target": "a1_R1"}
   76.501  RetractToSafe            {"target": "a1_R1"}
   79.468  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   79.671  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
   79.671  LogWindowResult          {"level_index": 0, "cut": ["a1_R2", "a1_R1"], "blacklisted": []}
   79.672  StepUp                   {"level_index": 1, "lift": 0.35}
   85.582  SettlePose               
   85.885  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
   86.086  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
   86.086  SideDone                 {"side": "RIGHT"}
   86.086  StowArm                  {"detail": "stow arm, close shear, release chassis hold"}
   95.307  RowEndReached            {"result": "No", "station_index": 0}
   95.307  DriveSegment             {"to_area": 2, "target": {"x": 3.16, "y": 0.0, "yaw": 0.0}}
  105.320  HoldChassis              {"area": 2}
  107.862  OrientArmToRow           {"side": "LEFT"}
  111.821  MoveToLevel              {"level_index": 0, "lift": 0.2}
  117.281  SettlePose               
  117.583  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  117.783  MoveToPreCut             {"target": "a2_L2"}
  120.392  RefineTargetAtStandoff   {"target": "a2_L2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  120.594  CartesianApproach        {"target": "a2_L2", "length_m": 0.03}
  121.849  ActuateShear             {"target": "a2_L2"}
  123.552  RetractToSafe            {"target": "a2_L2"}
  126.466  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  126.667  MoveToPreCut             {"target": "a2_L1"}
  130.079  RefineTargetAtStandoff   {"target": "a2_L1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  130.283  CartesianApproach        {"target": "a2_L1", "length_m": 0.03}
  131.539  ActuateShear             {"target": "a2_L1"}
  133.194  RetractToSafe            {"target": "a2_L1"}
  136.108  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  136.309  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
  136.309  LogWindowResult          {"level_index": 0, "cut": ["a2_L2", "a2_L1"], "blacklisted": []}
  136.309  StepUp                   {"level_index": 1, "lift": 0.35}
  142.572  SettlePose               
  142.874  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  143.074  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
  143.074  SideDone                 {"side": "LEFT"}
  143.075  OrientArmToRow           {"side": "RIGHT"}
  146.934  MoveToLevel              {"level_index": 0, "lift": 0.2}
  151.146  SettlePose               
  151.446  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  151.647  MoveToPreCut             {"target": "a2_R2"}
  154.759  RefineTargetAtStandoff   {"target": "a2_R2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  154.963  CartesianApproach        {"target": "a2_R2", "length_m": 0.03}
  156.218  ActuateShear             {"target": "a2_R2"}
  157.874  RetractToSafe            {"target": "a2_R2"}
  160.839  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  161.042  MoveToPreCut             {"target": "a2_R1"}
  164.605  RefineTargetAtStandoff   {"target": "a2_R1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  164.806  CartesianApproach        {"target": "a2_R1", "length_m": 0.03}
  166.062  ActuateShear             {"target": "a2_R1"}
  167.716  RetractToSafe            {"target": "a2_R1"}
  170.684  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  170.886  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
  170.887  LogWindowResult          {"level_index": 0, "cut": ["a2_R2", "a2_R1"], "blacklisted": []}
  170.887  StepUp                   {"level_index": 1, "lift": 0.35}
  176.799  SettlePose               
  177.101  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  177.305  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
  177.306  SideDone                 {"side": "RIGHT"}
  177.306  StowArm                  {"detail": "stow arm, close shear, release chassis hold"}
  186.527  RowEndReached            {"result": "No", "station_index": 1}
  186.527  DriveSegment             {"to_area": 3, "target": {"x": 4.965, "y": 0.0, "yaw": 0.0}}
  196.583  HoldChassis              {"area": 3}
  199.109  OrientArmToRow           {"side": "LEFT"}
  203.068  MoveToLevel              {"level_index": 0, "lift": 0.2}
  208.530  SettlePose               
  208.833  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  209.033  MoveToPreCut             {"target": "a3_L2"}
  212.042  RefineTargetAtStandoff   {"target": "a3_L2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  212.244  CartesianApproach        {"target": "a3_L2", "length_m": 0.03}
  213.501  ActuateShear             {"target": "a3_L2"}
  215.207  RetractToSafe            {"target": "a3_L2"}
  218.122  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  218.323  MoveToPreCut             {"target": "a3_L1"}
  222.285  RefineTargetAtStandoff   {"target": "a3_L1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  222.487  CartesianApproach        {"target": "a3_L1", "length_m": 0.03}
  223.742  ActuateShear             {"target": "a3_L1"}
  225.399  RetractToSafe            {"target": "a3_L1"}
  228.315  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  228.516  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
  228.517  LogWindowResult          {"level_index": 0, "cut": ["a3_L2", "a3_L1"], "blacklisted": []}
  228.517  StepUp                   {"level_index": 1, "lift": 0.35}
  234.930  SettlePose               
  235.232  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  235.432  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
  235.433  SideDone                 {"side": "LEFT"}
  235.433  OrientArmToRow           {"side": "RIGHT"}
  239.292  MoveToLevel              {"level_index": 0, "lift": 0.2}
  243.500  SettlePose               
  243.803  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  244.004  MoveToPreCut             {"target": "a3_R2"}
  246.864  RefineTargetAtStandoff   {"target": "a3_R2", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  247.068  CartesianApproach        {"target": "a3_R2", "length_m": 0.03}
  248.322  ActuateShear             {"target": "a3_R2"}
  249.980  RetractToSafe            {"target": "a3_R2"}
  252.946  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  253.148  MoveToPreCut             {"target": "a3_R1"}
  257.115  RefineTargetAtStandoff   {"target": "a3_R1", "source": "ground truth (manifest), stand-in for D405 re-detection"}
  257.315  CartesianApproach        {"target": "a3_R1", "length_m": 0.03}
  258.570  ActuateShear             {"target": "a3_R1"}
  260.223  RetractToSafe            {"target": "a3_R1"}
  263.190  InspectWindow            {"level_index": 0, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  263.393  TargetedSpray            {"detail": "SKIPPED (no spraying in this test)"}
  263.393  LogWindowResult          {"level_index": 0, "cut": ["a3_R2", "a3_R1"], "blacklisted": []}
  263.393  StepUp                   {"level_index": 1, "lift": 0.35}
  270.004  SettlePose               
  270.307  InspectWindow            {"level_index": 1, "source": "ground truth (manifest), stand-in for K-frame N-of-M"}
  270.507  LogWindowResult          {"level_index": 1, "cut": [], "blacklisted": []}
  270.508  SideDone                 {"side": "RIGHT"}
  270.508  StowArm                  {"detail": "stow arm, close shear, release chassis hold"}
  279.731  RowEndReached            {"result": "Yes", "station_index": 2}
  279.732  ReportRow                
  279.733  Idle                     
```

Idle gaps > 1.5 s (no base, arm or blade motion): [[15.52, 17.76], [105.65, 107.88], [196.9, 199.13]]

## Notes

**Run:** `aisle3` (2026-11-22) is the campaign run; earlier attempts `aisle1` (OrientArmToRow pose y = 0.22 m out of the
elbow limit → SafeStop at 16 s) and `aisle2` (stopped by hand: the camera plugin of mujoco_ros2_control auto-registered
the 16 offline-render cameras; fixed with `auto_register_cameras=false`, and a clock-stall watchdog added) did not
reach area 1's cuts. `dry_flat*` = flow dry runs on flat ground with a synthetic target list (not campaign runs).

**Flow mapping** (chart box / BT node → implementation in `tools/mujoco_mission/mission.py`):
OperatorAlign (stand-in, scripted drive) → StartRow → Preflight (sim checks) → HomeArm (absolute encoders; stow) →
per area: HoldChassis (|v| < 1 mm/s for 300 ms) → per side LEFT, RIGHT: OrientArmToRow → MoveToLevel(z_start 0.20) →
per level: SettlePose (300 ms) → InspectWindow (manifest ground truth, 0.2 s) → CutLeaf [MoveToPreCut (+ open shear) →
RefineTargetAtStandoff (ground truth) → CartesianApproach (30 mm line, analytic IK per sample, cut tolerances) →
ActuateShear (blade_controller close, wait until the jaws pass the petiole) → RetractToSafe (30 mm back, side safe pose,
open shear)] → InspectWindow … → TargetedSpray SKIPPED → LogWindowResult → StepUp (0.35) / SideDone → StowArm (stow,
close shear, release hold) → RowEndReached → DriveSegment (0.2 m/s, stop by distance) | ReportRow → Idle.
Levels: one window per side holds all targets (lift 0.10-0.28 m within ±0.15 m of 0.20 m); the 0.35 m window is
inspected and found clear, so StepUp and the "z at or above z_max" exit of the chart both occur. Top-down order inside
a window (manifest suggested_order: the jaws come from above).

**Shear model (RULES A2) in Track A:** past the closed stop 0.0050 rad (joint_states, 1 kHz) / 0.0026 rad (recording),
past the open stop 0.0025 rad, mimic violation ≤ 0.00011 rad: acceptance ≤ 0.01 rad met. Cut forces 20.15-20.45 N per
jaw (plugin events). Peak blade speed 6.60 rad/s for ~4 ms right after each petiole gives way (48 ms over all 12 cuts
above the 5.454 rad/s no-load spec): MuJoCo's `motor` has no back-EMF torque-speed line, so only the armature limits
this transient; the remaining 0.066 rad closes in 0.030 s (2.2 rad/s average), slower than the spec's 0.012 s.

**Idle gaps:** the three gaps listed above (2.2 s each, right after each stop) are HoldChassis settling: the base creeps
below 5 mm/s down to the 1 mm/s hold condition (RULES A1). Not trimmed; they are pure waiting and may be shortened in
the video (agent 3) if wanted. The recording also starts at sim t = 0: 0-7.35 s is simulation start-up (controllers
spawning, the arm sagging under gravity and being returned to stow) BEFORE the mission; the mission starts at 7.35 s.

**Odometry:** /odom drifts from ground truth by 5.3, 12.4 and 19.4 mm along-track at the three stops (wheel slip/rolling
radius); stopping used ground truth (RULES C3). A real robot stopping on wheel odometry would carry this error.

**Recording for the video:** `raw/aisle3.bin` (little-endian float64 rows [t, qpos(192), eq_active(16)], 100 Hz sim
time, 28 209 rows, t = 0-282.08 s), `raw/aisle3.header.json` (joint names + qpos addresses, equality names, leaf ids),
`raw/aisle3.mjcf.xml` (exact model loaded), `raw/aisle3.events.jsonl` (cut events). Replay:
`~/venvs/mujoco4/bin/python tools/tomato_aisle/replay.py --record sim_results/mujoco_integrated/raw/aisle3 --camera <name> --mp4 out.mp4`.
ROS-side traces: `raw/aisle3_ros.npz` (joint states 500 Hz, ground truth 100 Hz, odom, cmd_vel), `raw/aisle3_leaves.npz`,
`raw/aisle3_mission.json` (state log, goals, per-target records).
