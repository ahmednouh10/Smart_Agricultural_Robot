# A5 close-range refinement and final approach: design note (Phase 1, DRAFT for the student)

Author: implementer S. Date: 2026-12-05. Branch `a5/servo`. Status: **design only. Nothing was simulated, built or launched. No file under `ros2_ws/src` was changed.**
This file is **generated** by `ros2_ws/tools/a5_analysis/render_note.py` from the template `docs/rnd/2026-12-05/drafts/servo/A5_REFINEMENT_DESIGN.tmpl.md` and the JSON files in `docs/rnd/2026-12-05/drafts/servo/analysis/`.
Do not edit numbers by hand: edit the scripts and run `python3 ros2_ws/tools/a5_analysis/run_all.py` (a few seconds, no GPU, no rendering).

Labels used for every number: **verified** (read from a repo file or a header, cited), **simulated here** (computed by my scripts from verified inputs), **inferred**, **ASSUMED** (no source yet; to measure), **CANDIDATE** (a proposed setting).
Terms: *TCP* = tool centre point, the point between the blade tips where the cut happens. *Pre-cut pose* = TCP 30 mm in front of the cut point along the approach axis. *Capture region* = how far the cut point may lie from the jaw plane and still be cut: half-width 2.39 mm (verified, `ros2_ws/sim_results/perception/jaw_capture.json`).
*JTC* = joint trajectory controller. *ACM* = MoveIt's allowed collision matrix. *Servo* = MoveIt Servo 2.5.10, the ROS 2 Humble package that turns Cartesian speed commands into joint commands.

## 0. Summary and recommendation

1. **Recommendation (hybrid): method (a), MoveIt Servo, aligns the TCP at the pre-cut pose, with method (b), one analytic-IK correction through `FollowJointTrajectory`, as the automatic fallback.** The student chose "Servo alignment" (Q3). The design below makes it safe: Servo runs only while the arm is otherwise idle, only at the pre-cut pose, with a latency-compensated slow P-law, and it is paused and confirmed silent before any action goal. If Servo cannot finish (halt status, timeout), the same refined target is corrected once by (b). Section 3 gives the criteria.
2. **Continuous servoing while the arm moves would hunt.** The loop delay without YOLO is 0.18 / 0.30 / 0.47 s (min / typ / max). At the stroke speed the target position is 3.7 mm stale, more than the 2.39 mm capture region. That is why the correction is done at rest at the pre-cut pose and the 30 mm stroke is blind (section 2).
3. **The final stroke is geometrically clean at 30 mm**: the cut point is visible, inside the field of view and deeper than the D405 70 mm floor (150 mm); open blades do not enter the 6 mm fit tube at 30 mm (section 1).
4. **Pilz LIN versus the M3d-cal joint-space stroke**: use M3d-cal when the Pilz acceleration ratio exceeds 0.9, which is about r > 0.507 m from the shoulder (sin(phi) below about 0.75) for pitch 0, and always when the lift limits the stroke (section 4).
5. **The 4 s motor-only gate cannot be met by this flow at the measured speeds.** The shear close (1.66 s) and the 30 mm stroke (1.26 s) alone take 2.91 s. The same-band motor-only leaf is about 6.3 s (5.8 to 7.6). The camera-included leaf is 8.4 s typical, 10.6 s at the max case: it fits 10 s only typically, and a 12 cm top-down band change (11.8 s) would not. This needs the student (questions Q-S2, Q-S5).
6. **The 1.5 mm exit threshold leaves only 0.11 mm of margin at sigma = 0.3 mm and fails at sigma = 0.5 mm** (margin -0.29 mm). Question Q-S4.

## 1. Geometry along the final 30 mm (script `a5_geometry_final30.py`, simulated here from the CAD)

Sources: `greenhouse_robot_body.xacro` (camera and TCP frames), blade STL meshes, `jaw_capture.json`, `docs/architecture/proposed_a5/d405_geometry.py` (pinhole model, 640 x 360, horizontal FOV 87 deg, minimum depth 70 mm, all verified).

- The camera sits 119.8 mm behind the TCP along the approach axis and 60.8 mm above it (the TCP is 60.8 mm below the camera axis). The y offset is 0.37 mm.
- So the cut point is **not in the middle of the image**. At the 30 mm pre-cut pose it is at depth 149.8 mm and image row 312 of 360 (margin to the bottom edge 48 px). At the cut pose the depth is 119.8 mm, row 345 (margin 15 px). It stays in the field of view for the whole stroke.
- Depth is always above the 70 mm floor (True), so the D405 blind zone never applies along the stroke. The minimum depth is 120 mm at the cut.
- Scale at 30 mm: 2.25 px/mm sideways. The capture half-width is 5.4 px there, 6.7 px at the cut. The capture interval across the jaw plane is [-1.79, 3.00] mm, not centred: the centre is offset by 0.61 mm. The aligner must aim at that centre, not at zero.
- Occlusion by the open blades (segment against triangle, ray from the camera to the cut point): none at 30 mm for lateral offsets up to 8 mm (0 rays blocked). At 20 mm and 10 mm the 8 mm offset is blocked by 2 and 3 rays; at the cut pose a 5 mm offset is blocked by 4 rays. **The cut point is hidden by the blades only inside the last 20 mm, so the camera cannot be used there.**
- Open blades (joint 0.1745 rad): the tip is 14.1 mm ahead of the TCP. They enter the 6 mm fit tube of `refit_local` at standoffs 20, 15 and 10 mm (dirty standoffs [10, 15, 20]) and are clean at 30 mm: the closest blade vertex is 15.9 mm from the tube axis. Mesh-vertex distance, so the true surface may be a little closer.
- **Consequence**: do the final alignment at 30 mm (clean fit, full view). After that the stroke is blind, so the arm accuracy (M3d-cal end error 0.181 mm, line deviation up to 1.5 mm, `T5_summary.csv`) is part of the error budget.
- Open item: the camera-to-blade extrinsic (hand-eye) is exact in the simulation. On the real robot an error of the same size as the capture region ruins the alignment. Not a CAD number; needs a measurement (question Q-S6).

## 2. Latency budget, and why continuous servoing while moving hunts (script `a5_latency_budget.py`)

### 2.1 Delay chain

| Item | min | typ | max | label |
|---|---|---|---|---|
| camera exposure + sensor + USB | 0.017 | 0.033 | 0.050 | ASSUMED (one 30 fps frame period); D405 latency not in the repo |
| aligned depth + colour handling on the laptop | 0.005 | 0.010 | 0.020 | ASSUMED |
| petiole refit_local() (depth only, 430 points) | - | 0.089 | 0.106 | MEASURED in this analysis (median / p95, synthetic cloud, laptop CPU) |
| DDS laptop -> Pi (CycloneDDS) | 0.002 | 0.005 | 0.030 | ASSUMED (LAN 2 ms ... Wi-Fi 30 ms); to measure on the real link |
| aligner publish timer (30 Hz) | 0.000 | 0.017 | 0.033 | ASSUMED design value |
| YOLO26-L inference (only when YOLO is run on the frame) | 0.057 | 0.057 | 0.057 | VERIFIED PERCEPTION_DESIGN.md A2: 57 ms |
| **measure chain without YOLO** | 0.095 | 0.154 | 0.267 | sum of the rows above (refit counted once at its typical time) |
| Servo publish period (waits for the next cycle) | 0.000 | 0.017 | 0.034 | VERIFIED moveit_servo share config: publish_period 0.034 |
| Servo Butterworth filter (butterworth_filter_coeff 1.5) | 0.020 | 0.040 | 0.060 | ASSUMED group delay of the 2nd-order low-pass at 29 Hz |
| JTC update tick (100 Hz) | 0.000 | 0.005 | 0.010 | VERIFIED controllers.yaml update_rate 100 |
| first trajectory segment (time_from_start = publish_period) | 0.017 | 0.034 | 0.034 | VERIFIED Servo composeJointTrajMessage (upstream humble) |
| serial link + ESP32 lead time (t_exec = now + 30 ms) | 0.031 | 0.031 | 0.031 | VERIFIED motors.yaml hardware.link.lead_time + 100 B at 921.6 kbaud |
| stepper + belt load mode (a quarter period of 15 ... 8 Hz) | 0.017 | 0.023 | 0.031 | INFERRED A_arm_control_optimization.md: shoulder ~8 Hz, elbow ~15 Hz |
| **actuation chain** | 0.085 | 0.150 | 0.200 | sum |
| **whole loop delay, no YOLO** | 0.180 | 0.304 | 0.467 | sum |

The fit time and its error were measured on a synthetic 5 mm petiole cloud (430 points, depth noise 0.3 mm, 61 deg across the jaw plane): median 89 ms, p95 106 ms, error std 0.10 mm along the optical axis and 0.03 mm in the image plane. This has no calibration error and no leaflets; real errors are larger. The YOLO run is not needed per frame at the standoff (depth-only refit, section 3).

### 2.2 Why servoing on a moving arm hunts

The camera result describes the target as it was one loop delay ago. If the arm moves, the commanded correction is computed for an old arm position.

| speed | label | stale error, uncompensated typ / max (mm) | compensated max (mm) | over the 2.39 mm capture? |
|---|---|---|---|---|
| 23.8 mm/s | stroke mean speed (measured in mujoco_integrated: 30 mm in about 1.26 s) | 3.67 / 6.35 | 0.48 | yes |
| 100.0 mm/s | Pilz LIN limit max_trans_vel | 15.42 / 26.68 | 2.00 | yes |
| 6.0 mm/s | alignment cap (CANDIDATE) | 0.93 / 1.60 | 0.12 | no |

At the stroke mean speed the staleness alone is 3.7 mm typical and 6.4 mm worst case, larger than the 2.39 mm capture region. Subtracting the arm motion since the image stamp (from `/joint_states` plus FK) leaves only the joint-state age (0 to 20 ms). That is the **latency compensation** used below.

### 2.3 Alignment loop at rest (simulated here; P-law, 4 mm start error, 10 Hz frames, sigma 0.3 mm, exit = 1.5 mm for 3 frames, 15 seeds)

| delay case | latency compensation | K (1/s) | exit time median (s) | overshoot median (mm) | max error after exit, p95 (mm) |
|---|---|---|---|---|---|
| typ | no | 1 | 1.312 | 0.00 | 0.77 |
| typ | no | 2 | 0.964 | 0.98 | 1.16 |
| typ | no | 4 | 0.884 | 2.44 | 2.62 |
| typ | no | 8 | 0.884 | 3.05 | 3.31 |
| typ | yes | 1 | 1.416 | 0.00 | 1.07 |
| typ | yes | 2 | 0.984 | 0.00 | 0.44 |
| typ | yes | 4 | 0.884 | 0.54 | 0.68 |
| typ | yes | 8 | 0.884 | 1.04 | 1.25 |
| max | no | 1 | 1.412 | 0.09 | 0.28 |
| max | no | 2 | 1.096 | 2.28 | 2.40 |
| max | no | 4 | 1.064 | 3.97 | 4.32 |
| max | no | 8 | 1.064 | 4.62 | 4.91 |
| max | yes | 1 | 1.556 | 0.00 | 0.89 |
| max | yes | 2 | 1.112 | 0.11 | 0.23 |
| max | yes | 4 | 1.056 | 0.99 | 1.02 |
| max | yes | 8 | 1.064 | 1.60 | 1.49 |

Reading: without compensation the loop overshoots 1 to 5 mm once K is 2/s or more, with a zero crossing (it hunts). With compensation K = 2/s has no overshoot and exits in about 1.0 s typical (K, speed cap and slew limit are CANDIDATE values in `servo_arm.yaml`). Higher K buys nothing: the exit time stays about 0.9 s because three frames at 10 Hz take 0.3 s.

### 2.4 Resolution and the firmware

- Smallest steps at the TCP: shoulder microstep 0.37 mm, elbow 0.24 mm, encoder count 0.29 mm and 0.18 mm, wrist servo dead band 0.62 mm (dead band ASSUMED, `motors.yaml` sim_plant). The lift step is 0.0025 mm. All are far below the 1.5 mm exit threshold.
- The firmware clamps each 10 ms set-point step to 1.1 times the acceleration limit and counts it in `clamp_count`. A speed step of more than about 2.2 mm/s sideways (tcp x) or 1.27 mm/s along the approach (tcp z) would hit that clamp at the worst manifest pose. The aligner therefore slews its speed command (100 mm/s^2 = 1 mm/s per tick) and caps it at 10 mm/s. The shoulder and elbow load modes (8 and 15 Hz, `motors.yaml`) ring by about 0.020 and 0.011 mm per mm/s of speed step, so a 10 mm/s stop would ring by up to 0.2 mm: stopping is also slewed.

## 3. Alignment method at the pre-cut pose

### 3.1 The two methods

**(a) MoveIt Servo 2.5.10** publishes position-only 1-point trajectories to `/arm_controller/joint_trajectory` at 29 Hz, shared with MoveIt. A node `standoff_aligner` on the Pi turns the refined target into twist commands in the TCP frame.
**(b) Stop-settle-look (Stage-2 `servo.py` law)**: stop, wait until the arm is still, take frames, compute the corrected pre-cut pose with the analytic IK, move there by one `FollowJointTrajectory` goal, look again.

### 3.2 Facts that decide the design (verified from the installed headers and upstream humble sources; upstream text is summarised by the fetch tool, not executed here)

1. **Ownership.** Humble's JTC does not preempt an active action goal when a topic trajectory arrives: the goal and its tolerance checks continue. So the arm can be commanded by two sources at once. Rule: Servo is paused and confirmed silent before any action goal (pass rule S4).
2. **stop_servo = pause.** In Humble `stop_servo` and `pause_servo` both only set `paused = true`, and `start_servo` does not unpause. A paused Servo does not publish. The diagram `05_cut_sequence.mmd` shows `start_servo`/`stop_servo` around the alignment: this note corrects it to "start once at bringup, then `unpause_servo` / `pause_servo`".
3. **A zero twist is not silence.** A non-stale zero twist keeps republishing hold positions. Pause, do not send zero.
4. **Position only.** `controllers.yaml` sets `allow_nonzero_velocity_at_trajectory_end: false`, and Humble JTC drops a topic trajectory whose last point has a velocity. So `publish_joint_velocities: false`. A position-only 1-point trajectory is interpolated by the JTC (velocity = delta q / delta t).
5. **Goal tolerances belong to action goals only**, so Servo is not checked against them; the JTC checks nothing for topic trajectories.
6. **Drift and control dimensions** (`change_drift_dimensions`, `change_control_dimensions`) act in the planning frame (`base_link`), not the command frame. This 4-DOF arm has x, y, z and pitch, and yaw is coupled. If the group's IK plugin supports the group, Servo uses the IK-plugin branch and the analytic 4-DOF IK keeps the pose exactly reachable without drift flags. **This is unverified; bench test S-V1.**
7. **Singularity scaling** uses the condition number of the 6 x 4 Jacobian (start slowing at 17, halt at 30). Computed at the pre-cut poses: at most 11.7 up to r = 0.55 m (pitch 0) and 11.5 at the manifest pitch of 60 deg. The thresholds are not reached for any manifest target (smallest |sin(phi)| at the pre-cut pose 0.76). Close to the stretched elbow (r = 0.5587 m) the number grows without bound: Servo then halts (status 2).
8. **Servo's collision check** against the OctoMap would see the petiole as an obstacle next to the TCP and halt the alignment. `check_collisions: false` is proposed and needs the student's approval (Q-S3); the aligner itself limits the correction to 6 mm.

### 3.3 Criteria

| criterion | (a) Servo, paused when not aligning | (b) stop-settle-look, one IK move per look |
|---|---|---|
| accuracy vs 2.39 mm | the loop closes on the camera error. Exit at 1.5 mm gives 0.11 mm margin at sigma 0.3 mm (simulated here). | the move ends inside the JTC goal tolerance (approved gate 2 mm), so a second look is needed to confirm; each look adds one settle. Inferred. |
| time | alignment about 1.0 s typ, 1.3 s max (simulated here) | at least settle 0.3 s + frame and fit 0.2 s + move about 0.5 s + a second look: about 2 s or more. Inferred. |
| complexity | one new node, pause/unpause rules, a Servo launch and a YAML; unverified IK-branch behaviour | reuses the proven analytic-IK plugin and FollowJointTrajectory path; no new real-time loop |
| JTC interaction | two sources on one JTC: must be paused and silent before any action goal; Humble does not preempt | only one source |
| singularity near 0.559 m | Servo's scaling slows and halts (status 1 and 2); the aligner returns SERVO_HALT | the analytic IK refuses points with sin(phi) below the plugin limit; the move is not attempted |
| approved gains and gates | untouched (position-only commands; same PIDs and limits) | untouched |

### 3.4 Recommendation

**Hybrid.** Implement (a) as the student asked, with these rules, and (b) as the fallback:

1. Servo is started once at bringup and stays **paused**. `AlignAtStandoff` unpauses it and pauses it again before returning (also on timeout, failure or cancel).
2. The aligner sends **lateral** speeds only (tcp x and y); the approach direction is not changed (the stroke owns it). The target stream comes from the laptop as a point in `base_link`, so error = target minus TCP now (latency compensation by construction).
3. Exit rule: lateral error at most 1.5 mm for 3 consecutive fresh frames. Details in section 8.
4. On SERVO_HALT, TIMEOUT or ARM_BUSY the BT calls the fallback (b): one analytic-IK correction through `FollowJointTrajectory`, then re-verify. After two failed attempts the leaf is blacklisted.
5. If the student prefers the smallest risk first, (b) alone can be built first: the interface in section 8 does not change.

## 4. The final 30 mm stroke (script `a5_stroke_singularity.py`, simulated here with the committed analytic IK and joint limits)

Order of operations, with the owner of the arm in each step:

1. `AlignAtStandoff` returns `aligned` and `servo_stopped = true` (Servo paused, silent for at least 2 periods = 68 ms).
2. BT `StopServo` guard (idempotent, cheap).
3. ACM: allow contact with the OctoMap for the shear links (call it O), so the planning scene does not reject the last 30 mm next to the petiole.
4. 30 mm stroke along the approach axis: **Pilz LIN** through `move_group`, or the **M3d-cal joint-space stroke** (the fallback, section 4.2).
5. Shear close (`GripperCommand`).
6. 30 mm retract along the same axis (same choice as step 4).
7. ACM restore. Then one verify frame.

### 4.1 Where Pilz LIN stops being feasible

Pilz LIN at the default Cartesian limits (0.1 m/s, 0.2 m/s^2, `pilz_cartesian_limits.yaml`) must stay inside the joint limits (1.5 rad/s, 2.0 rad/s^2; lift 0.04 m/s, 0.1 m/s^2). The acceleration ratio is the largest joint acceleration the straight line needs divided by the limit (above 1 the LIN fails). Pitch 0, targets swept over the reach:

| r from the shoulder (m) | distance to the outer singularity (mm) | sin(phi) | Pilz LIN accel ratio at 0.2 m/s^2 | at acceleration scaling 0.5 | limiting joint | M3d-cal stroke time (s) | 6x4 condition number at the pre-cut pose |
|---|---|---|---|---|---|---|---|
| 0.30 | 259 | -0.83 | 0.67 | 0.33 | shoulder_joint | 0.78 | 10.7 |
| 0.40 | 159 | -1.00 | 0.53 | 0.27 | elbow_joint | 0.70 | 10.7 |
| 0.45 | 109 | -0.97 | 0.63 | 0.31 | elbow_joint | 0.74 | 10.9 |
| 0.49 | 69 | -0.87 | 0.78 | 0.39 | elbow_joint | 0.84 | 11.1 |
| 0.53 | 29 | 0.62 | 1.06 | 0.53 | elbow_joint | 0.96 | 11.5 |
| 0.54 | 19 | 0.52 | 1.32 | 0.66 | elbow_joint | 1.08 | 11.6 |
| 0.55 | 9 | 0.36 | 1.92 | 0.96 | elbow_joint | 1.30 | 11.7 |

Check against the 30 recorded targets (`sim_results/singularity/results.json`, same formulas, other target directions, so differences of 10 to 30 percent are expected):

| target | r from the shoulder (m) | recorded accel ratio (results.json) | this analysis, nearest row | recorded LIN ok |
|---|---|---|---|---|
| 0 | 0.530 | 1.18 | 1.06 (row r = 0.53) | False |
| 5 | 0.519 | 0.95 | 1.06 (row r = 0.53) | True |
| 7 | 0.508 | 0.81 | 0.78 (row r = 0.49) | True |
| 8 | 0.491 | 0.67 | 0.78 (row r = 0.49) | True |
| 11 | 0.461 | 0.55 | 0.66 (row r = 0.46) | True |
| 12 | 0.530 | 1.07 | 1.06 (row r = 0.53) | False |
| 18 | 0.555 | 2.95 | 1.92 (row r = 0.55) | False |
| 20 | 0.528 | 1.11 | 1.06 (row r = 0.53) | False |
| 22 | 0.506 | 0.77 | 0.78 (row r = 0.49) | True |
| 25 | 0.522 | 1.00 | 1.06 (row r = 0.53) | True |
| 27 | 0.509 | 0.82 | 0.78 (row r = 0.49) | True |
| 28 | 0.508 | 0.80 | 0.78 (row r = 0.49) | True |

- The recorded failures start at r = 0.528 m (4 of 30 targets). My sweep crosses 0.9 at r = 0.507 m and 1.0 at r = 0.53 m.
- **Definition of "near the stretched elbow" (CANDIDATE):** the planner computes the acceleration ratio of the 30 mm line with the same formula before calling Pilz. Near = ratio above 0.9, about r above 0.51 m from the shoulder at pitch 0. It uses a computed number, not a reach threshold, because the limit depends on the pitch too.
- **At the manifest approach pitch (60 deg nose-down) the stroke is lift-limited**, not elbow-limited: the line needs 26 mm of lift, and the acceleration ratio is 1.73 at every reach with the default 0.2 m/s^2, so a default-limit LIN fails there. If Pilz scales only the Cartesian acceleration (ASSUMED, not verified; bench test S-V2), a scaling factor of 0.5 gives 0.87: it passes, with 13 percent margin. The measured 30 mm M3d-cal stroke takes 1.26 s, which is the time of the lift move (At the 60 deg nose-down approach the 30 mm stroke needs 26 mm of lift: 0.026 m at 0.04 m/s and 0.1 m/s^2 takes about 1.05 s, which is the measured 1.255 s).
- In the branch region around r = 0.50 to 0.52 m my sweep finds no valid line for the other IK branch (rows missing in the table); not investigated, no result is claimed there.

### 4.2 M3d-cal fallback

The M3d-cal stroke is the calibrated joint-space retime already used in the integrated mission (`mission.py line()`): 16 samples of analytic IK along the line, duration from the joint limits. Its measured end error is 0.181 mm and line deviation up to 1.5 mm (`T5_summary.csv`). Pilz LIN is kept only because the student's plan names it; the M3d-cal stroke has the better measured record.

### 4.3 Servo near the singularity

Servo's condition number at the pre-cut pose is at most 11.7 up to r = 0.55 m. No manifest target comes close. A leaf whose pre-cut pose has |sin(phi)| below a limit is refused by the refine service (reason BLIND_ZONE_OR_OUT_OF_FOV). The limit 0.3 is a CANDIDATE: the condition number is still 11.7 at sin(phi) = 0.36; Phase 2 reads the plugin's own limit.

## 5. Look pose, bands and lift time

- Lift time at 0.04 m/s and 0.1 m/s^2: 5 cm 1.65 s, 10 cm 2.90 s, 12 cm 3.40 s, 15 cm 4.15 s, 35 cm 9.15 s (simulated here, trapezoid).
- A 12 cm top-down band costs 3.40 s per band change, a 5 cm band 1.65 s: the tilted low look pose with 5 cm bands (the student's choice) saves 1.75 s per band change but needs more bands.
- Look-to-pre-cut move: the look pose is pulled back 0.10 m **horizontally** (ASSUMED look distance, camera depth about 250 mm). A pull-back along the 60 deg nose-down axis would need 87 mm of lift, about 2.6 s at 0.04 m/s, so it is avoided. The move takes 1.13 s (lower bound; a lift offset of up to 2.5 cm to the band centre does not change it, because the shoulder and elbow take longer).
- The look pose is shared by all leaves of a 5 cm band. The leaf height relative to the band centre is at most 2.5 cm.
- The integrated mission (stand-in perception) measured 9.2 s per leaf (8.7 to 10.0 s, 12 leaves; `mujoco_integrated/results.json`, verified).

## 6. Per-leaf time budget (script `a5_leaf_time_budget.py`)

Sources: phase times of 12 leaves from the integrated mission (verified); same-band transit of the random-30 planner model (verified, 21 OK rows, 3 excluded); alignment and camera items from section 2 (simulated here); ASSUMED items marked.

| item | min (s) | typ (s) | max (s) | boundary | label |
|---|---|---|---|---|---|
| motor: retract_30mm | 1.25 | 1.26 | 1.26 | retract 30 mm along the approach axis (same joint-space path as the stroke, measured 30 mm stroke) | verified (integrated sim) |
| motor: transit_to_look_pose_same_band | 0.50 | 1.05 | 2.16 | transit to the next leaf's look pose, same band (random-30 planner model, OK rows) | verified (planner model) |
| motor: look_to_precut | 1.13 | 1.13 | 1.15 | look pose to pre-cut pose (0.10 m horizontal pull-back, lower bound) | inferred (computed here; look pose ASSUMED) |
| motor: stroke_30mm | 1.25 | 1.26 | 1.26 | 30 mm stroke | verified (integrated sim) |
| motor: shear_close | 1.65 | 1.66 | 1.75 | shear close until the jaws are through | verified (integrated sim) |
| **motor-only total, same band** | **5.79** | **6.34** | **7.58** | gate 4.0 s | sum |
| camera: look_settle | 0.30 | 0.30 | 0.50 | arm still after the look move (SettlePose 0.3 s in the mission; max ASSUMED) | verified min/typ, ASSUMED max |
| camera: look_frame_yolo_fit | 0.15 | 0.21 | 0.42 | frame + depth + YOLO + petiole fit (latency chain with YOLO) | inferred (latency_budget.json), YOLO max ASSUMED |
| camera: align | 0.79 | 0.98 | 1.25 | RefineTargetAtStandoff: Servo alignment until aligned | simulated here (P-law, K = 2/s, compensated) |
| camera: verify | 0.50 | 0.55 | 0.87 | VerifyDetached frame: settle + frame + depth ROI | ASSUMED |
| **camera-only total** | **1.73** | **2.05** | **3.03** | | sum |
| **camera-included, same band** | **7.52** | **8.39** | **10.62** | gate 10 s, max 15 s | motor + camera |
| camera-included, band change of 5 cm | 9.17 | 10.04 | 12.27 | gate 10 s, max 15 s | adds the 5 cm lift time (upper bound, sum) |
| camera-included, band change of 12 cm | 10.92 | 11.79 | 14.02 | gate 10 s, max 15 s | adds the 12 cm lift time (upper bound, sum) |

Reading:
- **Motor-only**: the shear close alone is 1.66 s (the cut-cycle allowance was 0.4 s) and the stroke 1.26 s: together 2.91 s. That leaves 1.09 s for the retract, the transit and the look move, which together take 3.43 s here. The 4 s motor-only gate is missed by about 2.3 s (same band, typical).
- **Camera-included**: 7.5 / 8.4 / 10.6 s (min / typ / max, same band). The 10 s gate is met typically and exceeded in the max case; the 15 s hard maximum holds in all three cases only for the same band. A band change adds the lift time.
- Variants not computed here and left to the student: merge the retract into the transit move (saves up to 1.26 s); choose a smaller approach pitch (the stroke is lift-limited at 60 deg); raise the lift speed (not allowed: approved).

### 6.1 Measurement boundaries (S owns them; D assumed other wording in board entry D1; corrected here)

One BT event log with simulation or ROS time decides both budgets. Events:

| event | definition |
|---|---|
| `jaws_through(n)` | first sample after the close command with the right-blade joint below 0.02 rad (as `mission.py` does), or the `GripperCommand` result with `reached_goal` or `stalled`, for leaf n |
| `station_ready` | `HoldChassis` settled and the arm at the safe pose (first leaf of a station only) |
| `look_arrived` / `look_done` | arm at the look pose and still / last perception result (frame, YOLO, fits) returned |
| `align_start` / `align_end` | `AlignAtStandoff` goal accepted / result returned |
| `verify_start` / `verify_end` | `VerifyDetached` request sent / response returned |

- **T_leaf (camera-included, gate 10 s, hard maximum 15 s)** = `jaws_through(n)` minus `jaws_through(n-1)`. For the first leaf of a station: from `station_ready`. The retract of leaf n-1, the move to the look pose and the verify frame are **inside** T_leaf.
- **T_cam (camera-only)** = [`look_arrived`, `look_done`] + the same for a backup view (its move is motor time) + [`align_start`, `align_end`] + [`verify_start`, `verify_end`].
- **T_motor (gate 4.0 s)** = T_leaf minus T_cam = retract 30 mm + move to the look pose + look-to-pre-cut move + 30 mm stroke + shear close. D1 had no look-pose move in the motor part. The arm does travel there, so it counts as motor time.
- The 0.5 s look allowance of the old rule A5 is replaced by T_cam. Band changes (a leaf whose cut-point lift differs from the previous leaf's by more than 5 cm), unstow and side change are repositioning steps: reported with their times, outside both gates (as in A5 and A9).
- Both gates are per leaf, a maximum, not an average. Failing leaves are reported by name.

## 7. Behaviour of the other pieces (what this note changes in the proposal diagrams)

- `05_cut_sequence.mmd`: replace `start_servo`/`stop_servo` by `unpause_servo`/`pause_servo` (start once at bringup).
- Add the **silence confirmation** (section 8) before every `FollowJointTrajectory` goal and every `MoveGroup` execution.
- twist_mux is not needed for Servo: the aligner is the only Servo command source (D2 on the board: topic priorities are checked there).

## 8. Interface for the BT (proposal; B owns the package `greenhouse_interfaces`)

### 8.1 Look pose, backup view, verify: one quick service

`greenhouse_interfaces/srv/RefineCutPoint`, name `/perception/refine_cut_point` (quick: at most 1.5 s).

```
# request
string leaf_id
geometry_msgs/PoseStamped coarse_cut      # base_footprint; +x = petiole direction (same as /cut_targets)
uint8 mode                                # 0 CLOSEUP, 1 BACKUP, 2 VERIFY_DETACHED
float32 timeout_s                         # default 1.5
---
bool success
uint8 reason        # 0 OK, 1 NO_FRAME, 2 NOT_STATIONARY, 3 TF_FAILED, 4 WRONG_LEAF, 5 PETIOLE_NOT_FOUND, 6 LOW_CONFIDENCE,
                    # 7 WINDOW_OR_B8_VIOLATION, 8 BLIND_ZONE_OR_OUT_OF_FOV, 9 STILL_ATTACHED
geometry_msgs/PoseStamped cut_point       # base_footprint
float32 confidence
float32 expected_error_m
float32 clearance_m                       # rule B8: at least 0.026
float32 cam_depth_m                       # refused below 0.085 m (D405 floor 0.070 m + 15 mm margin, ASSUMED)
uint16 petiole_inliers
builtin_interfaces/Time frame_stamp
bool detached                             # VERIFY mode
string message
```

### 8.2 Alignment at the pre-cut pose: an action

`greenhouse_interfaces/action/AlignAtStandoff`, name `/standoff_aligner/align` (server on the Pi). The laptop streams the target as `/perception/petiole_target` (`geometry_msgs/PointStamped` in `base_link`), so the arm motion since the image is compensated by construction: error = target minus TCP now.

```
# goal
geometry_msgs/PoseStamped cut_point      # base_footprint, from the service result
float32 exit_tolerance_m                 # 0.0015
uint8 n_frames                           # 3
float32 timeout_s                        # 2.0
float32 max_total_correction_m           # 0.006
---
# result
bool aligned
uint8 reason     # 0 ALIGNED, 1 TIMEOUT, 2 TARGET_LOST, 3 CORRECTION_LIMIT, 4 SERVO_HALT (status 2/4/5), 5 CANCELED, 6 ARM_BUSY, 7 NO_SERVO
geometry_msgs/PoseStamped final_cut_point
float32 final_error_m
float32 duration_s
bool servo_stopped
---
# feedback
float32 error_x_m
float32 error_y_m                        # tcp lateral axes
float32 error_norm_m
uint8 frames_in_tolerance
float32 elapsed_s
float32 total_correction_m
int8 servo_status
bool target_visible
```

- **"aligned"** = lateral error norm (tcp x and y) at most 1.5 mm for 3 **consecutive fresh** frames (distinct image stamps, TCP speed at most 1 mm/s at the stamp, the three values within 0.6 mm of each other). The error along the approach is not part of aligned.
- **"Servo stopped" confirmation**, done by the server before it returns any result (also on cancel, timeout or failure): `pause_servo` returned success **and** no message on `/arm_controller/joint_trajectory` for at least 2 Servo periods (68 ms) **and** joint speeds near zero. `Result.servo_stopped` reports it. The BT `StopServo` guard before the next planned move stays.
- BT node: `StatefulActionNode`. `onStart` sends the goal, `onRunning` polls, `onHalted` cancels (the server pauses Servo; `onHalted` starts no motion). A failure leads to the fallback (b), then `RecoverRetract` and the blacklist.
- Timeouts: service 1.5 s, action 2.0 s (and a hard 3.0 s guard in the BT). The aligner never moves the TCP by more than 6 mm in total.
- The D405 floor is respected by construction: depth at the pre-cut pose is 150 mm and never below 120 mm.

## 9. Proposed pass rules (DRAFT)

Copied to `ros2_ws/sim_results/a5/RULES.md` only after the student approves them. All are fixed **before** any result; none is relaxed afterwards.

| rule | statement | gate | label |
|---|---|---|---|
| S1 | **Alignment accuracy.** True lateral error (across the jaw plane, simulation ground truth) at `align_end` is at most 1.5 mm for at least 95 % of leaves, and never more than 2.39 mm. | as written | CANDIDATE |
| S2 | **Alignment time.** `align_end` minus `align_start` at most 2.0 s for every leaf; the median is reported. | 2.0 s | CANDIDATE |
| S3 | **Cut success.** At the end of the 30 mm stroke the true TCP error to the cut point is at most 2.39 mm for every leaf, and the leaf detaches in its own shear. | as written | based on the capture region (verified) |
| S4 | **Ownership.** Zero overlaps of an active `FollowJointTrajectory` goal and an unpaused Servo; zero action goals sent before the silence confirmation (68 ms with no `joint_trajectory` message). | 0 violations | CANDIDATE |
| S5 | **Servo-stopped result.** `servo_stopped` is true in every result, including cancels and failures. | 100 % | CANDIDATE |
| S6 | **Stroke selection.** The acceleration ratio is computed for every leaf; ratio above 0.9 uses the M3d-cal stroke; zero Pilz failures caused by limits. | 0 | CANDIDATE |
| S7 | **Approved gains and limits.** Arm PIDs unchanged; joint speed at most 1.5 rad/s and acceleration at most 2.0 rad/s^2 (from `/joint_states`); `clamp_count` increase during alignment is 0. | 0 | approved gates |
| S8 | **Singularity.** No motion while Servo status is 2; leaves with Servo status 1 or 2 during alignment are reported by name and use the fallback. | reported | CANDIDATE |
| S9 | **Depth floor.** No frame used with depth below 70 mm; the refine service answers within 1.5 s. | 0 violations | verified floor |
| S10 | **Time, motor-only.** T_motor at most 4.0 s per leaf (section 6.1 boundaries), same-band leaves; band changes, unstow and side change are reported with times, outside the gate. | 4.0 s | student decision Q4 |
| S11 | **Time, camera-included.** T_leaf at most 10 s per leaf, hard maximum 15 s. | 10 s / 15 s | student decision Q4 |
| S12 | **Sensitivity (reported, not gated).** Repeat with a camera-to-blade offset of 0.5 mm and 1.0 mm injected, and with depth noise 0.5 mm; report the cut rate. | reported | ASSUMED sizes |

Expected before any run (not rule changes): S10 fails as in section 6; S11 is met typically; the 1.5 mm exit threshold is tight at sigma 0.3 mm and fails at 0.5 mm (section 0, point 6).

## 10. Questions for the student

- **Q-S1.** Hybrid recommendation (Servo with automatic one-shot IK fallback): approved? Or build fallback (b) first and Servo later?
- **Q-S2.** The 4 s motor-only gate is missed by about 2.3 s because the shear close and the 30 mm stroke take 2.9 s. Options: (i) keep 4 s and report all misses; (ii) apply 4 s only to transit + stroke + shear (no retract, no look move); (iii) lower the approach pitch below 60 deg, which cuts the lift motion of the stroke (changes the CAD-fixed cut geometry, so not done here). Which?
- **Q-S3.** Servo `check_collisions: false` during alignment (the OctoMap sees the petiole as an obstacle). Approved?
- **Q-S4.** The exit threshold of 1.5 mm leaves 0.11 mm of margin at sigma 0.3 mm. Keep it, or tighten to 1.2 mm with 4 frames (about 0.1 s longer)?
- **Q-S5.** The camera-included gate: should the time of the retract and the move to the next look pose count in T_leaf? (Here yes: it is the time between two cuts.)
- **Q-S6.** Who measures the camera-to-blade extrinsic (hand-eye) on the real robot before trust is placed in the 0.1 mm numbers?
- **Q-S7.** Is a 5 cm band (look-pose reuse) acceptable if it needs more band changes at 1.65 s each, against 12 cm top-down at 3.40 s?

## 11. Assumptions, risks and open items

- ASSUMED: camera and DDS latencies, the YOLO time on the real link, the wrist servo dead band, the 0.10 m look distance, the 85 mm refusal depth, the settle time of the real arm.
- Servo IK-plugin branch with the analytic 4-DOF IK is **unverified**; bench test S-V1 must show no drift flags are needed.
- Pilz LIN near the stretched elbow and at the 60 deg pitch fails on limits (section 4); the M3d-cal stroke is the safe default.
- The upstream Humble sources were read through a summarising fetch tool, not compiled or run. The installed headers (`/opt/ros/humble/include/moveit_servo`, `joint_trajectory_controller`) confirm the names and services.
- Open items for peers: B (BT) to adopt the interface of section 8; D (docs) to amend A5-T with the events of section 6.1; O (OctoMap) to confirm the ACM name for the shear links.

## 12. Files and how to reproduce

- Scripts: `ros2_ws/tools/a5_analysis/` (`_common.py`, `a5_geometry_final30.py`, `a5_latency_budget.py`, `a5_stroke_singularity.py`, `a5_leaf_time_budget.py`, `render_note.py`, `run_all.py`).
- Results: `docs/rnd/2026-12-05/drafts/servo/analysis/*.json`. Draft config: `docs/rnd/2026-12-05/drafts/servo/servo_arm.yaml`.
- Read-only sources: `INTERFACES.md`, `docs/architecture/proposed_a5/*`, `ros2_ws/sim_results/{perception,singularity,mujoco_integrated,mujoco_arm_tuned}`, branch `cut-cycle-dls` (`cycles_v2_single.csv`), `controllers.yaml`, `motors.yaml`, `joint_limits.yaml`, `pilz_cartesian_limits.yaml`, `tomato_aisle_manifest.json`.

## 13. Phase 2 as built (2026-12-05, branch `a5p2/servo`; code and unit tests only, no simulation)

Numbers in this section are generated: `drafts/servo/phase2/test_numbers.json` and `pytest_summary.json` (written by the tests and `ros2_ws/tools/a5_analysis/phase2_summary.py`). Pass rules: `docs/rnd/2026-12-05/PHASE2_TESTS_S.md` (written before the first run, one dated amendment A1).

**Files** (package `greenhouse_arm_commander`, owned by M; S added only these): `greenhouse_arm_commander/align_core.py` (pure logic), `servo_gate.py`, `standoff_aligner.py`, tests in `test/s_refinement/`; new `greenhouse_robot_moveit_config/config/servo_arm.yaml`.

- **servo_gate** (`ServoGate`, `SilenceTracker`): `confirm_silent(timeout)` = `pause_servo` answered success AND no `/arm_controller/joint_trajectory` message for 68 ms AND joints at rest; `unpause()`. Blocking calls for a worker thread of a MultiThreadedExecutor; the gate's own callbacks only store data.
- **standoff_aligner**, action `/standoff_aligner/align`, parameter `mode`: **`oneshot` (default, mode A)** computes the corrected pre-cut TCP position from the refined cut point (pitch held, lateral correction only, aim at the capture centre) and sends ONE `MoveArm` POSE goal, then verifies with fresh frames; **`servo` (mode B)** runs the P-law (3/s, 10 mm/s cap, slew 0.1 m/s^2, 0.5 mm dead band) into `/servo_node/delta_twist_cmds`. Every exit path pauses Servo and confirms it silent before the result.
- **Default = oneshot** because the student asked for it first and mode B has only been tested against a mock (bench S-V1, S-V2 open).

**Tests**: 51 run, 0 failed, 0 errors, 0 skipped (25 s).

| item | generated number |
|---|---|
| exit rule, noise sigma 0.3 mm, true error 0 mm: runs that exit within 10 frames | 0.998 |
| same, true error 1.0 mm / 1.2 mm | 0.592 / 0.157 |
| false accept at the capture edge (true error 2.39 mm) | 0.000 |
| exit at sigma 0.5 mm, true error 0 | 0.879 |
| closed loop, delay typ, K = 2/s (as first written): exits within 2.0 s of 20 | 12 (gate missed, amendment A1) |
| closed loop, delay typ, K = 3/s: within 2.0 s; median exit; max error at exit; max overshoot | 18; 1.62 s; 0.46 mm; 0.04 mm |
| closed loop, delay max, K = 3/s (reported): within 2.0 s; median exit | 16; 1.88 s |
| node in process, Servo mode, 4 mm start error (base_link stream): duration; true lateral error at the end | 1.94 s; 0.07 mm |

**Findings of Phase 2** (all from the runs above, none from a simulator):
1. The student's exit rule (4 frames, TCP below 1 mm/s over a 0.2 s window at each stamp) makes the 2.0 s alignment time rule (S2) tight: at the loop delay "max" only 16 of 20 runs exit in 2.0 s. A 3.0 s timeout would cover them; student decision.
2. The stillness limit needs a dead band in the P-law (added), otherwise 0.3 mm of noise keeps the arm above 1 mm/s.
3. `AlignAtStandoff.Result` lacks a reason for a failed one-shot move (requested on the board: `MOVE_FAILED = 8`, `message`); until then the literal 8 is returned.
4. Target frames from the laptop need clock sync with the Pi (stamps are used to look up the TCP pose at the image time); open item for the real link.
5. The sign of the 0.61 mm aim offset along tcp y comes from `jaw_capture.json` and must be checked on the bench.
