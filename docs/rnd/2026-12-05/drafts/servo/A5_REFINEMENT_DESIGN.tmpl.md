# A5 close-range refinement and final approach: design note (Phase 1, DRAFT for the student)

Author: implementer S. Date: 2026-12-05. Branch `a5/servo`. Status: **design only. Nothing was simulated, built or launched. No file under `ros2_ws/src` was changed.**
This file is **generated** by `ros2_ws/tools/a5_analysis/render_note.py` from the template `docs/rnd/2026-12-05/drafts/servo/A5_REFINEMENT_DESIGN.tmpl.md` and the JSON files in `docs/rnd/2026-12-05/drafts/servo/analysis/`.
Do not edit numbers by hand: edit the scripts and run `python3 ros2_ws/tools/a5_analysis/run_all.py` (a few seconds, no GPU, no rendering).

Labels used for every number: **verified** (read from a repo file or a header, cited), **simulated here** (computed by my scripts from verified inputs), **inferred**, **ASSUMED** (no source yet; to measure), **CANDIDATE** (a proposed setting).
Terms: *TCP* = tool centre point, the point between the blade tips where the cut happens. *Pre-cut pose* = TCP 30 mm in front of the cut point along the approach axis. *Capture region* = how far the cut point may lie from the jaw plane and still be cut: half-width {{G.capture.half_width_mm:.2f}} mm (verified, `ros2_ws/sim_results/perception/jaw_capture.json`).
*JTC* = joint trajectory controller. *ACM* = MoveIt's allowed collision matrix. *Servo* = MoveIt Servo 2.5.10, the ROS 2 Humble package that turns Cartesian speed commands into joint commands.

## 0. Summary and recommendation

1. **Recommendation (hybrid): method (a), MoveIt Servo, aligns the TCP at the pre-cut pose, with method (b), one analytic-IK correction through `FollowJointTrajectory`, as the automatic fallback.** The student chose "Servo alignment" (Q3). The design below makes it safe: Servo runs only while the arm is otherwise idle, only at the pre-cut pose, with a latency-compensated slow P-law, and it is paused and confirmed silent before any action goal. If Servo cannot finish (halt status, timeout), the same refined target is corrected once by (b). Section 3 gives the criteria.
2. **Continuous servoing while the arm moves would hunt.** The loop delay without YOLO is {{L.totals.loop_delay_no_yolo_s[0]:.2f}} / {{L.totals.loop_delay_no_yolo_s[1]:.2f}} / {{L.totals.loop_delay_no_yolo_s[2]:.2f}} s (min / typ / max). At the stroke speed the target position is {{L.moving[0].stale_err_uncompensated_mm_typ:.1f}} mm stale, more than the {{G.capture.half_width_mm:.2f}} mm capture region. That is why the correction is done at rest at the pre-cut pose and the 30 mm stroke is blind (section 2).
3. **The final stroke is geometrically clean at 30 mm**: the cut point is visible, inside the field of view and deeper than the D405 70 mm floor ({{G.rows[0].depth_mm:.0f}} mm); open blades do not enter the 6 mm fit tube at 30 mm (section 1).
4. **Pilz LIN versus the M3d-cal joint-space stroke**: use M3d-cal when the Pilz acceleration ratio exceeds 0.9, which is about r > {{S.sweeps.pitch_0_deg.summary.interp_r_acc_0p9:.3f}} m from the shoulder (sin(phi) below about 0.75) for pitch 0, and always when the lift limits the stroke (section 4).
5. **The 4 s motor-only gate cannot be met by this flow at the measured speeds.** The shear close ({{T.integrated_mission_phases_s.shear.median:.2f}} s) and the 30 mm stroke ({{T.integrated_mission_phases_s.stroke.median:.2f}} s) alone take {{T.stroke_plus_shear_s.typ:.2f}} s. The same-band motor-only leaf is about {{T.motor_only_total_same_band_s.typ:.1f}} s ({{T.motor_only_total_same_band_s.min:.1f}} to {{T.motor_only_total_same_band_s.max:.1f}}). The camera-included leaf is {{T.camera_included_total_same_band_s.typ:.1f}} s typical, {{T.camera_included_total_same_band_s.max:.1f}} s at the max case: it fits 10 s only typically, and a 12 cm top-down band change ({{T.camera_included_total_band_change_12cm_s.typ:.1f}} s) would not. This needs the student (questions Q-S2, Q-S5).
6. **The 1.5 mm exit threshold leaves only {{L.error_budget.rows[1].margin_mm:.2f}} mm of margin at sigma = 0.3 mm and fails at sigma = 0.5 mm** (margin {{L.error_budget.rows[2].margin_mm:.2f}} mm). Question Q-S4.

## 1. Geometry along the final 30 mm (script `a5_geometry_final30.py`, simulated here from the CAD)

Sources: `greenhouse_robot_body.xacro` (camera and TCP frames), blade STL meshes, `jaw_capture.json`, `docs/architecture/proposed_a5/d405_geometry.py` (pinhole model, 640 x 360, horizontal FOV 87 deg, minimum depth 70 mm, all verified).

- The camera sits {{G.tcp_ahead_of_camera_mm:.1f}} mm behind the TCP along the approach axis and {{G.tcp_below_camera_mm:.1f}} mm above it (the TCP is {{G.tcp_below_camera_mm:.1f}} mm below the camera axis). The y offset is {{G.tcp_y_minus_camera_y_mm:.2f}} mm.
- So the cut point is **not in the middle of the image**. At the 30 mm pre-cut pose it is at depth {{G.rows[0].depth_mm:.1f}} mm and image row {{G.rows[0].image_row:.0f}} of {{G.image.h}} (margin to the bottom edge {{G.rows[0].row_margin_to_bottom_px:.0f}} px). At the cut pose the depth is {{G.rows[3].depth_mm:.1f}} mm, row {{G.rows[3].image_row:.0f}} (margin {{G.rows[3].row_margin_to_bottom_px:.0f}} px). It stays in the field of view for the whole stroke.
- Depth is always above the 70 mm floor ({{G.summary.depth_above_70mm_all}}), so the D405 blind zone never applies along the stroke. The minimum depth is {{G.rows[3].depth_mm:.0f}} mm at the cut.
- Scale at 30 mm: {{G.rows[0].px_per_mm_lateral:.2f}} px/mm sideways. The capture half-width is {{G.rows[0].capture_halfwidth_px:.1f}} px there, {{G.rows[3].capture_halfwidth_px:.1f}} px at the cut. The capture interval across the jaw plane is [{{G.capture.interval_mm[0]:.2f}}, {{G.capture.interval_mm[1]:.2f}}] mm, not centred: the centre is offset by {{G.capture.centre_offset_mm:.2f}} mm. The aligner must aim at that centre, not at zero.
- Occlusion by the open blades (segment against triangle, ray from the camera to the cut point): none at 30 mm for lateral offsets up to 8 mm ({{G.rows[0].occluded['y=8.00']}} rays blocked). At 20 mm and 10 mm the 8 mm offset is blocked by {{G.rows[1].occluded['y=8.00']}} and {{G.rows[2].occluded['y=8.00']}} rays; at the cut pose a 5 mm offset is blocked by {{G.rows[3].occluded['y=5.00']}} rays. **The cut point is hidden by the blades only inside the last 20 mm, so the camera cannot be used there.**
- Open blades (joint 0.1745 rad): the tip is {{G.blade_open.tip_x_ahead_of_tcp_mm:.1f}} mm ahead of the TCP. They enter the 6 mm fit tube of `refit_local` at standoffs 20, 15 and 10 mm (dirty standoffs {{G.fit_tube_contamination.dirty_standoffs_mm}}) and are clean at 30 mm: the closest blade vertex is {{G.fit_tube_contamination.min_dist_at_30mm:.1f}} mm from the tube axis. Mesh-vertex distance, so the true surface may be a little closer.
- **Consequence**: do the final alignment at 30 mm (clean fit, full view). After that the stroke is blind, so the arm accuracy (M3d-cal end error {{L.error_budget.stroke_end_err_max_mm:.3f}} mm, line deviation up to {{L.error_budget.stroke_line_dev_max_mm:.1f}} mm, `T5_summary.csv`) is part of the error budget.
- Open item: the camera-to-blade extrinsic (hand-eye) is exact in the simulation. On the real robot an error of the same size as the capture region ruins the alignment. Not a CAD number; needs a measurement (question Q-S6).

## 2. Latency budget, and why continuous servoing while moving hunts (script `a5_latency_budget.py`)

### 2.1 Delay chain

{{tbl_delays()}}

The fit time and its error were measured on a synthetic 5 mm petiole cloud ({{L.delays.fit.n_points}} points, depth noise {{L.delays.fit.depth_noise_mm:.1f}} mm, 61 deg across the jaw plane): median {{L.delays.fit.time_ms_median:.0f}} ms, p95 {{L.delays.fit.time_ms_p95:.0f}} ms, error std {{L.delays.fit.err_std_mm_depth_and_image_plane[0]:.2f}} mm along the optical axis and {{L.delays.fit.err_std_mm_depth_and_image_plane[1]:.2f}} mm in the image plane. This has no calibration error and no leaflets; real errors are larger. The YOLO run is not needed per frame at the standoff (depth-only refit, section 3).

### 2.2 Why servoing on a moving arm hunts

The camera result describes the target as it was one loop delay ago. If the arm moves, the commanded correction is computed for an old arm position.

{{tbl_moving()}}

At the stroke mean speed the staleness alone is {{L.moving[0].stale_err_uncompensated_mm_typ:.1f}} mm typical and {{L.moving[0].stale_err_uncompensated_mm_max:.1f}} mm worst case, larger than the {{G.capture.half_width_mm:.2f}} mm capture region. Subtracting the arm motion since the image stamp (from `/joint_states` plus FK) leaves only the joint-state age (0 to 20 ms). That is the **latency compensation** used below.

### 2.3 Alignment loop at rest (simulated here; P-law, 4 mm start error, 10 Hz frames, sigma 0.3 mm, exit = 1.5 mm for 3 frames, 15 seeds)

{{tbl_loop()}}

Reading: without compensation the loop overshoots 1 to 5 mm once K is 2/s or more, with a zero crossing (it hunts). With compensation K = 2/s has no overshoot and exits in about {{T.camera_only_items_s.align.typ:.1f}} s typical (K, speed cap and slew limit are CANDIDATE values in `servo_arm.yaml`). Higher K buys nothing: the exit time stays about 0.9 s because three frames at 10 Hz take 0.3 s.

### 2.4 Resolution and the firmware

- Smallest steps at the TCP: shoulder microstep {{L.quantisation.shoulder_joint_microstep_at_tcp_mm:.2f}} mm, elbow {{L.quantisation.elbow_joint_microstep_at_tcp_mm:.2f}} mm, encoder count {{L.quantisation.shoulder_joint_encoder_count_at_tcp_mm:.2f}} mm and {{L.quantisation.elbow_joint_encoder_count_at_tcp_mm:.2f}} mm, wrist servo dead band {{L.quantisation.wrist_pitch.deadband_at_tcp_mm:.2f}} mm (dead band ASSUMED, `motors.yaml` sim_plant). The lift step is {{L.quantisation.lift_microstep_mm:.4f}} mm. All are far below the 1.5 mm exit threshold.
- The firmware clamps each 10 ms set-point step to 1.1 times the acceleration limit and counts it in `clamp_count`. A speed step of more than about {{L.servo_step_limits.tcp_x_min_limit_mm_s:.1f}} mm/s sideways (tcp x) or {{L.servo_step_limits.tcp_z_min_limit_mm_s:.2f}} mm/s along the approach (tcp z) would hit that clamp at the worst manifest pose. The aligner therefore slews its speed command (100 mm/s^2 = 1 mm/s per tick) and caps it at 10 mm/s. The shoulder and elbow load modes (8 and 15 Hz, `motors.yaml`) ring by about {{L.servo_step_limits.ring_amplitude_mm_per_mm_s['8']:.3f}} and {{L.servo_step_limits.ring_amplitude_mm_per_mm_s['15']:.3f}} mm per mm/s of speed step, so a 10 mm/s stop would ring by up to 0.2 mm: stopping is also slewed.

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
7. **Singularity scaling** uses the condition number of the 6 x 4 Jacobian (start slowing at {{S.servo_cond_defaults[0]:.0f}}, halt at {{S.servo_cond_defaults[1]:.0f}}). Computed at the pre-cut poses: at most {{S.sweeps.pitch_0_deg.summary.max_cond_pre:.1f}} up to r = 0.55 m (pitch 0) and {{S.sweeps.pitch_60_deg.summary.max_cond_pre:.1f}} at the manifest pitch of 60 deg. The thresholds are not reached for any manifest target (smallest |sin(phi)| at the pre-cut pose {{S.aisle_min_abs_sin_phi_precut:.2f}}). Close to the stretched elbow (r = 0.5587 m) the number grows without bound: Servo then halts (status 2).
8. **Servo's collision check** against the OctoMap would see the petiole as an obstacle next to the TCP and halt the alignment. `check_collisions: false` is proposed and needs the student's approval (Q-S3); the aligner itself limits the correction to 6 mm.

### 3.3 Criteria

| criterion | (a) Servo, paused when not aligning | (b) stop-settle-look, one IK move per look |
|---|---|---|
| accuracy vs {{G.capture.half_width_mm:.2f}} mm | the loop closes on the camera error. Exit at 1.5 mm gives {{L.error_budget.rows[1].margin_mm:.2f}} mm margin at sigma 0.3 mm (simulated here). | the move ends inside the JTC goal tolerance (approved gate 2 mm), so a second look is needed to confirm; each look adds one settle. Inferred. |
| time | alignment about {{T.camera_only_items_s.align.typ:.1f}} s typ, {{T.camera_only_items_s.align.max:.1f}} s max (simulated here) | at least settle {{T.camera_only_items_s.look_settle.typ:.1f}} s + frame and fit {{T.camera_only_items_s.look_frame_yolo_fit.typ:.1f}} s + move about 0.5 s + a second look: about 2 s or more. Inferred. |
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

Pilz LIN at the default Cartesian limits ({{S.pilz.max_trans_vel:.1f}} m/s, {{S.pilz.max_trans_acc:.1f}} m/s^2, `pilz_cartesian_limits.yaml`) must stay inside the joint limits (1.5 rad/s, 2.0 rad/s^2; lift 0.04 m/s, 0.1 m/s^2). The acceleration ratio is the largest joint acceleration the straight line needs divided by the limit (above 1 the LIN fails). Pitch 0, targets swept over the reach:

{{tbl_stroke()}}

Check against the 30 recorded targets (`sim_results/singularity/results.json`, same formulas, other target directions, so differences of 10 to 30 percent are expected):

{{tbl_check()}}

- The recorded failures start at r = {{S.recorded_threshold.first_failed_r:.3f}} m ({{S.recorded_threshold.n_lin_fail_M3}} of {{S.recorded_threshold.n_targets}} targets). My sweep crosses 0.9 at r = {{S.sweeps.pitch_0_deg.summary.interp_r_acc_0p9:.3f}} m and 1.0 at r = {{S.sweeps.pitch_0_deg.summary.first_r_pilz_acc_above_1.r:.2f}} m.
- **Definition of "near the stretched elbow" (CANDIDATE):** the planner computes the acceleration ratio of the 30 mm line with the same formula before calling Pilz. Near = ratio above 0.9, about r above {{S.sweeps.pitch_0_deg.summary.interp_r_acc_0p9:.2f}} m from the shoulder at pitch 0. It uses a computed number, not a reach threshold, because the limit depends on the pitch too.
- **At the manifest approach pitch (60 deg nose-down) the stroke is lift-limited**, not elbow-limited: the line needs {{T.lift_component_m.stroke_30mm * 1000:.0f}} mm of lift, and the acceleration ratio is {{S.sweeps.pitch_60_deg.summary.min_acc_ratio:.2f}} at every reach with the default 0.2 m/s^2, so a default-limit LIN fails there. If Pilz scales only the Cartesian acceleration (ASSUMED, not verified; bench test S-V2), a scaling factor of 0.5 gives {{S.sweeps.pitch_60_deg.summary.max_acc_ratio_scaling_0p5:.2f}}: it passes, with {{(1 - S.sweeps.pitch_60_deg.summary.max_acc_ratio_scaling_0p5) * 100:.0f}} percent margin. The measured 30 mm M3d-cal stroke takes {{T.integrated_mission_phases_s.stroke.median:.2f}} s, which is the time of the lift move ({{T.stroke_lift_limited_note}}).
- In the branch region around r = 0.50 to 0.52 m my sweep finds no valid line for the other IK branch (rows missing in the table); not investigated, no result is claimed there.

### 4.2 M3d-cal fallback

The M3d-cal stroke is the calibrated joint-space retime already used in the integrated mission (`mission.py line()`): 16 samples of analytic IK along the line, duration from the joint limits. Its measured end error is {{L.error_budget.stroke_end_err_max_mm:.3f}} mm and line deviation up to {{L.error_budget.stroke_line_dev_max_mm:.1f}} mm (`T5_summary.csv`). Pilz LIN is kept only because the student's plan names it; the M3d-cal stroke has the better measured record.

### 4.3 Servo near the singularity

Servo's condition number at the pre-cut pose is at most {{S.sweeps.pitch_0_deg.summary.max_cond_pre:.1f}} up to r = 0.55 m. No manifest target comes close. A leaf whose pre-cut pose has |sin(phi)| below a limit is refused by the refine service (reason BLIND_ZONE_OR_OUT_OF_FOV). The limit 0.3 is a CANDIDATE: the condition number is still {{S.sweeps.pitch_0_deg.rows[-1].cond6_pre:.1f}} at sin(phi) = {{S.sweeps.pitch_0_deg.rows[-1].sin_phi:.2f}}; Phase 2 reads the plugin's own limit.

## 5. Look pose, bands and lift time

- Lift time at 0.04 m/s and 0.1 m/s^2: 5 cm {{T.lift_time_s['5_cm']:.2f}} s, 10 cm {{T.lift_time_s['10_cm']:.2f}} s, 12 cm {{T.lift_time_s['12_cm']:.2f}} s, 15 cm {{T.lift_time_s['15_cm']:.2f}} s, 35 cm {{T.lift_time_s['35_cm']:.2f}} s (simulated here, trapezoid).
- A 12 cm top-down band costs {{T.lift_time_s['12_cm']:.2f}} s per band change, a 5 cm band {{T.lift_time_s['5_cm']:.2f}} s: the tilted low look pose with 5 cm bands (the student's choice) saves {{T.lift_time_s['12_cm'] - T.lift_time_s['5_cm']:.2f}} s per band change but needs more bands.
- Look-to-pre-cut move: the look pose is pulled back 0.10 m **horizontally** (ASSUMED look distance, camera depth about 250 mm). A pull-back along the 60 deg nose-down axis would need {{T.lift_component_m.look_back_along_axis * 1000:.0f}} mm of lift, about {{T.lift_time_s.look_back_along_axis_component:.1f}} s at 0.04 m/s, so it is avoided. The move takes {{T.look_to_precut_move_s.by_lift_offset_m['dz_0.0125'].median:.2f}} s (lower bound; a lift offset of up to 2.5 cm to the band centre does not change it, because the shoulder and elbow take longer).
- The look pose is shared by all leaves of a 5 cm band. The leaf height relative to the band centre is at most 2.5 cm.
- The integrated mission (stand-in perception) measured {{T.integrated_mission_leaf_cycle_s.median:.1f}} s per leaf ({{T.integrated_mission_leaf_cycle_s.min:.1f}} to {{T.integrated_mission_leaf_cycle_s.max:.1f}} s, {{T.integrated_mission_leaf_cycle_s.n}} leaves; `mujoco_integrated/results.json`, verified).

## 6. Per-leaf time budget (script `a5_leaf_time_budget.py`)

Sources: phase times of {{T.integrated_mission_n_leaves}} leaves from the integrated mission (verified); same-band transit of the random-30 planner model (verified, {{T.random30_cycle_moves.n}} OK rows, {{T.random30_cycle_moves.n_excluded_failed_or_over_time}} excluded); alignment and camera items from section 2 (simulated here); ASSUMED items marked.

{{tbl_budget()}}

Reading:
- **Motor-only**: the shear close alone is {{T.integrated_mission_phases_s.shear.median:.2f}} s (the cut-cycle allowance was 0.4 s) and the stroke {{T.integrated_mission_phases_s.stroke.median:.2f}} s: together {{T.stroke_plus_shear_s.typ:.2f}} s. That leaves {{4.0 - T.stroke_plus_shear_s.typ:.2f}} s for the retract, the transit and the look move, which together take {{T.motor_only_total_same_band_s.typ - T.stroke_plus_shear_s.typ:.2f}} s here. The 4 s motor-only gate is missed by about {{T.motor_only_total_same_band_s.typ - 4.0:.1f}} s (same band, typical).
- **Camera-included**: {{T.camera_included_total_same_band_s.min:.1f}} / {{T.camera_included_total_same_band_s.typ:.1f}} / {{T.camera_included_total_same_band_s.max:.1f}} s (min / typ / max, same band). The 10 s gate is met typically and exceeded in the max case; the 15 s hard maximum holds in all three cases only for the same band. A band change adds the lift time.
- Variants not computed here and left to the student: merge the retract into the transit move (saves up to {{T.motor_only_items_same_band_s.retract_30mm.typ:.2f}} s); choose a smaller approach pitch (the stroke is lift-limited at 60 deg); raise the lift speed (not allowed: approved).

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
- The D405 floor is respected by construction: depth at the pre-cut pose is {{G.rows[0].depth_mm:.0f}} mm and never below {{G.rows[3].depth_mm:.0f}} mm.

## 9. Proposed pass rules (DRAFT)

Copied to `ros2_ws/sim_results/a5/RULES.md` only after the student approves them. All are fixed **before** any result; none is relaxed afterwards.

| rule | statement | gate | label |
|---|---|---|---|
| S1 | **Alignment accuracy.** True lateral error (across the jaw plane, simulation ground truth) at `align_end` is at most 1.5 mm for at least 95 % of leaves, and never more than {{G.capture.half_width_mm:.2f}} mm. | as written | CANDIDATE |
| S2 | **Alignment time.** `align_end` minus `align_start` at most 2.0 s for every leaf; the median is reported. | 2.0 s | CANDIDATE |
| S3 | **Cut success.** At the end of the 30 mm stroke the true TCP error to the cut point is at most {{G.capture.half_width_mm:.2f}} mm for every leaf, and the leaf detaches in its own shear. | as written | based on the capture region (verified) |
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
- **Q-S2.** The 4 s motor-only gate is missed by about {{T.motor_only_total_same_band_s.typ - 4.0:.1f}} s because the shear close and the 30 mm stroke take {{T.stroke_plus_shear_s.typ:.1f}} s. Options: (i) keep 4 s and report all misses; (ii) apply 4 s only to transit + stroke + shear (no retract, no look move); (iii) lower the approach pitch below 60 deg, which cuts the lift motion of the stroke (changes the CAD-fixed cut geometry, so not done here). Which?
- **Q-S3.** Servo `check_collisions: false` during alignment (the OctoMap sees the petiole as an obstacle). Approved?
- **Q-S4.** The exit threshold of 1.5 mm leaves {{L.error_budget.rows[1].margin_mm:.2f}} mm of margin at sigma 0.3 mm. Keep it, or tighten to 1.2 mm with 4 frames (about 0.1 s longer)?
- **Q-S5.** The camera-included gate: should the time of the retract and the move to the next look pose count in T_leaf? (Here yes: it is the time between two cuts.)
- **Q-S6.** Who measures the camera-to-blade extrinsic (hand-eye) on the real robot before trust is placed in the 0.1 mm numbers?
- **Q-S7.** Is a 5 cm band (look-pose reuse) acceptable if it needs more band changes at {{T.lift_time_s['5_cm']:.2f}} s each, against 12 cm top-down at {{T.lift_time_s['12_cm']:.2f}} s?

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
- **standoff_aligner**, action `/standoff_aligner/align`, parameter `mode`: **`oneshot` (default, mode A)** computes the corrected pre-cut TCP position from the refined cut point (pitch held, lateral correction only, aim at the capture centre) and sends ONE `MoveArm` POSE goal, then verifies with fresh frames; **`servo` (mode B)** runs the P-law ({{N.P2_typ_K3.K_per_s:.0f}}/s, 10 mm/s cap, slew 0.1 m/s^2, 0.5 mm dead band) into `/servo_node/delta_twist_cmds`. Every exit path pauses Servo and confirms it silent before the result.
- **Default = oneshot** because the student asked for it first and mode B has only been tested against a mock (bench S-V1, S-V2 open).

**Tests**: {{PS.tests}} run, {{PS.failures}} failed, {{PS.errors}} errors, {{PS.skipped}} skipped ({{PS.time_s:.0f}} s).

| item | generated number |
|---|---|
| exit rule, noise sigma 0.3 mm, true error 0 mm: runs that exit within {{N.E6_noise_sigma_0p3mm.frames_available}} frames | {{N.E6_noise_sigma_0p3mm.exit_fraction_true_0mm:.3f}} |
| same, true error 1.0 mm / 1.2 mm | {{N.E6_noise_sigma_0p3mm.exit_fraction_true_1p0mm:.3f}} / {{N.E6_noise_sigma_0p3mm.exit_fraction_true_1p2mm:.3f}} |
| false accept at the capture edge (true error 2.39 mm) | {{N.E6_noise_sigma_0p3mm.false_accept_fraction_true_2p39mm:.3f}} |
| exit at sigma 0.5 mm, true error 0 | {{N.E6_sigma_sensitivity_true_0mm.sigma_0p5mm:.3f}} |
| closed loop, delay typ, K = 2/s (as first written): exits within 2.0 s of {{N.P2_typ_K2.seeds}} | {{N.P2_typ_K2.exit_count_within_2s}} (gate missed, amendment A1) |
| closed loop, delay typ, K = 3/s: within 2.0 s; median exit; max error at exit; max overshoot | {{N.P2_typ_K3.exit_count_within_2s}}; {{N.P2_typ_K3.t_exit_median_s:.2f}} s; {{N.P2_typ_K3.err_at_exit_max_mm:.2f}} mm; {{N.P2_typ_K3.overshoot_max_mm:.2f}} mm |
| closed loop, delay max, K = 3/s (reported): within 2.0 s; median exit | {{N.P2_max_K3.exit_count_within_2s}}; {{N.P2_max_K3.t_exit_median_s:.2f}} s |
| node in process, Servo mode, 4 mm start error (base_link stream): duration; true lateral error at the end | {{N.N6_servo_base_link.duration_s:.2f}} s; {{N.N6_servo_base_link.true_lateral_error_mm:.2f}} mm |

**Findings of Phase 2** (all from the runs above, none from a simulator):
1. The student's exit rule (4 frames, TCP below 1 mm/s over a 0.2 s window at each stamp) makes the 2.0 s alignment time rule (S2) tight: at the loop delay "max" only {{N.P2_max_K3.exit_count_within_2s}} of {{N.P2_max_K3.seeds}} runs exit in 2.0 s. A 3.0 s timeout would cover them; student decision.
2. The stillness limit needs a dead band in the P-law (added), otherwise 0.3 mm of noise keeps the arm above 1 mm/s.
3. `AlignAtStandoff.Result` lacks a reason for a failed one-shot move (requested on the board: `MOVE_FAILED = 8`, `message`); until then the literal 8 is returned.
4. Target frames from the laptop need clock sync with the Pi (stamps are used to look up the TCP pose at the image time); open item for the real link.
5. The sign of the 0.61 mm aim offset along tcp y comes from `jaw_capture.json` and must be checked on the bench.
