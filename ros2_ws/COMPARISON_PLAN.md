# Comparison of Three Arm Motion Methods (Plan and Fixed Criteria)

**Status:** fixed on 2026-11-14, BEFORE any comparison run. Not to be changed after the results are known.
**Output:** `docs/Arm_Motion_Methods_Comparison.pdf`, generated from `sim_results/comparison/*.json`.
**Task, scene and targets:** identical for all methods. These are the Stage B scene (74 objects) and its 30 cut targets (seed 13). Each target is a cut point c, a required tool pitch θ, and a pre-cut point p, 30 mm before c along the blade direction.

## 1. The three methods

| | M1 Analytical | M2 MoveIt-only | M3 Hybrid |
|---|---|---|---|
| **Goal IK** | Closed-form IK (`arm_ik.py`), pitch exact | MoveIt default numerical IK: KDL, position-only (`kinematics.yaml`). The pitch cannot be requested | Closed-form IK → joint goals |
| **Move to p** | Straight joint line, synchronised trapezoid at the design limits (Stage A) | OMPL RRTConnect + CHOMP post-processing (`ompl_chomp`), goal = TCP position constraint | OMPL RRTConnect + CHOMP post-processing (`ompl_chomp`), joint goal |
| **Approach p → c** | Cartesian straight line, closed-form IK every 1 mm, trapezoidal time scaling at the Pilz Cartesian limits | Pilz LIN, pose goal (position c, tool orientation kept constant), KDL position-only | Pilz LIN, joint goal, KDL with pitch weight 0 (`kinematics_kdl_pitchlock.yaml`) |
| **Collision awareness** | None (open loop; checked afterwards only) | Planning scene | Planning scene |

## 2. Scenarios
- **S1, single cut:** home (lift 0.2 m) → p → c, for the 30 targets.
- **S2, sequential cutting:** the arm goes from the pre-cut pose of target i to the pre-cut pose of target i+1 without returning home (29 transitions). This sweeps along the plant line, the realistic case.
- **S3, physical execution:** 10 targets per method (targets 1–10), with the S1 trajectories executed in Gazebo (effort mode, motor model).

## 3. Metrics (all methods)
- **Success, split into stages:**
  - path found;
  - path collision-free (dense re-check at 0.02 rad/m, using MoveIt's state validity as the judge for all methods);
  - approach found;
  - approach collision-free;
  - pitch at c within 1° of θ.
- **Accuracy (planning):**
  - TCP position error at c and pitch error;
  - approach straightness, the maximum distance from the line p–c;
  - tool-yaw change during the approach.
- **Computation:** IK + planning + approach time per target (wall clock).
- **Motion quality:** duration (move + approach); joint path length; TCP path length; peak joint jerk.
- **Repeatability:** each S1 move planned twice; relative difference in joint path length.
- **Physical execution (S3):**
  - final TCP position and pitch error, from Gazebo ground truth;
  - peak motor load in % of the motor limit (steppers vs holding torque, servo vs stall);
  - peak tracking error.

## 4. Fixed requirements (from the leaf-cut task and Stage A/B)
- **R1 Reach:** the path and approach are found and collision-free.
- **R2 Pitch:** the tool pitch at c is within 1° of θ. The cut angle matters for the jaw plane.
- **R3 Straight approach:** maximum deviation from the line p–c ≤ 1 mm.
- **R4 Accuracy in Gazebo:** final TCP error ≤ 2 mm and pitch error ≤ 1°.
- **R5 Motors:** the Stage A rules (steppers ≤ 50 % of holding torque and ≤ 300 rpm commanded; servo ≤ 80 % of stall).
- **Task success** for a target means R1, R2 and R3 together.
- A method **meets the task requirement** when task success is ≥ 90 % in S1 and all its S3 executions meet R4 and R5.
- **S2 is reported as collision-free transitions;** there is no threshold, because M1 has no collision avoidance by design.

## 5. Evidence labels
- **By construction:** M1's determinism and exact IK.
- **Independent:** Gazebo ground truth vs the planned TCP; the MoveIt validity judge applied to M1.
- **Not modelled:** plant compliance, perception error, stepper electromagnetics.

## 6. Amendment (2026-11-14, before the valid M2 run)
- **Problem.** The first M2 run used a TCP position-constraint goal with the `ompl_chomp` pipeline. MoveIt rejected all 30 requests: the CHOMP stage, also when used as an OMPL post-processor, logs "Only joint-space goals are supported". This is recorded as a finding of M2.
- **Change.** M2 now follows the standard MoveIt workflow for joint-goal planners. MoveIt's own numerical IK (KDL, position-only, `/compute_ik`) turns the TCP position into a joint goal, and OMPL + CHOMP plans to that goal.
- **What stays.** The M2 approach (Pilz LIN, pose goal) and all metrics and requirements are unchanged.

## 7. Addition: method M2c, MoveIt-only with its best configuration (fixed 2026-11-15, BEFORE any M2c run)
**Why it was added.** The student pointed out that M2 used MoveIt's default configuration, not its best one. M2c uses only MoveIt components and MoveIt services. No analytic IK module is used anywhere in its pipeline.

**Pipeline.**
- **Goal IK:** pick_ik with orientation (`kinematics_pick_ik_orient.yaml`, rotation_scale 0.5), called through `/compute_ik` with `avoid_collisions: true`.
- **Reachable goal orientation.** On this arm the tool heading ψ is coupled to the position, so a MoveIt user must find a reachable heading. M2c does this with a fixed-point iteration over MoveIt services only:
  1. Start with ψ₀ = the direction from the shoulder axis to the target in the horizontal plane.
  2. Build the goal R = Rz(ψ)·Ry(θ + π/2), the tool-frame convention of the URDF (TCP z = blade direction).
  3. Call `/compute_ik`, then read the achieved heading from `/compute_fk`.
  4. Repeat, at most 5 times, until the heading changes by less than 0.1°.
  5. Accept only if the TCP is within 1 mm and the pitch within 1° (from `/compute_fk`); otherwise it is an IK failure.
- **Move:** OMPL RRTConnect + CHOMP (`ompl_chomp`), joint goal, the same as M2 and M3.
- **Approach:** Pilz LIN with a pose goal. The goal is position c, with the reachable orientation at c from the same iteration. pick_ik is the IK inside LIN.
- **Target leaf.** The leaf being cut is added to the scene as a box `target_leaf`, 80 × 6 × 6 mm, centred at c, horizontal, its long axis perpendicular to the blade heading, so it lies across the jaws. The ACM allows contact between `target_leaf` and `right_blade_link`, `left_blade_link` and `wrist_link` only, as MoveIt pick-and-place does. It is added for that target's S1 move and approach, and removed for S2.
- **Scenarios, metrics and requirements:** S1, S2 and S3 are run exactly as for M1–M3. M1–M3 are not re-run.
- **Reported in addition:** the number of heading iterations, and IK failures due to collision checking.

### 7.1 Amendment to M2c (2026-11-15, after a failed first run, before any valid M2c result)
- **Problem.** The first M2c run failed at the first IK call for all 30 targets.
- **Diagnostic** (targets 1, 2, 5):
  - pick_ik through `/compute_ik` succeeds when given the exactly reachable orientation, with or without collision checking.
  - It returns NO_IK_SOLUTION (−31) when the heading guess is off by 17–31°.
  - It does not return approximate solutions, so the fixed-point iteration could not start.
  - Collision checking was not the cause.
- **Change.** Before the fixed-point refinement, the heading is searched with MoveIt IK calls only: ψ = ψ₀ ± k·1.5° for k = 0, 1, 2, … up to ±180°, until pick_ik returns a solution. The step of 1.5° is below twice pick_ik's 1° orientation threshold. The refinement and the acceptance test are unchanged.
- **Also reported:** the number of IK calls per goal.

### 7.2 Amendment to M2c (2026-11-15, after the second run was stopped at target 3, before any valid M2c result)
- **Diagnostic** (targets 1 and 5, heading offsets −2° to +2° in 0.1° steps): pick_ik accepts the goal only within ±0.1° of the reachable heading. With the position held to its 0.5 mm threshold, the heading is fixed by the geometry: about 0.07° over the reach. The 1.5° search of §7.1 therefore skipped the window.
- **Change.**
  - The heading search uses 0.15° steps within ±90° of the initial guess, with a 10 ms IK timeout per trial.
  - The refinement calls keep the 50 ms timeout.
  - Everything else is unchanged.
- **Reported as a finding of M2c:** pick_ik with orientation needs the exactly reachable orientation, which a MoveIt-only user must search for; the number of IK calls and the time are reported.

## 8. Addition after the results (2026-11-15): requirement R6, joint limits
- **Why.** The singularity analysis (`docs/Arm_Singularity_Manipulability.pdf`) showed that the original task-success definition (R1 ∧ R2 ∧ R3) did not check joint-limit compliance.
  - The MoveIt-based methods enforce the joint speed and acceleration limits by construction; M1 does not.
  - M1's "successful" approaches for the near-stretched targets therefore exceed the elbow acceleration limit.
  - None of those targets was in the Gazebo set (targets 1–10), so the gap went unnoticed.
- **R6.** Every planned move and approach stays within the joint velocity and acceleration limits of `joint_limits.yaml`, to 1 %.
  - The values are each trajectory's own velocity and acceleration samples.
  - The 1 % tolerance covers numerical rounding at limits that are exactly reached.
- **Reporting.** Task success is reported both ways: as originally defined (R1–R3) and including R6. This addition was made after the results were known and is labelled as such in the report.

## 9. Addition: method M3d, hybrid + DLS approach (fixed 2026-11-16, BEFORE any M3d run)
**Why.** The singularity analysis showed that the hybrid's remaining approach failures are near-stretched targets, where Pilz LIN rejects the straight line on joint limits. M3d tests whether damped least squares (DLS, singularity report §6.3) can produce those approaches within the joint limits, and at what cost in path accuracy.

**Definition.**
- **Same as M3:** the goals (analytic IK), the S1 moves to the pre-cut pose (M3's saved OMPL + CHOMP plans, reused unchanged to isolate the effect), and S2 (M3's transitions, identical).
- **Approach p → c:** closed-loop inverse kinematics with DLS at 100 Hz (dt = 0.01 s).
  - **Desired task trajectory:** x_d(t) on the straight line p → c, with the same trapezoidal profile as Pilz (0.1 m/s, 0.2 m/s²), pitch constant = θ.
  - **Task vector:** (x, y, z, L·θ) with L = |TCP offset| ≈ 0.157 m, so the pitch is expressed in metres.
  - **Command:** v = ẋ_d + K·(x_d − x(q)), K = 10 s⁻¹.
  - **Joint rates:** q̇ = Jᵀ(J Jᵀ + λ² I)⁻¹ v, with J the scaled 4×4 task Jacobian.
  - **Variable damping:** λ² = (1 − (σ_min/ε)²)·λ_max² if σ_min < ε, else 0, where σ_min is the smallest singular value of the shoulder–elbow block, ε = 0.09 m/rad, λ_max = 0.05 m/rad.
  - **Integration:** q ← q + q̇·dt. After the profile ends, integration continues up to 1.0 s until the TCP error is < 0.05 mm and the pitch error < 0.01°. The final velocity is set to 0.
- **Not added:** no extra joint-limit clamping or time scaling beyond the damping, so the effect of DLS alone is measured.

**Evaluation.** The same metrics and requirements as the other methods: R1–R3, R6 (joint limits) and the S3 Gazebo execution of targets 1–10.

**Additional Gazebo check, reported separately:** targets 0, 12, 18 and 20 (the near-stretched ones), measuring the deviation from the line, the end error and the elbow load (as for M1 in report §6.6).

## 10. Calibration of the DLS damping (fixed 2026-11-16, BEFORE the calibration runs)
**Context.** Student rule: the base stays still while one area is cut, so base placement is not available. The fix must come from the arm's control. The first M3d (ε 0.09, λ_max 0.05 m/rad, K 10) left targets 0, 18 and 20 above the elbow acceleration limit and deviated 2.9–4.0 mm in Gazebo.

**Calibration set.** It is independent of the 30 comparison targets: 300 straight approaches drawn at random (seed 21), using kinematics only (no scene).
- **Cut point:** horizontal reach r uniform in [0.35, 0.553] m from the shoulder axis, at an azimuth within the shoulder limits; z within the lift range.
- **Pitch:** from {−17°, 0, +17°}.
- **Pre-cut point:** 30 mm before the cut along the blade direction of the cut pose; both poses inside the joint limits and IK-reachable.

**Grid.** ε ∈ {0.09, 0.11, 0.13, 0.15} m/rad × λ_max ∈ {0.05, 0.08, 0.11, 0.15, 0.20} m/rad × K ∈ {5, 10} s⁻¹. The same DLS loop as §9 (Pilz profile, 100 Hz, settle ≤ 1.0 s), and nothing else added.

**Per-approach success.**
- All joint velocities and accelerations ≤ 1.01 × the limits (R6).
- Planned line deviation ≤ 1 mm (R3).
- Converged: final TCP error < 0.05 mm and pitch error < 0.01°.

**Selection rule.**
1. Highest success rate over the calibration set.
2. Among settings within 1 percentage point of the best, the smallest median approach duration.
3. Then the smallest ε (exact over the largest region).

**Test.** The selected setting is run on the 30 comparison targets as method M3d-cal (M3's moves unchanged), then in Gazebo: S3 (targets 1–10) and the near-stretched targets 0, 12, 18 and 20. The first M3d stays in the report unchanged, for comparison.

## 11. Test: velocity feed-forward in the arm controller (approved by the student 2026-11-16; fixed BEFORE the runs)
**Why.** The executed approaches near full reach leave the line by 3–4 mm (M1, M3d, M3d-cal), against 0.94 mm on a well-conditioned target. The cause is joint-controller lag at large elbow rates. The joint trajectory controller (Humble) supports `ff_velocity_scale` per joint: effort = PID + ff_velocity_scale × desired joint velocity. It is unused (0).

**Test.**
- **Configuration:** only the shoulder and elbow get feed-forward (the lift and pitch are not involved in the deviation). Grid ff ∈ {0 (baseline), 0.05, 0.15, 0.40} N·m·s/rad, applied through a temporary copy of `controllers_effort.yaml` (launch argument `arm_ff`). The tuned gains file is not changed.
- **Trajectories:** M3d-cal (current main method) for targets 3 (control), 0, 12, 18 and 20, executed in Gazebo exactly as in §9/§10.
- **Metrics:** maximum deviation from the line, final TCP error, peak elbow load.
- **Success:** deviation ≤ 1 mm on all five targets with final error ≤ 2 mm. If several values pass, the smallest is chosen.
- **Regression check:** the chosen value is then run on S3 (targets 1–10), which must still meet R4/R5.
- **Reporting:** the result is reported in the comparison report whether or not it succeeds. Adopting a value in the real configuration is the student's decision.
