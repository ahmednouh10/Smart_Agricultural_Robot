# Shoulder and elbow PID retune in MuJoCo: method and pass criteria (fixed before the tuning runs)

**Fixed:** 2026-11-22, BEFORE any tuning run. Later changes are added as dated amendments (§6), labelled as made
after results were known.
**Why:** the MuJoCo arm campaign (`sim_results/mujoco_arm/SUMMARY.md`, 2026-11-22) measured 29-35 % overshoot on the
shoulder and 15 % on the elbow (T1 steps); the shoulder 0.5 rad steps rang past goal_time and aborted (T1 FAIL). The
second-order estimate (`tools/mujoco_arm/loop_damping.py`) gives zeta 0.36 (shoulder) and 0.44 (elbow).
**Student request (2026-11-22):** "tune the PID parameters to enhance the arm performance as there was a great
overshooting percentage in the last test in shoulder and elbow".
**Reference:** Modern Robotics (Lynch & Park) §11.2-11.4 (second-order error dynamics, PID, computed torque);
the control law below is the installed code, not an idealised PID.

## 1. What may change
- `arm_controller` gains of **shoulder_joint and elbow_joint only**: p, i, d, i_clamp. Lift and wrist pitch keep their
  approved gains (lift 1.7 %, pitch 5-7 % overshoot). No feed-forward (`ff_velocity_scale` stays 0), no new controller.
- Unchanged: plant (URDF/MJCF, effort limits = motors.yaml), joint limits (1.5 rad/s, 2.0 rad/s²), goal and path
  tolerances, goal_time 2.0 s, controller rate 1 kHz, MuJoCo timestep 1 ms.
- The tuned gains are a PROPOSAL: `controllers_effort.yaml` is changed only after the student approves them.
  Until then the candidate runs through a launch override (`arm_sim.launch.py arm_gains:=<yaml>`, default = none =
  approved gains, byte-identical controller file).

## 2. Control law (as installed: joint_trajectory_controller 2.54.1, control_toolbox 3.7.1, antiwindup off)
effort = p·e + clamp(i·∫e dt, ±i_clamp) + d·ė, with e = q_ref − q, ė = q̇_ref − q̇ (the integral of e itself is not
clamped), clipped by MuJoCo to the URDF effort limit. With a smooth reference, d acts on the velocity tracking error;
on a step it is pure damping after the first 1 ms.

## 3. Method
1. **Offline emulator** (`tools/mujoco_arm/tune_offline.py`, MuJoCo 4.0.1 venv): the logged T1 model
   (`sim_results/mujoco_arm/logs/model_steps.xml`), the §2 law on all four arm joints at 1 kHz (zero-order hold, one
   physics step per update), the JTC reference sampling for the T1 steps (positions-only point at 1 ms: linear segment)
   and for the T2 trapezoid (20 ms points with positions, velocities, accelerations: quintic segments).
   **Validity check E1 (must pass before the emulator is used for selection):** with the approved gains it reproduces
   the recorded Track A T1 shoulder and elbow steps (8 steps): overshoot within ±3 %-points, rise time within ±15 ms,
   code-equivalent outcome (the large shoulder steps not inside the goal tolerance at goal_time). Trace RMS difference
   reported.
2. **Design:** d from zeta ≥ 0.7 at the joint's LARGEST inertia over a pose grid of the workspace (lowest zeta; MR
   §11.2.2.2), p kept unless a criterion below fails; i and i_clamp kept unless the integral is shown to cause the
   remaining overshoot. A small sweep (d, then p if needed) around the design in the emulator; the candidate is the
   lowest-overshoot set that meets C1-C3 in the emulator with the smallest change from the approved gains.
3. **Confirmation:** the full Track A campaign of `sim_results/mujoco_arm/RULES.md` (all 7 groups, same drivers, same
   T1-T8 pass rules) with the candidate gains, output to `sim_results/mujoco_arm_tuned/`.

## 4. Acceptance criteria of the candidate (Track A campaign)
| # | Criterion | Pass |
|---|---|---|
| C1 | T1 small steps (0.05 rad), shoulder and elbow, out and back | overshoot ≤ 5 % |
| C2 | T1 all 16 steps | T1 PASS (SUCCESSFUL and steady-state error ≤ goal tolerance), incl. the shoulder 0.5 rad steps |
| C3 | T1 small steps shoulder and elbow | 2 % settling time ≤ the approved gains' value (shoulder 1.07 s, elbow 1.02 s) |
| C4 | No regression: T2 (final error), T3, T4, T5 (both methods), T6, T7 | every verdict PASS, as with the approved gains |
| C5 | Robustness (emulator): small steps at every grid pose | overshoot ≤ 10 %, settles inside the goal tolerance within goal_time |
| C6 | R3 in execution (reported, not a pass gate, as in the campaign) | count of targets ≤ 1 mm and max line deviation reported against 7/25, 7/29 and 2.77 / 3.87 mm |

Large-step overshoot, rise time, peak effort and the T2 model rule are reported only (as in the campaign).

## 5. Limits of this evidence
- The real shoulder and elbow are stepper-driven (open-loop position drives); these gains are the simulation proxy of
  the drive's stiffness and damping, as stated in the campaign. Stepper pull-out and step loss are not modelled.
- No measurement noise in MuJoCo: a larger d has no noise penalty here; on a velocity-feedback drive it would.

## 6. Amendments

**A1 (2026-11-22, AFTER the offline sweep results, BEFORE the Track A confirmation campaign).**
1. *Why p and i changed (allowed by §3.2):* with p and i kept, raising d alone left 12 % (shoulder, d 1.6) and 8 %
   (d 2.0 with i 5) overshoot and every shoulder 0.5 rad step aborted (C2). Runs with i = 0 showed the cause:
   control_toolbox 3.7.1 with antiwindup off integrates e without bound during a saturated step; the clamped integral
   then holds the joint off target for longer than goal_time. JTC 2.54.1 exposes no antiwindup parameter. The sweep
   therefore covered p (15-80), zeta at the largest inertia (0.8-1.0) and i (0-20).
2. *Grid of C5:* limited to collision-free poses (no contact of an arm body at the pose or at pose + 0.05 rad on the
   stepped joint); 6 of the 27 poses (elbow ±2.4 rad) put the folded arm against the lift column or the base and the
   step was blocked by contact, not by the controller. The grid used for the d design (§3.2) is the same.
3. *Added check C7 (emulator, reported; non-regression gate):* the T2 shoulder, elbow and all-joint moves on a 5° slope
   (design slope of tools/arm_model.py), 8 directions, base welded (parked, brake assumed), after 5 s of holding;
   pass = SUCCESSFUL and every joint within its goal tolerance 1.0 s after the trajectory end (the T5/T6 margin).
   Reason: lowering i weakens the rejection of the only static load on the two yaw joints (gravity on a slope,
   static worst 0.195 N m shoulder, 0.091 N m elbow). The approved gains pass 7/24 (max error 11.4 mrad). Gate: the
   candidate passes at least as many runs as the approved gains.
4. *Candidate selected (K3, `candidate_gains.yaml`):* shoulder p 60, i 2, d 4.63, i_clamp 0.5; elbow p 30, i 5,
   d 1.72, i_clamp 0.5 (zeta 1.0 at the largest inertia of each joint). Emulator: C1, C2, C3, C5 pass, C7 24/24.
   Rejected: K1 (shoulder i 3: one 0.5 rad step ends 0.0032 rad from goal, aborts), K2 (p 50: C7 22/24),
   K4 (p 80: 14 % overshoot on the 0.5 rad steps). All in `offline.json`.
