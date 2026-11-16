# Stage A: Arm Controller Validation in Gazebo (Plan and Fixed Pass Rules)

**Status:** pass rules fixed on 2026-11-14, BEFORE any Stage A simulation run. They are not to be changed after the results are known.
**Scope:** arm only (lift, shoulder, elbow, wrist pitch). Joint trajectory controller in effort mode, no MoveIt (MoveIt is Stage B).
**Model under test:** the CAD-only URDF with the final motors of `docs/Arm_Model_and_Motor_Sizing.pdf` (`motors.yaml`). PID gains, masses and limits are used as they are (student rule: tuned parameters stay).
**Reference:** Modern Robotics (Lynch & Park), Ch. 5, 6, 8.9, 9 and 11.

## 1. Evidence labels
- **Independent:** the simulation result comes from a different solver or measurement than the prediction. Examples: ODE forward dynamics vs the KDL recursive Newton–Euler model; Gazebo link ground truth vs the analytic IK.
- **Same inputs:** both sides use the same URDF masses and inertias. A match proves the frames, the lumping and the solver chain, NOT the masses themselves (those need weighing).
- **Not modelled:** stepper electromagnetics (pull-out curve, resonance), belt compliance, joint friction (zero in the URDF), backlash.

## 2. Tests and pass rules

### A0: analytic IK (offline, `tools/stage_a/a0_ik_check.py`)
- 20,000 random joint vectors within the limits are mapped to the TCP by KDL forward kinematics, then back by `tools/arm_ik.py`.
- **Pass:** round-trip TCP error ≤ 1e-9 m; recovered joints ≤ 1e-9; 100 % recovery for |sin φ| ≥ 1e-3.
- Label: independent (KDL chain vs closed form).

### A1: static holding, gravity cross-check
- **Poses:**
  - level ground: lift 0.05 and 0.35 m, combined with pitch −1.0 / 0 / +1.0 rad (shoulder and elbow non-zero);
  - 5° gravity tilt along +x and along +y: arm extended in 3 directions, so the vertical yaw axes carry gravity.
- **Measured:** the mean joint effort over 1.5 s, after 3 s of settling.
- **Model:** `arm_model.inverse_dynamics(q_measured, 0, 0, g_base)`, with g_base = the world gravity rotated into the base frame by the ground-truth base orientation.
- **Pass:** |τ_sim − τ_model| ≤ max(5 % of |τ_model|, 1 % of the joint effort limit).
- Label: independent solver, same inputs.

### A2: trajectory response at the design motion
- **Moves:** trapezoidal velocity profiles at the design limits of the sizing (v, a from `arm_model.MOTION`, the same values as `joint_limits.yaml`), sampled every 20 ms:
  - lift 0.02 → 0.40 m;
  - shoulder −1.2 → +1.2 rad, arm extended;
  - elbow −1.5 → +1.5 rad;
  - pitch −1.2 → +1.2 rad;
  - all four joints together.
- **Motor-side torque:**
  - steppers: τ_m = τ/(i·η) + J_r·i·q̈;
  - lift: F·lead/(2π·η) + J_r·(2π/lead)·ẍ.
- **Missed-step proxy (MR §8.9.1, §11.3).** A stepper's rotor lags the field by asin(τ_m/T_hold)/p, with p = 50 pole pairs. It loses steps beyond one full step.
  - The sizing rule τ_m ≤ 50 % T_hold keeps this lag ≤ 1/3 of a full step.
  - The sim's PID lag is NOT used for this check: the gains are softer than a real stepper and stay unchanged.
- **Pass (steppers):** peak τ_m ≤ 50 % of T_hold, and commanded motor speed ≤ 300 rpm (a stepper runs at the commanded step rate).
- **Pass (MG995 pitch):** peak ≤ 80 % of stall; holding ≤ 50 % of stall.
- **Model comparison:** RNE torque along the commanded trajectory vs the sim effort (20 Hz low-pass).
  - Pass: |peak difference| ≤ 10 % of the model peak, or ≤ 2 % of the joint effort limit.
  - Label: independent solver, same inputs.
- **Reported, not pass/fail:** peak tracking error, overshoot, and the 2 % settling time.

### A3: tool to a point, with the analytic IK
- **Targets:** 12 TCP targets (x, y, z, pitch), randomly drawn (seed 3) in the reachable workspace with |sin φ| ≥ 0.2, both elbow branches.
- **Execution:** the IK gives the joint goal, reached with a synchronised trapezoidal move at the design limits, then 3 s of settling.
- **Measured:** the TCP from Gazebo link ground truth (`gazebo_ros_state`, a world plugin used for measurement only, not part of the robot), expressed in base_link.
- **Pass:** TCP position error ≤ 2 mm (the leaf-cut requirement) and pitch error ≤ 1° for every target.
- Label: independent (Gazebo ground truth vs closed-form IK).

## 3. Outputs
- `sim_results/stage_a/*.json` and figures, `tools/stage_a/*`.
- `STAGE_A.md`: generated from the JSON; no hand-typed numbers.
