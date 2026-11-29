# MoveIt 2 + Pinocchio torque view in RViz2: design (short)

Date 2026-11-29. Branch `pinocchio-dynamics`. Status: awaiting the student's approval.

## Intent
- **Purpose:** check whether the arm motors can handle each motion.
- **How the student will use it:**
  - generate random goals with MoveIt's RViz MotionPlanning panel ("random valid" goal → Plan → Execute);
  - watch each joint's torque behave while the arm moves;
  - get a clear per-motion answer: can each motor deliver what this motion needs?

## Goals
1. **One launch command.** It starts MoveIt 2 with mock motors, the RViz2 MotionPlanning panel and the torque view in the same RViz window.
2. **Live torque per joint** while a trajectory executes:
   - computed with Pinocchio RNEA on the **MJCF** model, plus MJCF damping;
   - optionally plus the 2 N design tool force and Coulomb friction (both ASSUMED);
   - shown as an arrow on each joint axis with its value.
3. **Motor load per motor, live.**
   - Motor torque comes from the same mapping as the report (`analyze.py` `Actuators`).
   - It is compared with (a) the sizing allowance (50 % of holding torque for the steppers, 50 % of stall for the servo) and (b) the stepper pull-out torque at the current motor speed (PLACEHOLDER curve).
   - Shown as bars and a short scrolling history of the last few seconds.
4. **Per-motion verdict as soon as a motion is planned,** before Execute:
   - the peak load of each motor over the whole planned trajectory;
   - OK / OVER per motor;
   - the effective speed of the motion (peak joint speed as a % of its limit). The planned-path message does not carry the panel's slider value; for a speed-limited motion the effective speed equals the slider setting.
5. **Session log.** Every planned motion goes into a CSV/JSON log (goal, duration, peak loads, verdict), so a run of many random goals gives a total (N motions, M overloaded, by which motor).

## Non-goals
- No step-loss or controller simulation. That is option C (the step-3 sim), later.
- No MuJoCo (option B).
- No change to the approved gains, joint limits, MoveIt configs, controllers or `motors.yaml`.

## Anti-goals (a failure even if it runs)
- Hiding or softening an overload: OVER must be impossible to miss.
- Showing motion-only torque as if it were the motor requirement (lesson of RULES A2). The view states which load case it shows.

## Approaches (the student picked A)
- **A. Mock motors + live Pinocchio** (picked). Light, one command, and it answers "can the motor give what the motion needs". It assumes perfect tracking, so it flags overloads but does not simulate step loss.
- **B. MuJoCo arm sim + MoveIt.** Adds the torque the controller actually applies. Rejected for now: heavy, never connected to MoveIt, and its motor model has no pull-out curve.
- **C. Step-3 deployable sim** (realistic steppers, step loss). Rejected for now: unmerged step-3 branch with phase 3 open, and the heaviest option.

## How (decided; my calls are marked)
- **Robot and planning:** the existing `mock_moveit.launch.py` (mock hardware, `arm_controller` JTC 2.54.1, `move_group`), started with `rviz:=false`. Our own RViz2 window gets a config = the project's `moveit.rviz` (MotionPlanning) + the torque MarkerArray.
  - *My call:* RViz on Mesa (laptop rule), `nice -n 10`.
- **Live input:** `/arm_controller/controller_state` `reference` (positions, velocities, accelerations of what the controller executes, 50 Hz).
  - *My call:* use the reference, not `/joint_states`. Accelerations are exact and need no differentiation.
- **Per-motion verdict input:** `/move_group/display_planned_path` (published on Plan). The trajectory is resampled at 1 ms with the same quintic spline the JTC uses between waypoints (positions, velocities and accelerations at both ends).
  - *My call:* this is computed at Plan time, so the verdict appears before Execute and does not depend on the 50 Hz sampling.
- **Torque model:** the shared code in `tools/pinocchio_dynamics/` (`common.load_arm()`, the `Actuators` mapping, the A2 tool-force route).
  - *My call:* the default load case is the design case (2 N worst direction + Coulomb). The parameter `tool_force:=0` shows motion only. The active load case is printed in the RViz title.
- **Frames:** markers are drawn in the URDF TF frames that MoveIt/RViz use (`arm_link1` …). The MJCF and URDF frames are identical (check V0, 5e-15 m).
  - *My call:* at start-up the node checks Pinocchio's TCP against TF's `tcp`, and warns above 0.1 mm.
- **Outputs:** the MarkerArray `/pinocchio/markers`; `/pinocchio/joint_torques` (JointState: effort = torque) for rqt_plot / PlotJuggler; `/pinocchio/motor_load`; the session log in `~/.ros/pinocchio_moveit_sessions/`.
- **Speed:** set by the MoveIt panel's velocity/acceleration scaling sliders (default 0.5 from `joint_limits.yaml`). The verdict records the effective speed (peak |q̇|/v_max), so slow and fast runs can be compared. Planning note, 2026-11-29: the scaling value itself is not in the planned-path message.

## Left to the builder
- Marker layout and colours (same style as the existing replay: green → red, a 100 % plane).
- The history-strip length (my call: 8 s).
- Unit tests:
  - the spline resampling reproduces known waypoints;
  - live torque = `analyze.py` torque for the same (q, q̇, q̈);
  - a recorded DisplayTrajectory gives a stable verdict.
- A headless smoke test of the launch (`rviz:=false`), with one MoveIt plan/execute driven by a script.
