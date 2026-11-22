"""Narrative part of SUMMARY.md (qualitative; every number is in the generated key-number table and results.json)."""
NOTES = r'''## Findings (numbers: table above, `tables/`, `results.json`)

- **Task-level gates all pass in MuJoCo, as in Gazebo.** Every replayed plan (M2b.2 and M3d-cal moves and cut
  approaches, the S2 transitions, the A3 points) ends inside the 2 mm / 1° per-joint goal gates, meets R4 and the
  Stage A motor rules, and never saturates an actuator. The verdict agrees with Gazebo on every compared S3 target and
  A3 point. MuJoCo's final errors are smaller than Gazebo's (mainly the lift, whose integral settles within the 3 s
  window here; Gazebo left over a millimetre on the lift in A2).
- **R3 (≤ 1 mm from the cut line) is still not met in execution** on most targets, with the same near-reach values as
  Gazebo (targets 0, 12, 18, 20 agree to about a tenth of a millimetre). The controller gate is 5 mm per joint, so the
  approaches succeed; the deviation is joint lag at large elbow rates (COMPARISON_PLAN §11), now confirmed by a second
  engine: a controller-bandwidth / feed-forward issue, not a simulator artefact.
- **Torques reproduce Gazebo closely:** static holding matches the RNE model on all checks; A2 peak efforts match
  Gazebo to a few thousandths of a N m; S3 peak motor loads agree within a few %-points. The A2 model rule fails for the
  shoulder in both engines with the same numbers: a PID transient at the trapezoid's acceleration steps (MuJoCo shows
  the same ringing). The quintic profile of the same move removes most of the tracking error.
- **T1 fails only on the shoulder large steps:** the shoulder PD loop is under-damped (the second-order estimate of
  `loop_damping` predicts the measured overshoot); a 0.5 rad step saturates the motor, keeps ringing past goal_time
  (2 s), and the controller aborts (−5) and holds where it is. Steps are a characterisation outside the sized
  envelope; no design motion is affected. The steps also show the 1 ms reference "kick" of the D term on the velocity
  error (peak commands far above the limit for 1 ms, clipped by the actuator).
- **Base parked with zero drive command:** the arm's reactions move the free base by about a tenth of a millimetre at
  most; world-frame TCP errors stay far inside 2 mm.
- **Data bug found in the earlier Gazebo record (not in MuJoCo):** `tools/comparison/exec_compare.py` builds
  `max_load_pct` from `{**move_loads, **approach_loads}`, so the approach overwrites the move by joint name and the peak
  load is under-reported on part of the rows (its `motors_ok` flag is computed correctly). T8 uses the maximum
  recomputed from the saved per-joint loads.

## Decisions for the student (nothing applied)

1. **Shoulder/elbow damping (proposal only; the approved gains were NOT changed):** raising d_shoulder and d_elbow to
   the `d_for_zeta_0p7` values of `loop_damping` (about double the approved values) gives zeta ≈ 0.7 at the T1 poses.
   Expected: less overshoot and ringing (T1 shoulder large step, A2 model rule). Not expected to fix R3 (lag; velocity
   feed-forward or a higher p address it). Caveats: a larger d enlarges the 1 ms D-term kick on steps; the real
   steppers are position-driven, so these gains are the simulation proxy of the drive.
2. **R3 in execution:** accept the 5 mm-per-joint controller gate with R3 as a planning requirement, or test velocity
   feed-forward (COMPARISON_PLAN §11) in MuJoCo as well.
3. **Quintic (or S-curve) time scaling** for the moves: same end points, an order of magnitude less shoulder/elbow
   tracking error here.
4. **Fix `exec_compare.py` max_load_pct** (merge by segment, not by joint name) before reusing that number.

## Limitations

- Stepper electromagnetics (pull-out, resonance, step loss), belt compliance, backlash and joint friction are not
  modelled (zero in the URDF); the motor rule is a margin, as in Stage A. Rotor inertia is not in the plant (also not
  in Gazebo), only in the motor-side torque rule.
- Same URDF inputs as the RNE model: matches check frames and solver chain, not the masses.
- TCP = FK of the MuJoCo joint positions (exact in joint coordinates, V1); Gazebo's A3 used link ground truth, which
  also contains ODE joint-constraint drift, part of the Gazebo-MuJoCo difference. Gazebo's A2 peak error is reproduced
  with its own definition (error to the linear interpolation of the 20 ms command points).
- Track A is not lock-step: the controller sleeps on sim time; the V4 share of 1 ms stamps is missing (upper bound of
  missed updates).
- Controller state recorded at 100 Hz (RULES amendment A2): reference interpolated; peak commands sampled at 100 Hz
  can miss 1 ms spikes.
- Plans were replayed from `sim_results/comparison/compare.json` (no live MoveIt re-planning); planning results are
  those of the earlier report. The A1 tilt cases and the shear were not run.
- First attempt discarded (stale recorder state, RULES amendment A2). The s2 and task_M2b.2 groups were re-run after a
  bridging bug (KeyError) and a recorder-lag abort under machine load; no data of the aborted runs is used.

## Reproduce

```bash
source /opt/ros/humble/setup.bash && source ~/mujoco_ws/install/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash
cd ~/Assem6_urdf/ros2_ws
for g in a1 steps a2 a3 s2 task_M2b.2 task_M3d-cal; do python3 tools/mujoco_arm/run_tests.py $g; done   # ~20 min, ROS_DOMAIN_ID 64
~/venvs/mujoco4/bin/python tools/mujoco_arm/v1_fk_identity.py
python3 tools/mujoco_arm/v2_generator_identity.py 3b973f6
~/venvs/mujoco4/bin/python tools/mujoco_arm/loop_damping.py
python3 tools/mujoco_arm/analyze.py                     # -> results.json
~/venvs/mujoco4/bin/python tools/mujoco_arm/report.py   # -> tables/, figures/, SUMMARY.md
# interactive: ros2 launch greenhouse_robot_mujoco arm_sim.launch.py   (MuJoCo window)
```
Raw traces and segment records (`raw/`) stay on disk only: the project .gitignore excludes `sim_results/**/raw/`.
'''
