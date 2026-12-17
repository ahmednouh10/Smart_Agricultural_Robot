# Step 5: motion quality (design note, written 2026-12-16 before any step 5 code)

Goal: the robot does what it is told without surging, rolling back, or asking the motors for more than the limits. **No approved gain and no
joint limit changes.** Pass rules: `ros2_ws/sim_results/motion_quality/RULES.md`.

## What is wrong today (measured in step 3, 2026-12-16)
1. **Base.** `/cmd_vel` steps reach the plugin unshaped. The plugin turns the speed into a position that runs ahead at once, the ESP32 follows
   at its acceleration clamp, so the wheels overspeed to catch up (up to 69 %) and roll back after a stop. After a Pi freeze the old position is still the target.
2. **Cut approach.** The arm executes each setpoint 30 ms late on purpose (jitter buffer). The controller compares the late arm with the
   reference of now, so its 5 mm path check aborts all 54 approaches although the arm is on its path.
3. **Arm trajectories.** The planner switches the acceleration between points 0.1 s apart. The controller's spline between them asks for up to
   5.1 times the clamp on a cut approach and 1.36 times on a free move. All 131 stored trajectories are over the clamp (scratch calculation).

## What we build
| # | Change | Where |
|---|---|---|
| A | Speed ramp for the drive: 0.40 m/s2 (the recorded value; the ESP32 clamp is 1.1 times that). Position = integral of the RAMPED speed | Pi plugin, `command_shaper.hpp` |
| B | After any interruption (board stopped, or Pi gap > 60 ms = 2 x the buffer) the drive restarts from the MEASURED position and speed | Pi plugin |
| C | Steering nut: trapezoid at the planning speed (clamp / 1.1), ramp of 0.1 s. CANDIDATE | Pi plugin |
| D | Smooth timing of every arm trajectory: same path, fastest timing inside the approved limits, then a 0.10 s moving average | `smooth_timing.py`, used by `move_arm_server` |
| E | Path check with the known delay: measured(t) against reference(t - 35 ms), same 5 mm tolerances. The controller's own check stays as a backstop, widened only by what the delay explains (peak joint speed x 35 ms) | `path_monitor.py`, used by `move_arm_server` |
| F | Exact setpoint stamps (added 2026-12-16 after the first live try, rules unchanged) | `sample_clock_controller`, Pi plugin |
| G | Every trajectory starts at the controller's LAST COMMAND, not at the measured pose (added 2026-12-16, rules unchanged) | `smooth_timing.start_at`, `move_arm_server` |

**Why F.** The first live try (targets 3 and 25) still counted clamps on every moving joint, although the same trajectories pass the offline replay. The plugin
stamped a setpoint when its `read()` started; the controllers sampled it after `read()` ended, and that time varies. Calculation on the sent trajectories: 5 us of
scatter raises the peak demand from 0.91 to 1.83 of the clamp, 20 us to 3.2. The stamp is now the sampling time itself.

**Why G.** With F, target 3 fell from 1935 to 391 clamped ticks but target 25 still clamped during the whole move. The controller starts a new trajectory from the measurement,
so its reference jumps by one encoder step (about 0.5 mrad) or the servo error (1.5 mrad). The ESP32 falls behind at that moment and the move has too little spare acceleration
to catch up. Starting at the last command removes the jump: 0 clamped ticks on both targets. If command and measurement are far apart (the arm was moved or
re-homed), the measured start is kept.

**D and E are off by default** (`smooth_window_s` = 0, `reference_delay_s` = 0), so the accepted mission simulation does not change. They belong to the real-robot configuration.

## Why these choices
- **Delay 35 ms** = 30 ms buffer + about 5 ms link and encoder age. On the 54 recorded approaches the number outside the tolerance is 54 at
  0 ms, 3 or fewer between 30 and 40 ms, and lowest at 35 ms (1 of 54, ratio 1.026).
  Rejected: sending the arm "where it should be in 30 ms" (it adds jerk x 30 ms to the acceleration, about 1.2 rad/s2 here, and breaks the clamp); reporting a
  corrected position (the Pi would no longer show the measurement); only widening the tolerance (weakens the check).
- **Moving average of 0.10 s.** An average cannot exceed the limits of what it averages. Jerk is at most 2 x 2.0 / 0.10 = 40 rad/s3. It also cancels vibration at
  10, 20 Hz, inside the 7-21 Hz belt range. Cost: 0.1 s per move. The step 5 research note proposed 15 and 30 rad/s3; that would cost about 0.2 s more per move
  out of the 4 s leaf budget, so 0.10 s is my choice and the student can change one number.
- **Own timing code, not Ruckig.** MoveIt's Ruckig adapter stretches the planner's bad timing instead of replacing it, and has an open issue (moveit2 #2556). The method here
  is the published one (time-optimal path parameterisation, TOPP-RA), about 100 lines of numpy, a few ms per trajectory.

## Not in this step
Finishing every move from the same side against belt play, and two-pass homing: both need the real belt play and limit switches, so they go to step 10.
