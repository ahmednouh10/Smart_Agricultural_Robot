# Pass rules of step 5, motion quality (fixed 2026-12-16, before any step 5 code or run)

Design: `docs/rnd/2026-12-16/STEP5_MOTION_DESIGN.md`. Everything not named here follows `sim_results/mujoco_deployable/RULES.md` with its amendments A1-A13
(run validity V4/V6/V7/V9, thermal guard, T, A, B, C, D, E, F rules). No approved gain and no joint limit is changed. Changes to this file are dated amendments that keep the first verdict.

## Unit and offline rules
| ID | Rule | Pass |
|---|---|---|
| U1 | Speed ramp: step 0 -> 0.3 m/s -> 0 -> -0.3 | acceleration <= 0.40 m/s2, position never moves against the commanded direction, stop distance v2/(2a) +-2 % |
| U2 | Restart from the measured position and speed after (a) board stopped, (b) Pi gap 0.5 s | first setpoint within 1 mm + v x 10 ms of the measured position; no backward reference |
| U3 | Pi gap of 20 ms (normal jitter) | no restart |
| U4 | Steering trapezoid, full stroke and a reversal half-way | speed and acceleration within limits, final error < 1 um, overshoot < 1 um |
| U5 | All 131 stored trajectories re-timed, sampled as the controller does, fed to the real firmware core | `clamp_count` = 0 in 131 of 131 |
| U6 | Same end points; path of cut approaches | ends exact (< 1e-9); line deviation <= 1.0 mm on all 54 |
| U7 | Duration | free moves at most 0.15 s longer each; mean cut approach not longer |
| U8 | Path monitor on the recorded approaches | delay 0: trips on all 54 (positive control); an injected joint error of 2 x tolerance trips within 50 ms |
| U9 | Defaults | with the two parameters at 0, `move_arm_server` sends exactly the messages it sent before; all existing tests pass unedited |

## Simulation rules (honest actuators, two boards, real stack)
| ID | Run | Pass |
|---|---|---|
| M1 | base drive, empty and full | A1, A3, A4, B4, B5, F1, F2 pass (step 3: all have fails) |
| M2 | base watchdog (Pi frozen 0.5 s at 0.2 m/s) | backward speed never beyond -0.01 m/s; overshoot after the restart <= 10 % |
| M3 | base steer, empty and full | D rules of the record; D7 <= 50 %. No rule that passed in step 3 fails |
| M4 | T5 on all 54 targets WITH the path check E running live | P1-P5 as in the record and `clamp_count` = 0; the step 3 comparison is 0 of 54 |
| M5 | Positive control: one target with a 0.01 mrad tolerance | the monitor cancels the goal |
| M6 | T6, 23 transits | all rules INCLUDING the clamp rule |
| M7 | Smoke cut, two leaves, with D | same rules as step 3 |

## Predictions, fixed now
(a) M1: A1 near 0.40, overshoot under 5 %. (b) M4: accuracy stays at about 0.3 mm median; motor load falls but M2b.2 target 25 may still pass 50 %, which is a FAIL of P5 and is reported as such.
(c) M3: D7 is the rule I am least sure about, because its cause was not found in step 3.

## Log (no rule changed)
**Iteration 1, 2026-12-16 03:16 (`iteration1/`).** M2, M5, M7 pass; M1, M3, M4, M6 fail. Causes found and changed in the code, then the whole campaign is repeated:
- M4, M6: 2 of 54 approaches and 2 of 23 transits had about 20 clamped ticks, once a minute. Suspect (to be confirmed by the repeat): Linux interrupts the plugin between its two clock readings. The clocks are now read again when that happens.
- M3: D7 passes (55 % -> 27 %), but D5 at +30 degrees settles in 4.028 s (limit 3.973 s). The limit was computed with the nut at the ESP32's clamp speed (9.17 mm/s), the Pi now plans at the planning speed (8.34 mm/s).
  The ramp I had chosen (0.1 s) is shortened to 0.03 s.
- M1: with full tanks the robot starts late and catches up too fast (A1 0.447-0.485 m/s2, limit 0.44; B5 -0.40 N m). The drive acceleration now builds up over 0.2 s when speeding up. Braking is unchanged. No gain is changed.
- Clock rule V7 failed on one arm run: the offset estimate contained half of the time STATE waits in the Pi's serial buffer. Fixed in `ClockSync`.

**Iteration 2, 2026-12-16 03:48 (`SUMMARY.md`).** M2, M4, M5, M6, M7 pass; M1 and M3 fail. The two suspected causes (interrupted clock reads, serial-buffer wait) are consistent with the repeat: no clamped tick
on any graded move, V7 passes in all nine runs. No further change is made to pass the two open rules:
- M1: A1 and B5 with full tanks. The soft start improved B5 (-0.40 -> -0.25 N m) but not A1. The rest is the CANDIDATE drive loop, whose feed-forward fits the empty robot; gains are the student's decision.
- M3: D5 at +30 degrees, 3.991 s against 3.973 s. Proposed amendment, NOT applied: compute the limit with the planning speed (travel / 8.34 mm/s + 0.3 s).
- Prediction (a) was right for empty tanks only (full: 0.44-0.48 m/s2, overshoot under 5 % in both); (b) target 25 now passes P5; (c) D7 passes, D5 does not.
