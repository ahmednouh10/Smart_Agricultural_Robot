# Two ESP32s + wrist encoder: pass rules

Written 2026-12-15, before the code. Design: `docs/rnd/2026-12-15/TWO_ESP32_DESIGN.md`. Later changes are dated amendments that keep the original verdict visible.

| # | Check | Pass |
|---|---|---|
| B0 | Existing tests of `greenhouse_robot_hardware` and `greenhouse_esp32_sim` | same verdicts as the baseline run on the unchanged branch; no test weakened. A test that states the old hardware (one board, no wrist encoder) may be updated, listed here |
| B1 | Ownership | each axis is on exactly one board; a command for an axis a board does not own moves nothing on it |
| B2 | Swapped ports | `on_configure` fails and names both boards |
| B3 | One board silent | the plugin reports an error and the other board is held, not left running: `enabled` = 0 on it within 50 ms of the Pi detecting the loss |
| B4 | E-stop or fault on one board | the other is disabled within 50 ms; releasing the E-stop re-enables neither |
| B5 | Two clocks | with board clocks 6.4 s apart, shoulder and drive follow simultaneous references with no clamp, and the existing end-to-end tolerances hold |
| B6 | Wrist feedback | the reported wrist angle equals the plant angle within 1 encoder count (0.088 deg), including when the plant is made to sag |
| B7 | Trim, MuJoCo, honest servo | at the three step-3 T3 poses the true wrist error is <= 0.365 deg (half the 0.731 deg goal tolerance) 0.5 s after the plan stops, and its peak-to-peak over the next 5 s is <= 0.2 deg (no hunting) |
| B8 | Trim positive control | with the trim off, at least one of those poses exceeds 0.365 deg (the check can fail) |
| B9 | No creep | disabled for 10 s, and after an E-stop press and release, the wrist moves <= 0.1 deg by itself |
| B10 | Wrist fault | a blocked wrist raises `F_SERVO_TRACKING`; an unblocked move at the planning limits does not |
| B11 | Full stack | `real.launch.py transport:=fake` and the two-port simulated ESP32: controllers active, an arm goal SUCCEEDED, `/cmd_vel` moves `/odom`, 0 bad frames |

Truth = MuJoCo state. Reported = what the Pi receives. Nothing here is evidence about real hardware.

## Results (2026-12-16)

**All rules pass, in software only.** Sources: `colcon test` of the two packages, `b7_b8_wrist.txt`, `b11_fake.json`, `b11_pty.json`, `b11_mujoco.json`.

| # | Verdict | Where |
|---|---|---|
| B0 | PASS. The one baseline failure (clamp replay U11, a step 5 finding) is still there with identical lines | `colcon test` |
| B1 | PASS | `TwoBoards.B1` |
| B2 | PASS, over the real serial path, with the correct wiring as positive control | `TwoEsp32.B2` |
| B3 | PASS, also for a board that restarts | `TwoEsp32.B3`, `B3b` |
| B4 | PASS, checked after 4 cycles | `TwoEsp32.B4` |
| B5 | PASS | `TwoEsp32.B5`, `FakeEsp32EndToEnd` |
| B6 | PASS | `WristEncoder.B6`, `b7_b8_wrist.txt` |
| B7, B8 | PASS | `b7_b8_wrist.txt` |
| B9, B10 | PASS on the fake plant | `WristEncoder.B9`, `B10` |
| B11 | PASS in all three modes | `b11_*.json` |

**Tests updated for the new hardware (allowed by B0).** `test_loop_toy.cpp` and `test_clamp_replay.cpp` feed the wrist encoder in their ideal plant. Without it the firmware rightly reports an unplugged encoder. No pass limit changed.

**Corrected while testing.** The first B9 test modelled a wrist moved by hand as a permanent 20 deg sag below any command, so it ran away. It now places the joint at a fixed angle. The same failure showed that the restart from the encoder was not limited to the joint range; it is now.

**Not from this change.** Over the serial path the lift sometimes hits the firmware clamp during a smooth goal. The old one-board code does the same (2 of 5 runs, the same test on commit d28d669). Cause not known; it belongs to step 5.

**Not checked.** B10's fast move uses a fixed lag of 0.08 rad, not the MuJoCo servo. The step 3 campaign numbers (`mujoco_deployable/SUMMARY.md`) are from the old interface, without the wrist encoder.
