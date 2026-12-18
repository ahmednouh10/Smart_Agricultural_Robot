# Steering-angle encoders on the front wheels: pass rules

**Written 2026-12-18, before any code or run.** Student, 2026-12-18: "Add two encoders on the two front wheels for steering angle feedback"; magnetic, model not decided,
"through a gear seems more reliable"; one ESP32 with an I2C multiplexer. Design: `docs/rnd/2026-12-18/STEERING_ENCODERS_DESIGN.md`.

**ASSUMED until the parts are chosen:** 12-bit absolute magnetic encoder (4096 counts / rev) per kingpin, gear 1:3 (encoder turns 3x the kingpin; each kingpin moves
at most 56 degrees from lock to lock (left -16.3 to +40.1), so 169 degrees of encoder, inside one turn, so the angle is unique at power-up), gear backlash 0.3 degree at the kingpin, read every 2 ms through the mux.
**Not changed:** gains, the steering linkage, the nut soft limit, the arm.

| Rule | What | Pass | Label |
|---|---|---|---|
| SE1 | Protocol | STATE carries the two raw encoder counts and a "steering encoders OK" bit; round trip exact; config hash covers the encoder numbers | independent (unit test) |
| SE2 | No steering homing | at power-up with valid encoder readings the nut position is taken from the encoders (inverse linkage table) and the steering is valid without HOME_STEER; after an E-stop as well | independent |
| SE3 | Missed steps are caught | an injected nut slip of 8 full steps is re-based on the encoders within 50 ms and the steering keeps following its plan | independent |
| SE4 | Faults | left/right angles that do not fit the linkage by more than 1.0 degree (CANDIDATE) for 100 ms, or an encoder that stops answering for 20 ms, set a fault | independent |
| SE5 | Pi reports measured angles | the two kingpin state interfaces are the calibrated encoder angles (no longer the table of the executed nut) | independent |
| SE6 | Simulated ESP32 | the encoder model (quantisation, gear backlash, 2 ms sampling) on the MuJoCo kingpins: measured minus true kingpin angle within 0.4 degree over a steering sweep | independent |
| SE7 | Nothing else broken | all existing hardware and simulated-ESP32 tests pass as before (the known `clamp_replay_131_trajectories` failure of 2026-12-16 stays as it was) | independent |

## Amendment 1 (2026-12-18, AFTER the first unit-test results)
First test run: 5 failures, one cause. One count of a 12-bit encoder through a 1:3 gear is 6.46 nut full steps (worst case of the linkage); the arm's step-loss thresholds
(re-base at 2, fault at 16 full steps) made the steering re-base on every encoder count until the "too many re-bases" fault stopped the whole robot.
Changes: (1) the steering nut gets thresholds scaled to its encoder: re-base beyond 3 counts (19.4 full steps, about 0.09 degree at the wheel), fault beyond 8 counts
(51.7 full steps, about 0.23 degree), computed by gen_hw_config.py; the arm thresholds are unchanged. (2) SE3 as written (8 full steps) is below what this encoder can see;
the test injects 30 full steps instead (above the re-base band, below the fault). Original SE3 text kept above.
(3) `FirmwareCore.EstopKeepsLiftAndEncodersButNotTheSteering` expected the steering to be lost in an E-stop; with absolute steering encoders it stays known (SE2).
The expectation now depends on whether encoders are fitted (hardware change by the student, not a relaxed test).
(4) Second run: SE4 got the step-loss fault (code 4) instead of the mismatch fault: an encoder 2 degrees off moved the measured nut beyond the step-loss limit first.
Design fix: while the two encoders disagree beyond the mismatch limit, they are not used for the step-loss re-base (one of them is wrong); the mismatch fault follows after 0.1 s.

## Amendment 2 (2026-12-18, BEFORE the simulator run, found by calculation)
The ASSUMED gear backlash of 0.3 degree at the kingpin is about 10 encoder counts (1956 counts per kingpin radian with 12 bit x 1:3); after every change of steering direction
the encoders lag by up to half of it (5 counts), more than the re-base band of amendment 1 (3 counts): false re-bases and the "too many re-bases" fault would follow.
Change: the backlash is a named setting (`motors.yaml hardware.kingpin_encoders.backlash_deg`, ASSUMED 0.3) and the nut thresholds become half the backlash + 3 counts (re-base)
and half the backlash + 8 counts (fault). Consequence for the real robot (finding): gear backlash sets how small a missed-step error the steering can catch; with 0.3 degree
the steering corrects itself only after about 0.25 degree at the wheel. A gear with less backlash (or the encoder directly on the kingpin) catches less.
SE3 injects a slip between the new re-base band and the fault limit. Sensitivity (twice the backlash in the simulation) is NOT run here (stated, open).

## Results (2026-12-18, unit tests and the firmware-in-the-loop MuJoCo test; simulation and software only, no hardware)
SE1 PASS (`Protocol.SE1_KingpinCountsAndOkBitRoundTrip`). SE2 PASS (`SteeringEncoders.SE2_*`; also after an E-stop in `FirmwareCore.EstopKeeps...`).
SE3 PASS (slip between the re-base band and the fault limit is corrected, no fault). SE4 PASS (mismatch -> fault 13; silent encoders -> fault 14).
SE5 PASS (`SteeringEncoders.SE5_*`: the reported kingpin angle follows the encoder). SE6 PASS: measured minus true kingpin angle at most 0.202 / 0.205 degree
(smooth / stepped steering sweep while rolling, with 0.3 degree backlash, 12 bit, 2 ms sampling). SE7: hardware package 39 of 39 tests pass; simulated-ESP32 package
35 of 36, the one failure is `clamp_replay_131_trajectories`, failing already on 2026-12-16 (unchanged). Real bringup dry run over the serial path: 6 controllers active,
`esp32/kingpin_ok` published.
