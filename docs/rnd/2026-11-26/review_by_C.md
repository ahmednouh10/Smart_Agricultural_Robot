# Cross-review by C (autonomy, perception, embedded, sim-to-real tooling) of reports A and B

**Date:** 2026-11-26.

**Inputs:**

- `A_arm_control_optimization.md`
- `B_base_navigation_estimation.md`
- my report `C_autonomy_perception_deployment.md`

**Method:** I read both reports in full and checked their key claims with read-only greps. Nothing was built or simulated.

**Tags:** [V] = verified in this session; [I] = my inference.

---

## 1. Agreements, and where they reinforce my findings

1. **The sim validates controllers that cannot run on the hardware.** All three of us found this independently:
   - A a.1: the effort-PID arm loop;
   - B G10: torque and nut-force commands, while the hardware takes PWM duty and steps;
   - my G7.

   This is the strongest consensus of the round. The thesis claim that only the hardware plugin needs to be swapped (`main.tex` l.239–241 [V]) is false today for both the arm and the base.
2. **The mission runs on two oracles, not one.** B G1 shows that driving and stopping use `/ground_truth` [V `mission.py` l.266–293]. My G1 shows that detection uses the manifest. Both must go before any real-robot claim, and the joint roadmap (§4) removes them together.
3. **Look-then-move makes the cut a relative problem.** This is A's "key insight" in R7, B R4.1, and my R5.
   - The cut accuracy depends on camera→TCP, backlash and step loss over the last 30 mm.
   - It does not depend on absolute DH accuracy or the absolute base pose.
   - All three of us therefore put calibration effort on the local transform and on unidirectional motion (A R5), and only centimetre-level row accuracy on the base (B R4).
4. **Monte Carlo with error injection** (A R7.4, B R6, my R6). We proposed the same tiered structure:
   - fast offline Track B / pure-Python runs;
   - a few Track A spot checks;
   - pass rules fixed before the runs;
   - runs moved off the overheating laptop.

   → **One shared framework** (§4 item 5).
5. **Step loss is handled in software by prevention, checkpoints and recovery.**
   - A R4 covers the stow-switch check, the look residual and the printed-ChArUco check.
   - B R2 covers the steering stepper (no stationary steering, homing only toward the left).
   - These match my fault table (R3) and the `position_valid` flag (R4). A's `position_confidence` and my `position_valid` are the same signal; keep one name.
6. **Firmware safety net.** We agree on all three points:
   - a 200 ms command timeout followed by a controlled deceleration and hold, not de-energisation (A R2, B R7.1, my R4);
   - speed limits enforced in several layers;
   - supervised autonomy as the operating concept while B-1 is open.
7. **Logging.** MCAP bags with the command stream, the executed steps, the IMU and the board poses (A R7.3, B R8) fit the single recording profile of my R7.

## 2. Disagreements and errors (with evidence)

### Report A

| # | A's claim | Issue | Evidence |
|---|---|---|---|
| A-1 | c.3 #1: the convex SOCP time parameterisation with a **speed-dependent** pull-out limit is "REAL VALUE". | A's own numbers make the speed term inactive. The joint speed is 43 rpm (0.7 rev/s), far below the ≈ 6 rps corner speed, so "pull-out ≈ holding" (a.3). The dynamic load angle is 2.5 mrad against a 31 mrad full step, and A R4 says contact, not dynamics, is the real step-loss cause. The SOCP therefore gives the same profile as TOPP-RA with constant limits. Its value is a thesis optimality statement, not a deployment need. | A a.3 table, Appendix A "Lag", A R4 "Prevent" |
| A-2 | R2: send (t, q, q̇) **30–50 ms ahead**, Klipper-style. | ros2_control gives the hardware interface only the **current** command each cycle. The JTC does not expose future trajectory points to `write()`. True look-ahead would bypass the JTC. Implementable form: a **fixed-latency jitter buffer**, where the setpoint of cycle k executes at t_k + L on the ESP32 clock. Side effect: the reported executed position lags by L, so `goal_time` (0.5 s [V] `controllers.yaml` l.75) must stay ≫ L, and the state used by the goal checks must be the executed one. Same idea as A's, but with a different mechanism. | [V] `controllers.yaml`; ros2_control `SystemInterface::write()` semantics |
| A-3 | R2: "Use a PREEMPT_RT kernel if available." | It is not needed once the jitter buffer exists. On a Pi 5, Ubuntu 22.04 itself is unsupported (review C-2), so an RT kernel adds bring-up risk for no gain at 100 Hz. Measure the jitter first. | review C-2; A R2's own "tolerates jitter either way" |
| A-4 | R4.1: the look-step residual is a step-loss monitor. | It only sees step loss **between** the inspect and the look poses. Loss earlier (e.g. during `OrientArmToRow`) shifts both measurements consistently and is invisible. That loss is harmless for the cut but harmful for collisions. The stow-switch check (A R4.3) must be the primary detector, with the residual as a secondary one. | [I] same FK chain in both measurements |
| A-5 (reinforced, safety) | a.4: thesis inconsistencies. | One of them is a **safety error, not just wording**. `motors.yaml` l.91 says the T8 lift is "not self-locking, drops with power off" [V]. `main.tex` l.768 and l.801 claim a non-back-drivable lead screw that "prevents the suspended arm from dropping" [V]. The hard-wired E-stop opens the motor contactor, so **pressing the E-stop drops the arm**. Software cannot hold it. Needs hardware or a student decision (out of scope). Software mitigations: keep the lift low when not working, ensure the stow pose is at the bottom, and correct the thesis safety text. | [V] grep above |
| A-6 (cross-team) | R2: the MG995 state is a filtered command. | The same applies to the **shear**. On hardware the FT5835M position is an echo, so `GripperActionController` `allow_stalling` and stall detection [V `controllers.yaml` l.89–92] can never report `stalled`. The review's M-8 and my BT `CloseShear` check would always succeed. Cut confirmation on hardware must be **visual (re-inspect)** plus time-based. | [V] |

### Report B

| # | B's claim | Issue | Evidence |
|---|---|---|---|
| B-1 | R3: move the speed PI to the ESP32 "without retuning the approved PI". | The approved PI maps speed error to **axle torque** (`DifferentialEffortController`). On the ESP32 the output is **PWM duty**. Reusing the gains needs a torque→duty map from the R8 motor identification (Kt, R, battery voltage, dead band); otherwise new gains are needed. Either way it is a gate change that **needs the student's approval**. | B G10; `differential_effort_controller.cpp` (B's citation) |
| B-2 | R4.4: re-park only **before** HoldChassis. R4.2: the row fix is measured **at** HoldChassis / OrientArmToRow. | The fix that would justify a re-park arrives after the point where re-parking is allowed. Resolution options: (a) take the parking decision from the drive-time stow-view fix (B R4.3), or (b) the student explicitly allows one "re-park before the first cut of the area". Option (b) still respects the base-stays-still rule, which forbids moving *during* an area's cuts. | B R4.2 vs R4.4; memory rule |
| B-3 | R4.2: the stem line gives lateral offset **and heading** per stop. | At the inspect distance (≈ 0.25–0.35 m), the D405 HFOV of 87° spans ≈ 0.5–0.65 m, against a plant spacing of 0.45 m (`tomato_aisle.yaml` [V]). Often only **one stem** is in view, so the heading is unobservable from one window. Use the bed edge, or two shoulder angles, or the left and right windows, or carry the heading from the gyro. | [I] FOV arithmetic |
| B-4 | R1.2: gyro bias by averaging during all of HoldChassis. | The arm swings during HoldChassis and the base rocks on its tyres. Average only during the BT's arm-still dwells (SettlePose / look). The BT knows these windows, so it can publish them. Minor. | B 1.1 (0.93 mm parked drift) |
| B-5 | G3: "no IMU in the model". | Correct [V], but it contradicts `docs/system_architecture_review.md`, which still lists `imu_link` and a Gazebo IMU (H-5). The review is stale, as in my G12. | [V] `grep imu` urdf |
| B-6 | R4.3: the stow view sees the right bed edge at 0.4–0.6 m while driving. | Plausible, but 0.6 m is beyond the D405's ideal range (≤ 0.5 m, ±2 % at 0.5 m). Motion blur at 0.2 m/s and moving frames make **time sync to odometry critical** in this mode (chrony, the image stamp). This is the one place where my "stop-and-look makes sync non-critical" argument does not hold. | D405 spec; my R5 |

## 3. Conflicts with my recommendations, and resolutions

### 3.1 One firmware and SystemInterface contract (A's timestamped queue + B's drive and stop loops + my serial SystemInterface)

**Principle:** the Pi sends a **timestamped reference stream**. The ESP32 runs **one local loop per actuator class** and reports **executed** state. There is one protocol, one SystemInterface plugin and one host-compiled firmware core shared with the sim.

| Layer | Content |
|---|---|
| Transport | USB-CDC, COBS + CRC-16, sequence numbers, 100 Hz in both directions. Handshake checks the protocol version and firmware hash. At configure, the parameters are pushed from `motors.yaml` and `steering_linkage.yaml`. |
| Clock | The ESP32 µs clock. The SystemInterface estimates the offset with an NTP-style min-RTT filter on echoed host stamps. |
| Command frame (per cycle) | For each actuator: `(t_exec = t_k + L, ref, ref_dot, mode)`, with **L ≈ 30 ms**, i.e. ≥ 3 × the measured p99 jitter. |
| Arm steppers (lift, shoulder, elbow) | `ref = q`, `ref_dot = q̇`. Cubic-Hermite interpolation onto the step timer (RMT/MCPWM, 1/16 µstep). Per-joint v/a clamps identical to `joint_limits.yaml` (A R2). |
| Steering nut stepper | Same stepper path: `ref = nut position`. The **profile generation stays on the Pi**, in the controller. B's S-curve and the "no stationary steering" gate go in one shared header, compiled into the sim controller and the Pi controller. The firmware uses the same header only as a **safety clamp**: soft limit ≥ 3 mm from the dead point, and maximum rate (B R2). |
| Wrist MG995, shear FT5835M | `ref = angle`, sent at the servo's 50 Hz frame through the calibrated µs table. State = command filtered by a servo model (A R2). Shear "cut confirmed" comes from vision, not from a stall flag (A-6). |
| Drive (SG775, one motor + differential) | `ref = carrier speed`, `ref_dot = acceleration`. The **speed PI runs on the ESP32** at 0.5–1 kHz with feed-forward, dead-band compensation and battery scaling (B R3), subject to the gain approval in B-1. **Terminal stop:** `row_drive` on the Pi produces the jerk-limited distance profile and a position correction on encoder counts, *through the same queue*. At creep speed, 10–20 ms of jitter is < 1 mm against the 20 mm gate, so no special firmware move-by-distance mode is needed. `mode = HOLD` engages B's count-based parked hold, with a dead band. |
| State frame | executed step counts per stepper; encoder counts; IMU; limit switches; E-stop state; `position_valid`; queue depth; fault codes; firmware stamp. |
| Fault semantics | A **queue underrun** or a 200 ms link loss means a decel at the maximum rate, then hold, and `CMD_TIMEOUT`. An **E-stop ISR** disables the step outputs and driver enables, opens the shear, closes the valves, latches, and clears `position_valid`. A **halt** from the Pi (BT cancel) flushes the queue and decelerates. Any fault that may lose steps clears `position_valid`, which forces re-homing. |
| Sim twin | A's MuJoCo stepper/servo plugin (A R1) and B's base emulation consume **the same command interfaces and the same interpolator code** (host build). In CI, the pty fake-ESP32 runs the same firmware core (my R4 L2). |

**ros2_control command interfaces:**

- arm: `position` + `velocity`;
- steering nut: `position`;
- servos: `position`;
- drive: `velocity`;
- GPIO for mode, valves, pump and status.

This answers B's Q1 to C ("yes: carrier velocity + nut position"), with the change that the nut profile stays on the Pi and the terminal stop loop runs through the queue.

### 3.2 D405 time-sharing (B's row and stem fix vs A's and my look-then-move)

There is no true contention. The mission is stop-and-go and sequential, and the BT owns the camera schedule.

- **One owner.** The Jetson perception server keeps `realsense2_camera` streaming (848×480 at 30 fps, `publish_tf:=false`). It offers a single `InspectWindow` action with a `purpose` field: `ROW_FIX_DRIVE | ROW_FIX_STATIC | INSPECT | REFINE`.
- **Piggyback, not extra looks.** `ROW_FIX_STATIC` uses the **first settled frames of each side's first InspectWindow**. These frames already show the stems, and the base must not move anyway. The stem and bed-edge fit is depth-only geometry on the CPU (≈ ms). It uses no GPU and adds no arm motion, so the row fix costs ≈ 0 s of mission time.
- **Priorities.** `REFINE` (cut) > `INSPECT` > `ROW_FIX_*`. YOLO runs only for INSPECT and REFINE. A failed row fix degrades to odometry + IMU; it never stops the mission.
- **Sync matters in one mode only.** `ROW_FIX_DRIVE` (stow view while creeping, B R4.3) is the only mode with a moving camera, so it needs chrony plus image stamps fused with odometry at the stamp. All other modes are gated on "arm settled + chassis held".
- **Dependencies.**
  - The row fix must be available before target selection in that area. That works with piggybacking, since target selection follows the same InspectWindow.
  - The **re-park decision** needs B-2 resolved: either the drive-time fix or the student allows one pre-cut re-park.
  - Look-then-move does **not** depend on the row fix (it is relative). The row fix serves reach, coverage and the next drive segment only.
- **Step loss and the row fix.** Camera poses come from open-loop arm forward kinematics, so arm step loss corrupts the row fix. A left-vs-right lateral inconsistency greater than the expected noise is an extra arm step-loss cue (A R4).

## 4. Proposed joint top-10 roadmap (in order, with dependencies)

| # | Work package | Owner(s) | Depends on | Exit criterion |
|---|---|---|---|---|
| 0 | **Student decisions (gate).** Open loop vs "encoder-equipped" (A [S]1); the J2 gearbox; lift drop on power off (A-5); Pi 4 or Pi 5; which IMU and encoders exist (B Q1–2); keypoint definition (my G3); approvals: stepper sim mode, jerk limits, IMU site, steering soft limit, PWM PI and feed-forward, printed ChArUco, re-park rule (B-2). | student, with A/B/C | — | a written decision list |
| 1 | **Interface control document + firmware core library + SystemInterface** (§3.1), pty fake-ESP32, MCAP recording profile. | C (A/B specify their loops) | 0 | CI: codec fuzz, timeout and E-stop state-machine tests pass; mock launch is green |
| 2 | **Deployable-controller sim modes:** A's stepper/servo plugin and position JTC; B's base velocity/PWM emulation and shared steering header; error injection. | A, B (C: interpolator) | 1 | `aisle3` passes C1–C5 with the **real** `controllers.yaml`; slip positive control passes |
| 3 | **Remove both oracles:** base stops on `/odometry/filtered` (IMU site, ZUPT, δ0; B R1/R3); wrist D405 + synthetic perception backend (my R2). | B, C | 0 (IMU site, camera approval), 2 | mission passes with no ground truth in the loop, which is used only for scoring |
| 4 | **Shared Monte Carlo error budget** on CI runners, one sampling spec. Cut chain: perception, calibration, backlash, slips (A R7.4 + my R6). Base: δ0, gyro bias, C_rr (B R6). | C (infrastructure), A, B (models) | 2, 3 | P(success) with CIs; numeric gates for the perception r95, hand-eye accuracy, stop tolerance and backlash |
| 5 | **Motion envelopes:** Ruckig jerk limits; path-exact TOPP-RA cut approach; unidirectional final approach (A R3/R5); steering soft limit and steer-hold; reverse-stable row law (B R2/R5). | A, B | 2; approvals from 0 | Monte Carlo shows 0 slips and ≤ 1 mm line deviation; reverse is stable with δ0 = ±2° |
| 6 | **BT.CPP v4 executor + skill servers + fault table.** Includes `position_valid` → retract/re-home, the stow-switch check, visual cut confirmation, camera `purpose` scheduling, the re-park rule, and a state logger compatible with `analyze.py`. | C (A/B skills) | 1, 3 | fault-injection suite passes in MuJoCo; C1 oracle green on BT runs |
| 7 | **Perception for the cut + row fix:** 2-keypoint relabel, group split, D405 on-robot test set, geometric refinement, conformal gate (my R1); stem and bed-edge fit (B R4). | C (B: row-fix spec) | 0; data capture can **start in parallel from week 1** | keypoint error in mm on the D405 test set; gate validated against item 4's budget |
| 8 | **Bench HIL and identification:** ESP32 + drivers + motors through the same launch (my R4 L4); joint backlash, k_mag and the MG995 table (A R7); motor ID, δ0, gyro Allan variance (B R8); depth error model σ_z(z). | all | 1, 2 | plant parameters fitted; sim re-run with the fitted values (A R7.3 replay) |
| 9 | **Calibration on the robot:** hand-eye + camera→TCP (my R5 / A R7.1), homing repeatability (A R6), steering zero. | C, A, B | 8 | camera→TCP < 1 mm; homing spread < 1 µstep-equivalent at the TCP |
| 10 | **Field ladder with identical analysis:** straight drive and stops → single window → potted-plant cuts → full aisle → spraying, each scored with the same MCAP analysis and compared to item 4's predictions. Safety stop-time tests (E-stop, link loss) come before any autonomous motion near people. | all | 6, 7, 9 | real success rate inside the MC-predicted CI; deviations go back to item 2 |

The critical path is 0 → 1 → 2 → 3 → 4 → 6 → 10. Item 7 is the longest single task (labelling), so it runs in parallel from the start.

## 5. Final IPM verdict (reconciling A, B and C)

All three reports agree on the core point: **no interior-point solver, and no MPC of any kind, belongs in the online loops of this robot.**

- The arm has open-loop steppers and nothing to feed back (A c.5).
- The base runs straight rows at 0.2 m/s with inactive constraints, and its error is dominated by estimation (B §3.2).
- Perception, calibration, scheduling and dosing are tiny, discrete or label-fixed problems, solved better by LM, RANSAC, enumeration or a table (C §c).

IPM does have three legitimate **offline or plan-time** roles:

1. A's convex time-optimal SOCP (Clarabel) as a benchmark and thesis optimality result. A's own numbers make the speed-dependent torque term inactive (A-1), so TOPP-RA with constant limits is the deployed method.
2. B's constrained row-change optimal control problem (CasADi + IPOPT), the one problem where the asymmetric steering limits are genuinely active.
3. Bounded identification with coupled constraints, only when `scipy least_squares` (TRF) is not enough.

IPM also already sits *inside* tools we may use (BPMPD in the original TrajOpt, HPIPM in acados). That is worth one sentence in the thesis, not an adoption decision.

**Recommendation:** one shared offline toolchain (CasADi + IPOPT + Clarabel), pinned in `~/venvs/mujoco4` (never system Python). Use it for items 1–2 above; nothing from it runs on the Pi at 100 Hz or on the ESP32.
