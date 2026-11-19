# Plan: the mobile base in MuJoCo (two tracks)

Status: PLAN ONLY, nothing executed.
- Revision 2, 2026-11-18, after the student's notes on MuJoCo's capabilities: Track B (motor in the loop, scripted
  dynamics) added; open differential as a tendon.
- Revision 1 of the same date is in git (commit 859de24).

Pass rules (§7) are fixed before any run; later changes are added as dated, labelled amendments.

## 1. Purpose

**Why MuJoCo for the base (student decision, 2026-11-18).**
- **Rolling resistance acts through the contact.** Rolling and torsional friction come from the contact model
  (`condim="6"`). The rolling coefficient is a length; the resisting torque is that coefficient times the normal force.
  - Gazebo Classic (ODE) has no such term. Rolling resistance was a fixed Coulomb friction torque C_rr · N_static · r on
    each wheel joint (`sim.launch.py`, `wheel_friction()`).
  - So the Gazebo torque did not follow load transfer, and T3 flat cruise, T5 wheel torque and T7 motor torque were
    *by construction* (VALIDATION.md §6.13).
- **The real actuator can be put in the loop.** A `general` actuator with a gear ratio, force limits and a
  velocity-dependent bias reproduces a DC motor's linear torque–speed line. Together with a tendon model of the open
  differential, the real drivetrain is simulated physically instead of being emulated in controller code.
- **Practical advantages:**
  - CPU physics, runs on this laptop;
  - built-in sensors (actuator force, joint torque, force/torque at any site, contact forces);
  - Python bindings for scripted scenarios;
  - much faster than real time, so batch sweeps of hundreds of runs are practical.

**Two tracks:**

| | Track A: ROS 2 cross-engine re-run | Track B: motor-in-the-loop dynamic analysis |
|---|---|---|
| Question | Do the Gazebo validation results (T1–T9, C1–C3) hold in a second physics engine? | What torques, currents, speeds and margins does the real drivetrain see in demanding scenarios, and how sensitive are they to the motor and to C_rr? |
| Runs through | `mujoco_ros2_control`, the **same** controllers as Gazebo (`ackermann` → `DifferentialEffortController`) | MuJoCo Python bindings, standalone (no ROS), batch |
| Drivetrain | as in Gazebo: two wheel effort joints, equal split and motor line inside the controller (same code) | physical: one DC-motor actuator on a fixed tendon (open differential), motor line in the actuator |
| Result type | pass/fail against the analytical model; MuJoCo vs Gazebo reported | cross-checked on overlap cases (pass/fail), then sweeps and scenarios reported |

**Out of scope:**
- the arm (stays on the Gazebo baseline; perception and arm work later in Isaac Sim on a GPU machine);
- Nav2;
- T10 (ODE force-dependent slip calibration, §11);
- real hardware.

## 2. Fixed inputs (unchanged)

- **Robot model:** the URDF generated from the CAD (`greenhouse_robot.urdf.xacro`): the same links, joints, masses,
  inertias and limits. CAD-only rule: no part, joint or sensor added. A tendon is a model of the existing differential,
  not a new part.
- **Motor data:** `motors.yaml`: SG775 (selected; stall torque 11.6 N·m from the datasheet since 2026-11-18,
  VALIDATION_PLAN.md §12), `ideal` source (T1–T4), the superseded candidates (Track B sweeps only), steering stepper.
- **Gazebo reference values for comparison:**
  - T1–T4 and C1–C3 (ideal source) are unaffected by the stall-torque change.
  - The Gazebo SG775 results (T5–T9) used 10.8 N·m. For a like-for-like comparison, Track A's SG775 runs are compared
    with the Gazebo SG775 re-run at 11.6 N·m (the open follow-up of VALIDATION_PLAN.md §12) if it exists; otherwise the
    stall-torque difference is stated next to each SG775 comparison.
- **Tuned parameters:** μ = 0.5 default, C_rr = 0.10, controller gains (`controllers_effort.yaml` base part), speed ramp
  0.4 m/s². No retuning without the student's approval.
- **Tank fill:** 0 and 1. Slope by tilted gravity.

## 3. Phase 0: feasibility checks (both tracks; installs need the student's approval)

| # | Question | Track | If no |
|---|---|---|---|
| F1 | Install `ros-humble-mujoco-ros2-control` (official ros-controls package, young: 0.0.x–0.1.x). Not found in the local apt index on 2026-11-18, which may be stale: `apt update`, else a source build | A | Stop Track A; Track B is unaffected |
| F2 | **Yes (runtime, 2026-11-19, run 2 of §13).** ackermann chained into DifferentialEffortController on `mujoco_ros2_control`, effort on wheels and kingpins: all six §13 rules pass. Wheel speed 1.9418 vs 1.9417 rad/s; kingpins 0.475/0.678 vs commanded 0.450/0.637 rad; timeout stop to 0.0007 rad/s. Run 1 failed rules 3-4 because of a rig defect (contacts, §13 amendment). Tendons stay outside the driver (docs) | `tools/checks/f2_mujoco/f2_result.json` | 2026-11-19 |
| F3 | Official XML reference: `condim="6"` + the third `friction` value = rolling coefficient (length), torque = coefficient × normal force | A, B | Rework §4.3 |
| F4 | Friction combination: MuJoCo uses the **maximum** of two geoms by default (ODE used the minimum). Use explicit `<contact><pair>` (or `priority`) so each tyre–ground pair has the intended μ and μ_roll | A, B | Required before T4, T8, B-scenarios |
| F5 | Measurements via ROS: wheel normal force, axle torque, ground truth (plugin sensors or `ros2_control` sensor interfaces) | A | Read contact forces offline; Track B reads them directly |
| F6 | URDF → MJCF: the package's converter or MuJoCo's URDF compiler; then the §4.1 identity check | A, B | Write the generator ourselves |
| F7 | `general` actuator on a fixed tendon: bias with velocity term, `gear`, `forcerange`, `ctrlrange` behave as §4.2 (one-joint test against the analytical motor line) | B | Model the motor in Python (torque computed per step) |
| F8 | The plugin's base *velocity* plugin is **not** used: it drives the base kinematically and would bypass the dynamics under study | A | n/a (rule) |

## 4. The MuJoCo model (one generator, used by both tracks)

**4.1 Generator.** A script writes the MJCF from the expanded URDF, per tank fill and per track variant. It is never
hand-edited.
- An identity check compares URDF and MJCF and **must** agree to 1e-6 on every mass, inertia element and COM.
- Its result is logged with the MJCF hash and the git commit.

**4.2 Drivetrain.**
- **Track A:** `motor` (torque) actuators on the two rear wheels and the two kingpins, `ctrlrange` = the URDF effort
  limits. The motor line and the equal split stay in `DifferentialEffortController`, exactly as in Gazebo.
- **Track B, open differential:** one fixed tendon L = ½ q_rl + ½ q_rr. Its velocity is the carrier (mean wheel) speed,
  and a force on it splits equally between the wheels, which is the open-differential law.
- **Track B, DC motor (datasheet model, student decision 2026-11-18):** a `general` actuator on that tendon.
  - **Command:** control u ∈ [−1, 1] is the PWM duty (the real ESP32 command).
  - **Constants**, all generated from `motors.yaml` `sg775`, whose source is
    `docs/datasheets/GF775125000_series_datasheet_103147.572.pdf`:

    | Stage | Value |
    |---|---|
    | Bare 775 motor (12 V) | stall T_s = 264.4 mN·m, no-load n_0 = 5000 rpm (ω_0 = 523.6 rad/s), no-load current I_0 = 0.6 A (datasheet; store page 0.5 A), rated 63.7 mN·m at 3750 rpm and 4.0 A, stall current 14.0 A |
    | Gearbox | i_g = 60.2 (5000 / 83 rpm), η_g = 0.73 (inferred: 0.727 from the store's rated point, 0.729 from the datasheet's 3-stage −134K entry; −60K is not tabulated) |
    | Final drive | n = 2, η_f = 0.85 (unchanged) |

  - **Torque line:** at the motor shaft, τ_m = T_s · u − (T_s / ω_0) · ω_m with ω_m = i_g · n · ω_carrier. The actuator
    `gear` = i_g · n. Gain and bias are scaled by η_g · η_f on the driving output. Result: stall torque at the gearbox
    output 11.6 N·m, the `motors.yaml` value, and the same line the Gazebo controller applies.
  - **Line check:** the datasheet's rated point lies 3.8 % below the linear line through stall and no-load, so a linear
    model is justified. M0e checks the actuator against this line.
  - **Efficiency as a torque scale** is an approximation in the braking quadrant; the report states it.
  - **Current:** I = I_0 + τ_m / k_t, k_t = T_s / (I_stall − I_0) = 19.7 mN·m/A (from the rated point: 18.7, 5 % apart;
    both reported), derived per step for the battery and driver figures.
- **Track B, steering:** kingpins as position actuators with `forcerange` = the stepper pull-out torque at the joint
  (`motors.yaml` steering).
- **Arm (both tracks):** in the model (its mass and COM change the wheel loads), held by actuators at a scenario-defined
  configuration (home, or extended for §6 B4).

**4.3 Wheel–ground contact (both tracks).**

| Quantity | Gazebo (now) | MuJoCo |
|---|---|---|
| Sliding friction | μ, minimum of tyre/soil | μ per explicit tyre–ground pair (F4) |
| Torsional friction | patch radius 0.02 m | μ · 0.02 · 3π/16 (same formula), `condim="6"` |
| Rolling resistance | joint friction torque C_rr · N_static · r | contact rolling coefficient μ_roll = C_rr · r (= 0.10 × 0.103 = 0.0103 m). Wheel-joint `frictionloss` = 0, so it is **not counted twice** |
| Contact stiffness, damping | kp = 5e5 N/m, kd = 3000 N·s/m | `solref` direct mode (negative = stiffness, damping) if F3/F6 confirm it, else time-constant form matched to these values. MuJoCo contacts are soft (small penetration): C3 still checks the sensitivity |

**4.4 Solver.**
- Timestep 1 ms (C1 halves it); integrator, cone type (elliptic) and iterations are logged.
- Track A: `controller_manager` at 1000 Hz.
- Track B: controller at 1000 Hz in the Python loop.

## 5. Gate controls (both tracks; nothing else runs until these pass)

- **M0a static loads:** at rest, flat. N_r and N_f match the analytical model within ±10 %.
- **M0b rolling resistance, positive control:** steady 0.2 m/s on the flat, ideal source. Total resistance =
  C_rr · M · g within ±10 %, empty and full.
- **M0c rolling resistance, negative control:** M0b with μ_roll = 0. Resistance falls below 10 % of M0b's (no hidden
  joint friction, no double counting).
- **M0d load following:** 5° start. Per wheel, rolling torque / (N · r) = C_rr within ±10 %. This is impossible in
  Gazebo by construction.
- **M0e motor model (Track B):**
  - a one-joint test against the analytical line: stall torque, no-load speed and the operating point at rated torque
    within ±5 % of `motors.yaml`;
  - the tendon split: L/R wheel torque ratio 1 ± 0.02 with unequal wheel speeds.

If a control fails: stop, report its data, and do not run the tests that depend on it.

## 6. Test matrix

**Track A (same runs as Gazebo; VALIDATION_PLAN.md §5 and §11):**

| Test | MuJoCo runs | Note |
|---|---|---|
| T1 static loads | empty, full × 0°, 5° | |
| T2 load transfer, 5° start | empty, full | |
| T3 axle torque | flat cruise, flat start, 5° start, 5° steady; empty, full | flat cruise now **independent** |
| T4 traction threshold, 5° | μ 0.40 → 0.10 step 0.02, empty, full (32) | needs F4 |
| T5 paper E1, 120.8 s | SG775, empty, full, μ 0.4 | wheel torque now independent |
| T6 paper E2, rated torque | μ 0.5 / 0.4 / 0.3 | |
| T7 SG775 operating points | flat cruise, 5° start/climb; empty, full | motor torque now independent |
| T8 open differential, low grip | full, μ_low 0.15 and 0.10 | needs F4 |
| T9 drawbar pull | ideal μ 0.3/0.4/0.5 empty/full; SG775 μ 0.4 | rolling resistance under drawbar load transfer |
| C1 / C2 / C3 | step 0.5 vs 1 ms; 3 repeats; contact stiffness ½ and 2× | C2: MuJoCo is deterministic, so any spread is a finding |

**Track B (Python, batch; motor in the loop):**
- **B0 overlap cross-check (pass/fail):** flat cruise, flat start and 5° start, empty and full, SG775. Track B axle
  torque, speed and N_r must agree with Track A and with the analytical model within ±10 %. This guards against
  differences from the simplified Python controller and the physical drivetrain.
- **Scenarios (reported, not pass/fail):**

| # | Scenario | Variations |
|---|---|---|
| B1 | slope start and climb | 0°, 3°, 5°, 7°; empty, full |
| B2 | bump / threshold crossing at 0.2 m/s | height: to be set by the student (§12), one or both wheels |
| B3 | emergency stop and restart on the slope | 5°, full |
| B4 | arm extended (COM shift) during a start | arm folded vs home pose stretched straight forward (student, 2026-11-19); empty, full |
| B5 | unequal grip (open differential) | μ_low 0.10–0.30 on one rear tyre |
| B6 | drawbar / towing | rising pull to stall, μ 0.3–0.5 |

- **Sweeps (reported, sensitivity):**
  - motor candidates from `motors.yaml` (SG775 and the superseded entries) on B1 and B6;
  - C_rr 0.05–0.15 on B1, B3 and B6;
  - μ 0.3–0.5.
- **Outputs per run:**
  - motor torque, speed and current vs time;
  - operating points drawn on the motor line;
  - margins (peak/stall, continuous/rated);
  - wheel loads, slip, energy per run;
  - logged with the MJCF hash and git commit.
- **Figures in the style of the reference paper's Adams analysis** (torque vs time per scenario), generated by script.

## 7. Pass rules (fixed before the runs, 2026-11-18)

- **Track A:** the VALIDATION rules, unchanged:
  - independent quantities ±10 % of the analytical model;
  - T4 threshold within one μ step (0.02) of the traction-only prediction;
  - T9 DP_max and ΔN_r ±10 %;
  - C1–C3 changes < 2 % (C3: within one μ step).
  - The quantities that were *by construction* in Gazebo (T3 flat cruise, T5 wheel torque, T7 motor torque) are judged
    as **independent** in MuJoCo.
- **Controls:** §5 rules.
- **Track B:** B0 ±10 %. B1–B6 and the sweeps are reported, not pass/fail; they inform, they do not re-select the motor.
  A motor re-selection, if the data suggest it, is the student's decision, with the VALIDATION_PLAN.md §7 rules.
- **MuJoCo vs Gazebo:** reported for every Track A quantity, not a gate. Differences above 10 % are explained (contact,
  rolling resistance, friction combination).

## 8. Order of work

1. Phase 0 (F1–F8).
2. Generator + identity check.
3. Gate controls M0a–M0e.
4. **Track B first** (it runs standalone, needs no plugin, gives the dynamic figures), starting with B0.
5. Track A (once F1/F2 pass).
6. Report.

Each step is committed. This plan (with the pass rules) is committed before the first run.

## 9. Deliverables

- Package `greenhouse_robot_mujoco`: MJCF generator, launch (Track A, with the stale-simulation guard and
  shutdown-on-failure handler), config.
- `tools/mujoco_base/`: controls, Track B scenarios and sweeps, analysis.
- `sim_results/mujoco_base/`: summary JSON and figures (raw arrays ignored by git).
- A report built by script (no hand-typed numbers):
  - the model / MuJoCo / Gazebo table (as VALIDATION.md §6.13);
  - the controls;
  - the Track B scenarios and sensitivity figures;
  - what changed because rolling resistance now follows the load.

## 10. Known limitations (stated before the runs)

- C_rr = 0.10 stays an **input** (VALIDATION T11). MuJoCo changes how rolling resistance acts (load-following), not its
  value. The field towing test is the real validation.
- **The DC-motor line is linear.** The datasheet supports it (rated point within 3.8 %). The bare-motor constants come
  from the datasheet, but **the −60K gearbox is not tabulated**: its ratio (60.2) and efficiency (0.73) are inferred,
  and they agree with the store's rated point to within 1 %. A locked-rotor test on the real motor remains the
  definitive check. Efficiency as a torque scale is approximate in braking.
- **Track B's controller is a Python port** of the speed loop. B0 checks that it matches; scenario results carry this
  caveat.
- MuJoCo soft contact and ODE contact differ. A disagreement between engines is evidence about the engines, not
  automatically about the robot.
- Tyre deformation, soil sinkage and bulldozing are modelled by neither engine. T10's ODE slip calibration has no MuJoCo
  equivalent.
- `mujoco_ros2_control` is young (0.0.x–0.1.x); rough edges are expected (Phase 0).

## 11. Phase 0 answers (filled in during execution)

**Environment (fixed 2026-11-19; both tracks on the same MuJoCo, student decision):**
- **MuJoCo 4.0.1 on both tracks.**
  - **Track A:** `mujoco_vendor` 0.1.2 built from source in `~/mujoco_ws` with `MUJOCO_VERSION` "4.0.1" (was 3.12.0). It
    overrides `/opt/ros/humble` when `~/mujoco_ws/install/setup.bash` is sourced; `libmujoco_ros2_control.so` links
    `libmujoco.so.4.0.1` (ldd).
  - **Track B:** Python 3.12.13 venv `~/venvs/mujoco4` (uv-managed Python), `mujoco==4.0.1`, NumPy 2.5.5.
- **Python:** MuJoCo 4.x requires Python ≥ 3.11 (PyPI metadata). The system Python 3.10.12 (ROS Humble) is unchanged,
  so Track B runs in the separate environment and exchanges data with Track A through files.
- **`mujoco_ros2_control`:** 0.1.4+ (`main` 89cfcc9), source build in `~/mujoco_ws`, `CMAKE_BUILD_TYPE=Release`.
- **Sourcing order:** `/opt/ros/humble` → `~/mujoco_ws/install` → `Assem6_urdf/ros2_ws/install`.

| # | Answer | Source | Date |
|---|---|---|---|
| F1 | **Yes (source build).** 5 packages built; plugin `mujoco_ros2_control/MujocoSystemInterface` registered; headless demo: 4 controllers active, `/joint_states` 50 Hz, sim time on `/clock`, position command 0.5/0.3 → 0.505/0.300. Same on MuJoCo 3.12 and 4.0.1. The apt binary is not in the Humble index used here | build logs, demo run | 2026-11-19 |
| F2 | **Partly.** Docs: `effort` command interfaces are native for `motor`/`general` actuators; tendons are not controllable through the driver (as planned: Track A keeps the split in `DifferentialEffortController`); the package's own `ros2_control_node` must be used. **Open:** chained effort controllers with this robot (first Phase-1 runtime test) | `mujoco_ros2_control/docs/hardware_interface.rst` | 2026-11-19 |
| F3 | **Confirmed numerically (smoke test).** Wheel r = 0.103 m on a plane, `condim="6"`, μ_roll = 0.0103 m: deceleration 0.652 m/s² vs theory (μ_roll g / r)/(1 + I/mr²) = 0.654 (0.3 %); μ_roll = 0 gives 0.0003 m/s². Identical on 3.17.0 and 4.0.1. The official XML reference is still to be cited in the report | `mj_check.py` smoke test | 2026-11-19 |
| F4 | Open: friction combination (max by default), explicit pairs needed | | |
| F5 | **Partly.** The plugin publishes free-joint odometry (ground truth) and maps MJCF force/torque sensor pairs to ROS sensors; wheel normal forces still to be wired | docs | 2026-11-19 |
| F6 | **Direct URDF import is not usable as-is:** it loads (13 bodies, 12 joints) but with a fixed base (no free joint), the base-fixed parts are fused into the world (moving mass only 7.44 kg of 35.6 kg), mimic joints are uncoupled, and there are no actuators or contact parameters. **The generator of §4.1 is required** | URDF load test | 2026-11-19 |
| F7 | **Works (smoke test).** `general` actuator on a fixed tendon (½, ½): stall output 0.2644 = datasheet, wheel torque split L/R = 1.000. Identical on 3.17.0 and 4.0.1 | `mj_check.py` | 2026-11-19 |
| F8 | Rule (base velocity plugin not used) | plan | 2026-11-18 |

## 12. Decisions needed from the student before Phase 1

1. ~~Install approval~~ **Resolved 2026-11-19:** source builds and the Python environment, MuJoCo 4.0.1 on both tracks (§11).
2. ~~Rolling coefficient~~ **Resolved 2026-11-19:** μ_roll = C_rr · r = 0.0103 m accepted.
3. ~~Motor model~~ **Resolved 2026-11-18:** the datasheet model of §4.2 (bare 775 motor × 60.2:1 gearbox at 0.73 ×
   2:1 final drive at 0.85, PWM duty command, current from k_t). `motors.yaml` stall torque updated to 11.6 N·m.
4. **B2 bump height(s)** and which wheels: open. **B4 "arm extended" resolved 2026-11-19:** the arm in its home pose,
   stretched straight forward (q = 0, along +x), **not** sideways.
5. ~~If F2 fails~~ **Not needed:** F2 passed on 2026-11-19 (§13).
6. ~~T10~~ **Resolved 2026-11-19:** skipped.

## 13. F2 runtime test (pass rules fixed 2026-11-19, before the run)

**Question:** do the base controllers run unchanged on `mujoco_ros2_control`? That is `ackermann_steering_controller`
chained into `greenhouse_robot_controllers/DifferentialEffortController`, which commands **effort** on the two rear
wheels and the two kingpins.

**Rig (not a physics test):**
- the robot URDF imported by MuJoCo with the base fixed (§11 F6), so the wheels spin in the air;
- `motor` actuators (`ctrlrange` = URDF effort limits) on the 4 driven joints; front wheels state-only;
- controller parameters = the base part of `controllers_effort.yaml` with the `motors.yaml` drive data (as
  `sim.launch.py` `motor_setup()`), `controller_manager` 1000 Hz, timestep 1 ms, `headless`.
- Files: `tools/checks/f2_mujoco/`.

**Pass rules (all must hold):**
1. `joint_state_broadcaster`, `differential_effort_controller` and `ackermann_steering_controller` all reach `active`,
   with ackermann claiming the differential controller's reference interfaces (chained).
2. The 4 effort command interfaces are claimed.
3. `/cmd_vel` 0.2 m/s straight (published for 3 s): the mean rear-wheel speed reaches 0.2 / 0.103 = 1.94 rad/s
   within ±5 % (wheels unloaded in the air).
4. `/cmd_vel` with a turn (0.2 m/s, 0.3 rad/s): both kingpins turn to the same side as the ackermann steering
   command, within ±10 % of the commanded angles read from the controller.
5. Effort commands never exceed the URDF effort limits (wheel 9.86 N·m, kingpin 13.73 N·m).
6. `/cmd_vel` stops: within 1 s after the 0.5 s reference timeout, the wheel speed falls below 5 % of 1.94 rad/s
   (the timeout propagates through the chain).

**Stop condition:** if rule 1 fails (controllers do not load or chain), F2 = no. Report it, and ask for the fallback
decision (§12 item 5) before any further work.

**Amendment to §13 (2026-11-19, after run 1; rig correction, the pass rules are unchanged):**
- **Run 1 result:** rules 1, 2, 5 passed (controllers active and chained, effort claimed, efforts within limits).
  Rules 3 and 4 failed: wheels and kingpins did not move although the controllers commanded the full torque
  (9.86 / 13.73 N·m). Rule 6 passed only trivially (nothing was moving).
- **Diagnosis:** with the base fixed, the URDF import fuses the chassis into the world, and MuJoCo does not filter
  world-vs-child contacts. The wheel collision boxes overlap the chassis boxes by 48–83 mm (16 contacts at rest),
  which locked every wheel. With contacts disabled, 2 N·m spins a wheel to 127 rad/s in 0.5 s and turns a kingpin to
  0.70 rad. The rig did not meet its own premise ("wheels free in the air").
- **Correction:** contacts disabled in the rig MJCF (no ground is needed). The test is re-run with the same six rules.
- **Consequence for Phase 1 (generator, §4):** the URDF collision boxes of the wheels overlap the chassis. The
  generator must add explicit contact exclusions for these pairs (as the MoveIt SRDF does), or the free-base model
  will jam the same way.

**Run 2 (2026-11-19, corrected rig): all six rules PASS** (`tools/checks/f2_mujoco/f2_result.json`). **F2 = yes.**
- Rule 6 is now meaningful: the wheels were turning at 1.94 rad/s before the stop.
- The kingpins overshoot by about 6 % (within ±10 %); they are unloaded in the air, with no tyre friction.

## 14. Phase 1 log (2026-11-19)

**Generator written:** `src/greenhouse_robot_mujoco/scripts/generate_mjcf.py` (URDF → MJCF, one link = one body, Track A
and Track B) and `scripts/check_mjcf.py` (identity + sanity). Inputs: `config/mujoco_model.yaml`.

**Identity check (§4.1 rule): PASS on both tracks.**
- All 17 links with mass match the URDF in mass, centre of mass and inertia tensor to 1e-6.
- Total mass 35.604 kg (empty tanks).
- No robot–robot contacts at the home pose: the SRDF exclusions resolve the wheel–chassis overlap found in the F2 rig.
- Track B motor: stall 9.876 N·m per wheel (URDF 9.86; the 0.17 % comes from rounding the 60.2:1 ratio), no-load speed
  523.6 rad/s.

**Amendment to §4.3, contact stiffness (2026-11-19, before any gate test):**
- **Finding:** the planned direct form solref = (−kp, −kd) = (−5e5, −3000) is **not** a spring in N/m. MuJoCo's direct
  form is in acceleration units and mass-scaled. In the drop test the robot was launched 2 m on landing.
- **Alternatives tested:** all stable, with the robot settling to Σ N = m·g = 349.3 N exactly:
  - mass-normalised direct (−kp/m_w, −kd/m_w): sinkage 0.01–0.03 mm;
  - time constant 0.005 s: sinkage 0.02–0.05 mm;
  - MuJoCo default time constant 0.02 s, critical damping: sinkage 0.25 (rear) – 0.50 (front) mm.
- **No setting reproduces Gazebo's linear spring** (N/kp ≈ 0.15–0.2 mm per wheel): MuJoCo scales contact stiffness by
  the effective mass at each contact.
- **Provisional default:** time constant 0.02 s, critical damping (MuJoCo's recommended form), pending the student's
  decision.
- C3 (contact sensitivity) will vary the chosen MuJoCo parameter ×½ and ×2 instead of kp.
- Static loads, rolling resistance and traction thresholds are insensitive to it (sub-millimetre sinkage in every
  case); transients (B2 bump, B3 e-stop) are not.

**Preview of M0a (not the formal gate run):** settled flat, empty tanks, both tracks:
- N_r = 96.6 + 102.9 = 199.5 N (model 199.7, Gazebo 199.4);
- N_f = 71.9 + 77.9 = 149.8 N (model 149.5, Gazebo 149.7).
