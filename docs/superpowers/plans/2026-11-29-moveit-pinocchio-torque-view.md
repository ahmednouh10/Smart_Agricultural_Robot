# MoveIt 2 + Pinocchio Torque View Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** One launch command that opens MoveIt 2 (mock motors) and its RViz2 MotionPlanning panel together with a live Pinocchio torque/motor-load view and a per-motion OK/OVER verdict.

**Architecture:**
- **Pure-Python core:** JTC-equivalent spline resampling, the torque/motor model and the monitor logic. These are unit-tested without ROS.
- **Thin rclpy node:**
  - subscribes to `/arm_controller/controller_state` (live) and `/display_planned_path` (verdict at Plan time);
  - publishes markers, torques and loads;
  - writes a session log.
- **Launch file:** includes the existing `mock_moveit.launch.py` (rviz:=false) and starts RViz2 with the project's `moveit.rviz` plus a MarkerArray display.

**Tech Stack:** ROS 2 Humble, MoveIt 2.5.10, joint_trajectory_controller 2.54.1, Pinocchio 4.1.0 (system Python 3.10), pytest 6.2.5, NumPy.

**Spec:** `docs/superpowers/specs/2026-11-29-moveit-pinocchio-torque-view-design.md`

All paths below are relative to `ros2_ws/tools/pinocchio_dynamics/` unless they start with `ros2_ws/` or `docs/`.

## Global Constraints
- **No change** to existing gains, joint limits, MoveIt configs, controllers, `motors.yaml` or the MoveIt launch files. Only new files are added.
- **Torque model:** Pinocchio built from the **MJCF** (`common.load_arm()`), never from the URDF.
- **Numbers from `../../sim_results/pinocchio_dynamics/results.json`:**
  - from `meta.actuator`: `r`, `eta`, `rated`, `holding`, `rotor_J`, `pullout_zero_speed`, `coulomb_assumed`;
  - from `tool_force`: `F_design`.
  - No hand-typed motor numbers.
- **Default load case = design:** |τ_motion| + F·lever + Coulomb, with F = `F_design` (2 N), worst axis (RULES A2). `tool_force:=0` gives motion only. The active case is always printed in the RViz title text.
- **100 % = sizing allowance** (`rated`: 50 % of holding for the steppers, 50 % of stall for the servo). Load ≥ 1.0 → **OVER**.
- **Pull-out (steppers only):** T_po(ω) = holding·(1 − |ω_motor| / `pullout_zero_speed`). PLACEHOLDER, labelled as such on screen.
- **Live history:** 8 s. **Verdict resampling:** dt = 1 ms.
- **Session log:** `~/.ros/pinocchio_moveit_sessions/<YYYYmmdd-HHMMSS>.csv`.
- **RViz:** `__GLX_VENDOR_LIBRARY_NAME=mesa`, `__EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/50_mesa.json`, `nice -n 10`.
- **Tests and smoke runs:** `ROS_DOMAIN_ID=81`. Wait for the CPU (hwmon `k10temp`) to be ≤ 70 °C before heavy runs.
- **Commits:** on branch `pinocchio-dynamics`, with trailer `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`.
- **Environment for every command:** `source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash`.

## Review Focus
1. **Joint order.** A planned trajectory or controller state may list joints in a different order, or include extra joints. Map arm joints by name; extra joints are ignored. *Owner:* Task 1 (`test_resample_reorders_and_ignores_extra_joints`), Task 3 (`test_live_sample_reorders_joints`).
2. **Missing derivatives.** Trajectory points may lack accelerations (or velocities), e.g. with other planners. Fall back as the JTC does: quintic → cubic → linear. *Owner:* Task 1 (`test_cubic_when_no_accelerations`, `test_linear_when_positions_only`).
3. **Empty reference fields.** `controller_state.reference.accelerations` or `velocities` may be empty while holding. Treat them as zeros and never crash. *Owner:* Task 3 (`test_live_sample_empty_derivatives_are_zero`).
4. **Missing arm joint.** A DisplayTrajectory without one of the 4 arm joints, or with < 2 points, gives no verdict, a single warning, and no exception. *Owner:* Task 3 (`test_plan_missing_joint_is_skipped`, `test_plan_single_point_is_skipped`).
5. **Several segments.** A DisplayTrajectory may contain several `trajectory` entries. Concatenate them in time, so the verdict covers the whole motion. *Owner:* Task 3 (`test_plan_concatenates_segments`).

---

### Task 1: JTC-equivalent trajectory resampling

**Files:**
- Create: `jtc_spline.py`
- Test: `test/test_jtc_spline.py`

**Interfaces:**
- Produces: `resample(joint_names: list[str], points: list[dict], dt: float = 1e-3) -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]`
  - **Inputs:** `points` has keys `t` (float s), `positions`, `velocities`, `accelerations` (lists, possibly empty).
  - **Returns:** `(t, q, qd, qdd)` in `common.ARM` order: `t` of shape (n,), the others (n, 4), sampled every `dt` including both ends.
  - **Raises** `ValueError` if an arm joint is missing or there are fewer than 2 points.
- Produces: `points_from_msg(jt: trajectory_msgs.msg.JointTrajectory, t0: float = 0.0) -> list[dict]` (converts `time_from_start` to float and adds `t0`).

- [ ] **Step 1: Write the failing tests**

```python
def test_quintic_reproduces_endpoints_and_derivatives():   # 2 points with pos/vel/acc -> sample at t=0 and t=T equal the given q, qd, qdd (atol 1e-12)
def test_quintic_matches_common_quintic():                 # rest-to-rest points (vel=acc=0) -> equals common.quintic(q0, q1, T) at every sample (atol 1e-12)
def test_cubic_when_no_accelerations():                    # pos+vel only -> endpoints match pos/vel; qdd piecewise linear (third derivative constant per segment)
def test_linear_when_positions_only():                     # pos only -> qd constant = dq/T, qdd == 0
def test_resample_reorders_and_ignores_extra_joints():     # names [elbow, right_blade_joint, lift, wrist_pitch, shoulder] -> columns in common.ARM order, blade ignored
def test_missing_arm_joint_raises():                       # no wrist_pitch_joint -> ValueError
def test_fewer_than_two_points_raises():                   # one point -> ValueError
```

- [ ] **Step 2: Run and confirm they fail**

Run: `cd ros2_ws/tools/pinocchio_dynamics && python3 -m pytest test/test_jtc_spline.py -q`. Expected: errors such as "No module named jtc_spline".

- [ ] **Step 3: Implement `jtc_spline.py`**

Per segment [t_k, t_{k+1}]:
- with positions, velocities and accelerations at both ends: the quintic Hermite (6 coefficients from p, v, a at both ends; same as the JTC);
- with positions and velocities only: the cubic Hermite;
- with positions only: linear.

Use the lowest level available at both ends of the segment. Sample with `np.arange(0, T, dt)` plus the exact end point.

- [ ] **Step 4: Run the tests.** Expected: 7 passed.

- [ ] **Step 5: Commit.** `git commit -m "MoveIt torque view: JTC-equivalent spline resampling"`

---

### Task 2: Arm torque and motor-load model

**Files:**
- Create: `torque_model.py`
- Test: `test/test_torque_model.py`

**Interfaces:**
- Consumes:
  - `common.load_arm()`, `common.ARM`, `common.OUT`;
  - `analyze.Actuators(mot, rotor_j)` — construct it from `results.json` values, not `motors.yaml` + `arm_model`; add a classmethod `Actuators.from_results(meta_actuator: dict)` in `analyze.py` that fills `r`, `eta`, `rated`, `hold`, `Jr`, `w0`;
  - `analyze.tool_terms(model, data, q[None, :])`.
- Produces:
  - `@dataclass Sample` with fields:
    - `tau_motion: np.ndarray` (4,): RNEA + damping;
    - `tau_case: np.ndarray` (4,): ≥ 0, the magnitude for the active load case;
    - `motor_torque: np.ndarray` (4,);
    - `motor_speed: np.ndarray` (4,), rad/s;
    - `load: np.ndarray` (4,): motor_torque / rated;
    - `load_pullout: np.ndarray` (3,): steppers only.
  - `@dataclass Verdict` with fields:
    - `duration: float`;
    - `peak_load: np.ndarray` (4,), `peak_load_pullout: np.ndarray` (3,), `peak_tau_case: np.ndarray` (4,);
    - `over: list[str]` (short names from `common.SHORT` whose peak_load ≥ 1.0);
    - `speed_pct: float` (peak over joints of |q̇|/v_max × 100, v_max from `common.limits()`: the effective speed setting of the motion);
    - `ok: bool`;
    - `tool_force: float`.
  - `class ArmTorqueModel(results_path: str = <common.OUT>/results.json)` with:
    - `.F_design: float`;
    - `.sample(q, qd, qdd, tool_force: float) -> Sample`;
    - `.verdict(t, q, qd, qdd, tool_force: float) -> Verdict` (arrays (n,) and (n, 4)).

- [ ] **Step 1: Write the failing tests**

```python
def test_motion_only_equals_rnea_plus_damping():          # tool_force=0: tau_motion == pin.rnea(red, d, q, qd, qdd) + red.damping*qd (atol 1e-12) and tau_case == |tau_motion| + coulomb
def test_design_case_matches_analyze():                    # F=2: tau_case == |rnea+damp| + 2*max_axis|J_tcp| + coulomb, computed in the test with analyze.tool_terms (atol 1e-12)
def test_load_uses_rated_allowance():                      # load == Actuators.motor_mag(tau_case, qdd) / rated
def test_pullout_load_grows_with_speed():                  # same torque, higher shoulder speed -> larger load_pullout[1]
def test_verdict_flags_over():                             # trajectory whose shoulder load peaks > 1 -> "shoulder" in over, ok False; tool_force=0 slow move -> ok True
def test_verdict_matches_results_json_target():            # target 11 quintic (common.quintic, T from results.json) with F_design -> peak_load == results.json targets[11].util_design (rtol 1e-6)
```

- [ ] **Step 2: Run and confirm they fail.** Command: `python3 -m pytest test/test_torque_model.py -q`.

- [ ] **Step 3: Implement**
  - `Actuators.from_results` in `analyze.py`. This is an additive change only; the existing behaviour of `analyze.py` stays unchanged.
  - `torque_model.py`. The verdict loops `sample()` over the rows.

- [ ] **Step 4: Run the tests.** Expected: 6 passed. Also re-run `python3 analyze.py`, then `git diff --stat ../../sim_results/pinocchio_dynamics/results.json`. Expected: no numeric change, apart from date/git fields (proves the additive change).

- [ ] **Step 5: Commit.** `git commit -m "MoveIt torque view: torque/motor-load model shared with the report"`

---

### Task 3: Monitor core (no ROS) and the rclpy node

**Files:**
- Create: `moveit_torque_monitor.py` (contains `MonitorCore`, `build_markers()` and the node `main()`)
- Test: `test/test_monitor_core.py`

**Interfaces:**
- Consumes: `ArmTorqueModel`, `Sample`, `Verdict` (Task 2); `resample`, `points_from_msg` (Task 1).
- Produces:
  - `class MonitorCore(model: ArmTorqueModel, tool_force: float, history_s: float = 8.0, log_path: str | None)` with:
    - `.on_reference(stamp: float, joint_names, positions, velocities, accelerations) -> Sample`;
    - `.on_plan(trajectories: list[tuple[list[str], list[dict]]]) -> Verdict | None`;
    - `.history -> dict[str, np.ndarray]` (keys `t`, `load`; only the last `history_s` seconds kept);
    - `.verdicts: list[Verdict]`.
  - `build_markers(sample: Sample, verdict: Verdict | None, history, frames: dict[str, str], tool_force: float) -> list[dict]`. Plain dicts with keys `ns, id, type, frame, pose/points, scale, rgba, text`; the node converts them to `visualization_msgs/Marker`.
  - **Node** `moveit_torque_monitor`:
    - parameters `tool_force` (float, −1 = `F_design`), `history_s` (8.0), `log_dir` (`~/.ros/pinocchio_moveit_sessions`), `rate` (30.0);
    - publishes `/pinocchio/markers`, `/pinocchio/joint_torques` (JointState, effort = `tau_motion`) and `/pinocchio/motor_load` (Float64MultiArray);
    - subscribes to `/arm_controller/controller_state` and `/display_planned_path`.

- [ ] **Step 1: Write the failing tests**

```python
def test_live_sample_reorders_joints():                   # reference with joint_names reversed -> same Sample as ARM-ordered input
def test_live_sample_empty_derivatives_are_zero():        # velocities=[], accelerations=[] -> no exception, equals sample(q, 0, 0)
def test_history_keeps_last_window():                     # feed 20 s at 50 Hz -> history t span <= 8.0 s + one period
def test_plan_verdict_and_log_row():                      # rest-to-rest plan -> Verdict returned, appended to .verdicts, one CSV row with columns
                                                          #   time,n,duration,speed_pct,tool_force,peak_lift,peak_shoulder,peak_elbow,peak_pitch,over,ok
def test_plan_missing_joint_is_skipped():                 # plan without elbow_joint -> returns None, no exception, no log row
def test_plan_single_point_is_skipped():                  # one point -> returns None
def test_plan_concatenates_segments():                    # two segments (0-1 s, 0-1 s) -> verdict.duration == 2.0
def test_markers_show_over_in_red_and_load_case():         # verdict with shoulder over -> a text marker containing "OVER" with rgba red; title text contains "2.0 N" (or "motion only" for 0)
```

- [ ] **Step 2: Run and confirm they fail.** Command: `python3 -m pytest test/test_monitor_core.py -q`.

- [ ] **Step 3: Implement `MonitorCore`, `build_markers` and the node**

Marker content: the same style as `rviz_torque_replay.py`.
- **Live part:**
  - an arrow on each joint axis, in the URDF frame of the joint's child link (`lift_link`, `arm_link1`, `arm_link2`, `wrist_link`), with text `name:+0.000Nm`;
  - load bars with a 100 % plane;
  - a history strip: one LINE_STRIP per motor, 8 s wide, 100 % line.
- **Verdict panel:** `last motion: shoulder 167% OVER | elbow 111% OVER | lift 11% OK | pitch 75% OK  (2.0 N design case, speed 50% of limit)`, coloured red if any OVER.
- **Title:** says the load case.
- **Text rule:** no spaces in text markers (RViz2 Humble wide-space rendering, see `rviz_torque_replay.py`); use `_` or `|`.
- **Startup check:** Pinocchio TCP vs TF `base_link→tcp` at the first reference; log a warning if > 0.1 mm.

- [ ] **Step 4: Run all unit tests.** Command: `python3 -m pytest test -q`. Expected: 21 passed.

- [ ] **Step 5: Commit.** `git commit -m "MoveIt torque view: monitor core and rclpy node"`

---

### Task 4: Launch file, RViz config, headless smoke test, live check

**Files:**
- Create: `moveit_torques.launch.py`, `smoke_moveit_torques.py`

**Interfaces:**
- Consumes:
  - `greenhouse_robot_moveit_config/launch/mock_moveit.launch.py` (with `rviz:=false`);
  - `moveit_config()` from `greenhouse_robot_moveit_config/launch/move_group.launch.py`, loaded with `importlib` from the package share. This gives the RViz node the same parameters `move_group.launch.py` passes.
- Produces:
  - `ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py [tool_force:=-1.0] [rviz:=true]`. At launch it writes a merged RViz config to `~/.ros/pinocchio_moveit/moveit_torques.rviz`: the project's `moveit.rviz` plus a `rviz_default_plugins/MarkerArray` display on `/pinocchio/markers`.
  - `smoke_moveit_torques.py`:
    1. sends 3 random valid joint goals through the `moveit_msgs/action/MoveGroup` action `/move_action` (plan + execute), with goal validity checked by `/check_state_validity`;
    2. asserts that ≥ 1 `/pinocchio/joint_torques` message arrived during each execution and that the session log gained 3 rows;
    3. exits 0 on success.

- [ ] **Step 1: Static check.**

Run: `python3 ~/.claude/plugins/cache/ros2-engineering-skills/ros2-engineering/1.8.1/scripts/launch_validator.py moveit_torques.launch.py`. Expected: 0 errors.

- [ ] **Step 2: Headless smoke.**

Run: `ROS_DOMAIN_ID=81 timeout -s INT 180 ros2 launch tools/pinocchio_dynamics/moveit_torques.launch.py rviz:=false & sleep 25; ROS_DOMAIN_ID=81 python3 tools/pinocchio_dynamics/smoke_moveit_torques.py`. Expected: `smoke OK: 3 motions, 3 verdicts`, exit 0.

Then confirm no `move_group`, `ros2_control_node` or monitor process is left running.

- [ ] **Step 3: Live RViz check on the student's display.**

Launch with `rviz:=true`. Plan and execute one random goal through the panel, run by the smoke script against the GUI session. Capture the RViz window (`xwd -id`), then view it.

Expected:
- the MotionPlanning panel, the robot moving, torque arrows and bars;
- the history strip filling;
- the verdict panel after Plan.

- [ ] **Step 4: Commit.**

Command: `git commit -m "MoveIt torque view: launch, RViz config, smoke test"`. Include the screenshot at `../../sim_results/pinocchio_dynamics/figures/moveit_torque_view.png`.
