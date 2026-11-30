# Cut-cycle timing and torque check (Jacobian/DLS) Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** Plan, time and load-check the student's per-leaf cut cycle (≤ 4 s) with MoveIt used for paths only, and the Jacobian with DLS computing every joint velocity.

**Architecture:**
- `motor_masses` and phase loads extend `torque_model.py`.
- A new `dls_track.py` turns any tool path into q, q̇, q̈ with DLS and joint-limit time scaling.
- `calibrate_transit_dls.py` picks the transit DLS settings.
- `cycle_check.py` orders the leaves, plans the paths with mock MoveIt, times every phase, re-checks collisions, and computes per-phase motor loads.
- `report.py` and the PDF builder present the result.

**Tech Stack:** Pinocchio 4.1.0 (system Python 3.10), MoveIt 2.5.10 with mock hardware (paths + validity only), NumPy, pytest 6.2.5, the existing analytic IK (`tools/arm_ik.py`).

**Spec:** `docs/superpowers/specs/2026-11-30-cut-cycle-dls-check-design.md`

Paths are relative to `ros2_ws/tools/pinocchio_dynamics/` unless they start with `ros2_ws/` or `docs/`.

## Global Constraints

**Cycle and budget**
- Cycle ≤ 4.0 s per leaf = transit (cut pose → next pre-cut pose) + look **0.5 s** + approach + cut **0.4 s**.
- Repositioning steps, reported separately: the unstow move (HOME → first pre-cut), a lift climb > **0.05 m**, and the side change.
- The report ALSO gives the strict view, where every leaf-to-leaf move is a cycle.

**Order at a spot**
- One side at a time (side = sign of the cut point's y in `base_footprint`); left first.
- Bottom to top, in bands; a new band starts at a lift climb > 0.05 m.
- Nearest leaf next within a band (by the shortest DLS transit time).
- One wrist pitch per band:
  - tomato aisle: the manifest's `wrist_pitch_rad`;
  - random targets: 0 rad;
  - a per-leaf exception only if IK fails at the band pitch, and it is logged.

**Speeds and DLS**
- Approach: straight line, 0.030 m, 0.10 m/s, 0.20 m/s², DLS ε 0.15, λ_max 0.05, K 10.
- Transit: tool path along MoveIt's waypoints, 0.40 m/s, 1.0 m/s², DLS settings from Task 3.
- dt 0.01 s. The time profile is scaled down until every joint is within its approved limit: `joint_limits.yaml` velocity/acceleration × 1.0, unchanged.

**Jacobian and forces**
- Translational part: Pinocchio `computeFrameJacobian(..., "tcp", LOCAL_WORLD_ALIGNED)[:3]` on the MJCF model.
- Pitch row: d(pitch)/dq, from the same model.
- Static forces: **τ = Jᵀf with no damping**.

**Safety**
- Collision re-check of the executed q(t) with `/check_state_validity` (dense, ≤ 0.02 rad or m per joint step).
- Max deviation from the planned tool path: transit 10 mm, approach 5 mm.
- On failure: re-plan up to 3 times, then mark the leaf FAILED (never silently dropped).

**Loads**
- Transit: |RNEA + damping| + Coulomb + guide friction.
- Approach and cut: the same + tool force **1.0 N** at the worst lever (2.0 N reported as the worst case).
- Verdict: OK if every motor's peak load is < 1.0 of its allowance in both phases.

**Masses**
- MJCF links + motors: two 17HS8401S on `lift_link`, the MG995 on `arm_link2` at the wrist axis, the FT5835M + D405 on `wrist_link`. Values from `motor_masses.yaml`, labelled with their source.
- NEMA 11: not added (MJCF links carry no separate motor item).
- Bottom-up masses: sensitivity case.

**Guide friction**
- F_guide = 2·μ·M/s, with μ 0.10 and s 0.08 m (ASSUMED, from `arm_model.LIFT`).
- M = Σ mᵢ·g·(horizontal distance of the COM of each body carried by the lift from the lift axis), at the current pose.

**Rules and environment**
- RULES amendment **A5** is written and committed **before** any Task 4 run.
- Numbers in reports are generated, never hand-typed.
- Laptop safety: no GPU, one heavy process at a time, CPU (hwmon k10temp) ≤ 70 °C before heavy runs, ROS_DOMAIN_ID=81 for tests and runs.
- Environment: `source /opt/ros/humble/setup.bash && source ~/Assem6_urdf/ros2_ws/install/setup.bash`.
- Commits on branch `cut-cycle-dls`, with the trailer `Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>` for implementer commits. Never commit to `main`.

## Review Focus
1. **The DLS stalls near full reach** (it never reaches the goal within T + settle). It must end with the leaf marked FAILED and the reason, with no exception. *Owner:* Task 2 (`test_unreachable_line_reports_failure`).
2. **Joint-limit scaling never terminates** (a path that needs more than the lift can give). Scaling stops after 8 iterations or below 5 % of the nominal speed and reports `limit_bound=True`. *Owner:* Task 2 (`test_scaling_terminates`).
3. **MoveIt returns a path with waypoints closer than dt, or a single waypoint.** The tool-path builder handles zero-length segments. *Owner:* Task 2 (`test_degenerate_path`).
4. **A band pitch unreachable for a leaf.** The per-leaf fallback pitch is logged in the result, and the leaf is not silently skipped. *Owner:* Task 4 (`test_pitch_fallback_is_logged`).
5. **The pitch row sign convention.** The task pitch (θ = atan2(−a_z, hypot(a_x, a_y)), nose down positive) must match `arm_ik` and `manip.task`. *Owner:* Task 2 (`test_jacobian_matches_finite_difference`).

---

### Task 1: Motor point masses, guide friction and phase loads in the torque model

**Files:**
- Create: `motor_masses.yaml`
- Modify: `torque_model.py` (additive), `common.py` (only to add the `add_point_masses()` helper)
- Test: `test/test_model_extensions.py`

**Interfaces:**
- Produces:
  - `common.add_point_masses(model, items: list[dict]) -> pinocchio.Model`: returns a copy of the model where each item `{joint: str, mass: float, com: [x, y, z] in that joint's frame}` is added to that joint's inertia as a point mass.
  - `torque_model.ArmTorqueModel(results_path=..., masses="spreadsheet+motors" | "spreadsheet" | "bottom_up")`.
  - `.guide_friction(q) -> float` [N].
  - `.sample(q, qd, qdd, tool_force, phase="transit" | "approach")`:
    - `phase` only labels the result;
    - the tool force is applied only when `tool_force > 0`;
    - guide friction is added to the lift's `tau_case`.
  - Existing callers, which pass no `phase` and use the default masses, keep their current results only if `masses="spreadsheet"` is passed. Rule: the default stays `"spreadsheet"` so the torque view and the report stay unchanged; Task 4 passes `"spreadsheet+motors"` explicitly.
- `motor_masses.yaml` holds one entry per motor: `name`, `joint`, `mass_kg`, `com` [m, joint frame], `source` (URL or "catalog"), `label` (CATALOG/SHOP/ASSUMED):

  | name | joint | mass | com in joint frame | label |
  |---|---|---|---|---|
  | shoulder_stepper | lift_joint | 0.350 | (0.0488, 0.0002, −0.0370) | SHOP 350 g |
  | elbow_stepper | lift_joint | 0.350 | same | SHOP |
  | mg995_wrist_servo | elbow_joint | 0.055 | (0.2088, 0, −0.0657), the wrist axis | SHOP |
  | ft5835m_shear_servo | wrist_pitch_joint | 0.074 | (0.0401, −0.0546, 0.0211) | SHOP |
  | d405_camera | wrist_pitch_joint | 0.060 | (0.0155, −0.0592, 0.0615) | CATALOG; COM 0.01 m behind the face, INFERRED |

- [ ] **Step 1: Write the failing tests**
```python
def test_point_masses_add_total_mass():          # total added mass == sum(yaml masses on lift..wrist) to 1e-12; total-mass difference == 0.889 kg
def test_point_mass_inertia_parallel_axis():     # one 0.1 kg point at com c on elbow_joint: crba(q) change == 0.1*Jc^T Jc at that point (finite check 1e-9)
def test_guide_friction_formula():               # arm straight out (q=[0.2,0,0,0]) vs folded: friction(straight) > friction(folded); equals 2*0.10*M/0.08 with M from COM levers (recomputed in test)
def test_spreadsheet_default_unchanged():        # ArmTorqueModel() (default) reproduces results.json target 11 util_design (rtol 1e-6) -> no regression
def test_motors_raise_lift_load():               # masses="spreadsheet+motors": lift tau_case > spreadsheet lift tau_case by >= 0.7*9.81 N at rest
```
- [ ] **Step 2:** Run `python3 -m pytest test/test_model_extensions.py -q`. Expected: failures (`add_point_masses` missing).
- [ ] **Step 3:** Implement. The point mass inertia is `pin.Inertia(m, c, zeros(3,3))` added to `model.inertias[jid]`. The lift friction comes from the COM positions of the lift, arm_link1, arm_link2 and wrist bodies (and point masses), relative to the lift joint's z axis.
- [ ] **Step 4:** Run the whole suite `python3 -m pytest test -q`. Expected: all pass (28 earlier + 5).
- [ ] **Step 5:** Commit: `"cut-cycle: motor point masses, pose-dependent guide friction, phase loads"`.

---

### Task 2: Jacobian/DLS tool-path tracker with joint-limit time scaling

**Files:**
- Create: `dls_track.py`
- Test: `test/test_dls_track.py`

**Interfaces:**
- Produces:
  - `task_jacobian(model, data, q) -> np.ndarray (4x4)`: rows (x, y, z, Lt·pitch), with Lt = `common` TCP offset length (≈ 0.157 m). x, y, z come from Pinocchio LOCAL_WORLD_ALIGNED. The pitch row is the analytic derivative of θ = atan2(−a_z, hypot(a_x, a_y)), using a = tcp z axis.
  - `task(model, data, q) -> np.ndarray (4,)`: (x, y, z in `base_footprint`, θ).
  - `@dataclass DLSParams(eps: float, lmax: float, K: float, dt: float = 0.01, settle: float = 1.0, tol_pos: float = 5e-5, tol_pitch_deg: float = 0.01)`.
  - `track(model, q0, waypoints_task: np.ndarray (m x 4), v: float, a: float, prm: DLSParams, vmax, amax) -> TrackResult`.
    - The time profile is a trapezoid on the polyline's arc length (with pitch scaled by Lt), with the same profile as `run_compare.dls_line`.
    - q̇ = Jᵀ(JJᵀ + λ²I)⁻¹(ẋ_d + K·e), with λ² = (1 − (σ_min/ε)²)·λ_max² when σ_min < ε (σ_min = the smallest singular value of J[:2, 1:3]).
    - Euler integration.
    - If the max ratio |q̇|/vmax or |q̈|/amax is > 1.0, scale v by 1/ratio_v and a by 1/max(ratio_a, ratio_v²), then re-run. At most 8 iterations, or stop below 5 % of the nominal v.
  - `@dataclass TrackResult`: t, Q, V, A, duration, max_dev_mm (perpendicular distance of the executed TCP from the polyline), end_err_mm, end_pitch_err_deg, scale (final v/v_nominal), limit_bound: bool, ok: bool, reason: str.
  - `joint_path_to_task(model, data, Q_waypoints) -> np.ndarray (m x 4)`: maps MoveIt joint waypoints through FK.

- [ ] **Step 1: Write the failing tests**
```python
def test_jacobian_matches_finite_difference():   # task_jacobian == central differences of task() (atol 1e-6) at 20 random q; also equals manip.J4 (atol 1e-5)
def test_straight_line_tracked():                 # 30 mm approach of target 3 (b2_plan) at 0.10/0.20: ok, max_dev_mm < 1.0, end_err_mm < 0.05, duration within 0.05 s of run_compare.dls_line duration
def test_scaling_respects_limits():               # a 0.5 m transit line at 0.4/1.0: max|V|/vmax <= 1.0+1e-6 and max|A|/amax <= 1.0+1e-6 after scaling
def test_scaling_terminates():                    # a path demanding 0.3 m vertical at 0.4 m/s with lift vmax 0.04: returns within 8 iterations, limit_bound True or scale reported, no exception
def test_unreachable_line_reports_failure():      # line ending beyond reach (r 0.60 m): ok False, reason contains "not reached", no exception
def test_degenerate_path():                       # waypoints with duplicates and a single-waypoint path: no exception; single point -> duration 0, ok True
```
- [ ] **Step 2:** Run `python3 -m pytest test/test_dls_track.py -q`. Expected: failures (module missing).
- [ ] **Step 3:** Implement as specified. Reuse `common.load_arm()`, `common.limits()` and the Pinocchio model; don't import `run_compare` (only the test compares against it).
- [ ] **Step 4:** Run the whole suite. Expected: all pass.
- [ ] **Step 5:** Commit: `"cut-cycle: Jacobian/DLS tool-path tracker with joint-limit scaling"`.

---

### Task 3: Transit DLS calibration (plan §10 procedure at 0.4 m/s)

**Files:**
- Create: `calibrate_transit_dls.py`, plus the output `ros2_ws/sim_results/cut_cycle/transit_dls_calibration.json`
- Test: `test/test_calibration_small.py`

**Interfaces:**
- Consumes: `dls_track.track`, `DLSParams`.
- Produces:
  - `calibration_set(n: int, seed: int) -> list[dict]`: straight tool transits between two random reachable poses at pitch 0, with tool distance 0.15–0.60 m, binned by the end-pose reach (10 bins over 0.35–0.553 m). This is the plan §10 recipe, with transits instead of 30 mm approaches.
  - `run(grid, n=300, seed=21, v=0.4, a=1.0) -> dict`. The selection is the same as §10:
    1. highest success (ok AND max_dev_mm ≤ 10 AND end_err_mm < 0.05);
    2. then the smallest median duration among settings within 1 percentage point of the best;
    3. then the smallest eps.
  - Grid = eps {0.09, 0.11, 0.13, 0.15} × lmax {0.05, 0.08, 0.11, 0.15, 0.20} × K {5, 10}.
  - The JSON holds the selected settings and the per-reach-band success.
- [ ] **Step 1: Write the failing test**
```python
def test_small_calibration_runs_and_selects():   # run(grid of 2 settings, n=10): returns 'selected' with keys eps,lmax,K and success in [0,1]; deterministic for the seed
```
- [ ] **Step 2:** Run it and confirm it fails.
- [ ] **Step 3:** Implement. Use `multiprocessing.Pool(min(4, cpus))`, nice 10, with the thermal guard checked between settings (pause while k10temp ≥ 85 °C, resume at ≤ 70 °C).
- [ ] **Step 4:** Run the small test, then the full calibration: `python3 calibrate_transit_dls.py` (thermal guard, alone on the machine). Commit the JSON.
- [ ] **Step 5:** Commit: `"cut-cycle: transit DLS calibration at 0.4 m/s"`.

---

### Task 4: RULES A5, then the cycle checker on both leaf sets

**Files:**
- Modify: `ros2_ws/sim_results/pinocchio_dynamics/RULES.md` (add A5, committed alone **before** any run)
- Create: `cycle_check.py`, `ros2_ws/sim_results/cut_cycle/` (results.json, cycles.csv)
- Test: `test/test_cycle_order.py`

**Interfaces:**
- Consumes: Tasks 1–3.
- Uses `tools/stage_b/common.py`: `IK.best`, `tcp_bf`, `PRE`, `BF_BL`, `HOME`, `Clients.valid`, `dense_valid`.
- Uses the MoveIt `GetMotionPlan` service (joint goal; pipeline `ompl_chomp`, fallback `ompl` RRTConnect).
- Uses the tomato-aisle manifest `ros2_ws/src/greenhouse_robot_mujoco/config/tomato_aisle_manifest.json`: per area, points minus the stop x (yaw 0), as described in the spec facts.
- Produces:
  - `order_leaves(leaves: list[dict], side_first="left", band_climb=0.05) -> list[dict]`: each item keeps its id and gets `side`, `band`, `kind` ("cycle" | "unstow" | "band_change" | "side_change").
  - `check_spot(cl, leaves, prm_transit, prm_approach) -> list[dict]`: one row per move. Fields:
    - `id`, `kind`;
    - `t_transit`, `t_look` = 0.5, `t_approach`, `t_cut` = 0.4, `t_cycle`;
    - `ok_time` (t_cycle ≤ 4.0 for kind == "cycle");
    - `peak_load_transit[4]`, `peak_load_approach[4]` (at 1 N), `peak_load_approach_2N[4]`, `ok_load`;
    - `max_dev_mm`, `collision_free`, `replans`, `pitch`, `pitch_fallback`;
    - `reach_m` and `flag_reach` (> 0.51);
    - `status` ("OK" | "OVER_TIME" | "OVER_LOAD" | "FAILED" + reason).
  - CLI: `python3 cycle_check.py --set tomato_aisle|random30` (needs `mock_moveit.launch.py` running on ROS_DOMAIN_ID 81).
- RULES A5 states, before running:
  - the pass rules (per-leaf ≤ 4 s for "cycle" moves; load < 1.0 in both phases; deviation ≤ 10/5 mm; collision-free);
  - that both views (rule and strict) are reported;
  - that the masses are SHOP/CATALOG values;
  - the expected weak points: lift-climb moves will be over 4 s in the strict view; reach > 0.51 m may fail the DLS.
- [ ] **Step 1:** Write RULES A5 and commit it alone.
- [ ] **Step 2: Write the failing tests** (no ROS needed: ordering and classification are pure functions)
```python
def test_order_one_side_then_other_bottom_up():   # leaves on both sides -> all left (z ascending by band) then all right; first move kind "unstow", first right "side_change"
def test_band_change_classification():            # consecutive lift climb 0.06 m -> "band_change"; 0.04 m -> "cycle"
def test_nearest_within_band():                   # 3 leaves same band at x 0.10, 0.30, 0.12 starting at 0.10 -> order 0.10, 0.12, 0.30
def test_pitch_fallback_is_logged():              # a leaf unreachable at band pitch but reachable at another -> item has pitch_fallback True and the used pitch
```
- [ ] **Step 3:** Implement `cycle_check.py`. The transit runs from the previous **cut** pose to the next **pre-cut** pose (the retract overlaps); the first move is from HOME. Collision re-check with `dense_valid` on the executed Q. The worst-direction tool-force lever comes from Task 1's `sample`.
- [ ] **Step 4:** Unit tests pass. Then run, at ROS_DOMAIN_ID 81:
  1. start `mock_moveit.launch.py` headless;
  2. `cycle_check.py --set tomato_aisle`;
  3. `cycle_check.py --set random30`, then stop MoveIt.
  4. Confirm no leftover processes (kill by the interpreter path, not by a pattern that matches the shell).
- [ ] **Step 5:** Commit the code and results: `"cut-cycle: cycle checker, results on tomato aisle and random30"`.

---

### Task 5: Report, PDF section and torque-view default

**Files:**
- Modify: `report.py` (add a cut-cycle section, figures `F9_cycle_times.png` and `F10_phase_loads.png`), `docs/model_src/build_pinocchio_pdf.py` (a new section after section 7, sections renumbered), `moveit_torques.launch.py` (default `tool_force` 1.0), `moveit_torque_monitor.py` (no logic change; only the title says "1.0N_approach_design")
- Test: `test/test_report_cycle.py`

- [ ] **Step 1: Write the failing tests**
```python
def test_summary_has_both_views():               # SUMMARY.md cut-cycle section lists per-leaf rows, counts OK/OVER for rule view and strict view, from results.json (no hand numbers)
def test_launch_default_tool_force_is_1N():      # parse moveit_torques.launch.py: DeclareLaunchArgument tool_force default "1.0"
```
- [ ] **Step 2:** Run and confirm they fail.
- [ ] **Step 3:** Implement. The PDF section shows:
  - the method (path from MoveIt only, the DLS formula, scaling, τ = Jᵀf);
  - the order rules;
  - a per-leaf table with phase times, loads and status, for both sets and both views;
  - figures and limitations.
- [ ] **Step 4:** Whole suite green; rebuild `report.py` and the PDF; look at every new page.
- [ ] **Step 5:** Commit: `"cut-cycle: report, PDF section, torque view default 1 N"`.
