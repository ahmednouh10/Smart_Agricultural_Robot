# M2b: MoveIt-Only with an Exact 4-DOF IK Plugin (Plan; NOT executed)

**Status:** plan only, written 2026-11-14. Nothing is built or run until the student says so. Pass rules are fixed here, before any result exists.
**Purpose:** the comparison report (`docs/Arm_Motion_Methods_Comparison.pdf`) found that MoveIt-only (M2) failed because its numerical IK (KDL, position-only) cannot command the cutting pitch.
- M2b gives MoveIt an **exact closed-form 4-DOF IK** through its normal kinematics-plugin interface. Every MoveIt tool then works with pose goals that include the pitch: OMPL, CHOMP, Pilz LIN, the RViz marker and MoveIt Task Constructor.
- Two ways to get that plugin are tested:

| Name | Plugin | How it is made |
|---|---|---|
| **M2b.1** | **IKFast** (OpenRAVE), IK type `TranslationZAxisAngle4D` | Generated automatically from the URDF with MoveIt's `auto_create_ikfast_moveit_plugin.sh` (OpenRAVE in Docker) |
| **M2b.2** | **Custom analytic plugin** | `tools/arm_ik.py` ported to C++ as a `kinematics::KinematicsBase` plugin (pluginlib) |

Both are MoveIt-only at run time: no Python module and no custom planner. They differ only in where the closed-form solution comes from.

## 1. Facts checked before planning (read-only, 2026-11-14)
- **Generator.** `/opt/ros/humble/lib/moveit_kinematics/auto_create_ikfast_moveit_plugin.sh` and `create_ikfast_moveit_plugin.py` are installed. The plugin template is `share/moveit_kinematics/ikfast_kinematics_plugin/templates/ikfast61_moveit_plugin_template.cpp`.
- **Docker.** Docker is installed and usable. The generator builds an image from `personalrobotics/ros-openrave`, which is not downloaded yet. Free disk space is 6.5 GB.
- **IK type.** The template supports `IKP_TranslationZAxisAngle4D`: the TCP reaches a 3-D position, and the tool direction makes a given angle (0–π) with the base z-axis. On our arm the yaw is coupled to the position, so this angle is exactly the free 4th task coordinate. With the tool direction = TCP z-axis (approach), angle α = π/2 + θ, where θ is the pitch, nose-down positive.
- **Template pitfall.** For this IK type the template takes the angle from `pose_frame.M.GetRPY(roll, pitch, yaw)`, i.e. the RPY pitch. That is limited to [−π/2, π/2] and is ambiguous near ±π/2, while α spans (0, π). Without a fix, half of the pitch range would be unreachable or come out wrong. This is the likely source of the glitches reported in OpenManipulator issue #192.
- **Interface.** `kinematics_base.h` is installed (needed for M2b.2).

## 2. Phase 1: M2b.1, IKFast plugin
1. **Arm-only URDF.** Export the arm chain `base_link → tcp` from the CAD-only xacro (`sim_mode:=mock`). Do not change the robot description itself: the export is a generator input only.
2. **Collada conversion.** Convert in the Docker image, as the script does. Round with `round_collada_numbers.py` to 6 decimals. Report the geometry error this causes; it is expected at the µm level.
3. **IK type and direction.** `--iktype TranslationZAxisAngle4D`, base link `base_link`, end-effector link `tcp`, tool direction = the TCP z-axis. Record the generation time and whether OpenRAVE finds a closed form (our arm has offsets: the wrist yaw offset δ and a lateral TCP offset).
4. **Generate** the MoveIt plugin package `greenhouse_arm_ikfast_plugin` with the script, into `ros2_ws/src/`.
5. **Required patch (documented).** In the generated `searchPositionIK`/`solvePositionIK`, compute α from the requested pose directly, α = acos(a·ẑ) with a = the requested TCP z-axis, instead of from the RPY pitch. Keep the original line commented out with the reason.
6. **Build** with colcon. Add `config/kinematics_ikfast.yaml` (`kinematics_solver: greenhouse_arm/IKFastKinematicsPlugin`, timeout 0.005 s).
7. **If generation fails** (no closed form, or the toolchain breaks): stop and report M2b.1 as "not obtainable with the current toolchain", with the error. Do NOT modify the robot to make it work.

## 3. Phase 2: M2b.2, custom analytic plugin
1. **Package** `greenhouse_arm_ik_plugin` (ament_cmake + pluginlib), class `greenhouse_arm::AnalyticArmIK : kinematics::KinematicsBase`.
2. **`initialize()`.** Read the joint origins, axes and limits from MoveIt's RobotModel (the same URDF; no typed geometry). Assert the same axis and rpy conditions as `arm_ik.py`.
3. **`getPositionIK` / `searchPositionIK`.**
   - Read the pitch from the requested TCP z-axis: θ = atan2(−a_z, √(a_x² + a_y²)). Ignore the requested yaw and roll, and log them once.
   - Solve both elbow branches and drop solutions outside the joint limits.
   - Sort by distance to the seed.
   - Call MoveIt's solution callback for each candidate in turn (this is how `avoid_collisions` works) and return the first one it accepts.
4. **`getPositionFK`, `getJointNames`, `getLinkNames`:** standard implementations.
5. **Config:** `config/kinematics_analytic_plugin.yaml`.
6. **Size estimate:** about 200 lines of C++ (the logic already exists and is verified in Python).

## 4. Phase 3: verification of each plugin (V1–V3)
All three steps run the same way for M2b.1 and M2b.2.
- **V1: exactness.**
  - Method: 20,000 random joint vectors inside the limits (seed 1, same as A0), mapped through FK, then through the plugin (C++ gtest, or via `/compute_ik`), compared with `arm_ik.py`.
  - **Pass:** TCP round-trip ≤ 1e-6 m; pitch ≤ 0.01°; both branches returned wherever `arm_ik.py` finds both, for ≥ 99.9 % of poses; median solve time reported.
- **V2: MoveIt IK service.**
  - Method: the 200 Stage B1 targets through `/compute_ik` with pose goals (the orientation carries the pitch), in the greenhouse scene with `avoid_collisions: true`.
  - **Pass (same as B1):** success ≥ 95 %; position ≤ 1 mm; pitch ≤ 1° for ≥ 95 %.
  - Also reported: how many targets are rejected only because every branch collides.
- **V3: inside Pilz LIN.**
  - Method: the 30 Stage B approaches (pre-cut → cut) as Pilz LIN with pose goals.
  - **Pass (same as B2-LIN):** success ≥ 80 %; deviation ≤ 1 mm; pitch drift ≤ 1°.
  - Expected: no pick_ik jitter, because the solution is exact.

## 5. Phase 4: comparison runs (same protocol as COMPARISON_PLAN.md)
- **Pipeline for both M2b.1 and M2b.2, MoveIt components only:**
  1. A pose goal (c, p, θ) goes to the plugin via MoveIt's IK, with collision checking on.
  2. Joint goal → OMPL RRTConnect + CHOMP, the same pipeline as M2 and M3.
  3. Pilz LIN with a pose goal for the 30 mm approach.
  4. The target leaf is added to the scene as a thin box, and the ACM allows contact between it and the shear links (`right_blade_link`, `left_blade_link`, `wrist_link`), as MoveIt pick-and-place does.
- **Scenarios:** S1 (30 single cuts), S2 (29 sequential transitions), S3 (targets 1–10 executed in Gazebo).
- **Requirements:** R1–R5 and the task rule, unchanged.
- **Extra row:** engineering effort, as hours spent, lines of code written vs generated, and number of manual fixes.
- **Fairness:**
  - M1, M2 and M3 are NOT re-run. Their saved results stay as published.
  - The target leaf with ACM contact is added only for M2b. It cannot change the other methods' results, because the leaf was never an obstacle for them.

## 6. Phase 5: report update
- **Report:** add M2b.1 and M2b.2 as columns or rows to every table and figure of `docs/Arm_Motion_Methods_Comparison.pdf`.
- **Wording fix:** M2's 0/30 is caused by the uncommandable pitch and the default KDL configuration, not by "cutting counts as a collision".
- **Decision rule (fixed now):**
  - If an M2b variant meets the task requirement and is not worse than M3 in task success and unsafe paths, recommend MoveIt-only with that plugin. It has one framework and no separate IK module. If both qualify, prefer the one with lower effort and full verification.
  - Otherwise M3 stays recommended.

## 7. Risks and fallbacks
| Risk | Effect | Fallback |
|---|---|---|
| The OpenRAVE Docker image no longer builds or pulls | No M2b.1 | Report it as not obtainable; M2b.2 continues |
| OpenRAVE finds no closed form for `TranslationZAxisAngle4D` with our offsets | No M2b.1 | Try direction = wrist x-axis instead of TCP z; otherwise report it |
| RPY-pitch extraction in the template | Wrong pitch on half the range | Patch (Phase 1, step 5), verified by V1 over the full pitch range |
| Collada rounding changes the geometry | µm–mm TCP error | 6-decimal rounding; V1 measures it |
| Disk space (6.5 GB free) | Image build fails | Remove unused Docker images, after asking the student |
| Pilz LIN rejects lift speed or acceleration | Fewer approaches | Report it; same limits as for the other methods |

## 8. Effort estimate (rough)
- M2b.1: 0.5–2 days, dominated by the toolchain.
- M2b.2: about 0.5 day.
- Verification: about 1 h per plugin.
- Comparison runs: about 1.5 h.
- Report update: about 1 h.

## 9. Files that will be created or changed (when executed)
- **New:**
  - `ros2_ws/src/greenhouse_arm_ikfast_plugin/` (generated, plus the patch)
  - `ros2_ws/src/greenhouse_arm_ik_plugin/`
  - `config/kinematics_ikfast.yaml`, `config/kinematics_analytic_plugin.yaml`
  - `tools/m2b/verify_plugin.py`
- **Changed:**
  - `tools/comparison/run_compare.py` (M2b.1 and M2b.2 runners)
  - `tools/comparison/exec_compare.py`
  - `docs/model_src/build_compare_pdf.py`
- **Not changed:** the robot URDF/xacro, the SRDF groups, motors, gains and limits (student rules).

## 10. Amendment to V1/V2 (2026-11-15, after the first M2b.2 verification, before any M2b.1 verification; applies to both plugins)
- **V1, branch identity.** The script compared the returned joints with the reference to 1e-6 rad. Plugins read the pitch from the requested orientation. The CAD wrist mounting roll (1.2e-5 rad) makes their wrist angle differ from `arm_ik.py`'s joint-space reference by up to about 2e-4 rad, even on the same branch: the TCP error stays at 1e-16 m and the tool-pitch error at 2e-5°.
  - **Change:** "same branch" now means a joint difference below 1e-2 rad. Distinct branches differ by much more.
  - The TCP and pitch rules are unchanged.
- **V2, denominator.** The 200 Stage B1 targets were drawn without regard to the plants. With collision checking on, the correct answer for a target where every branch collides is "no solution".
  - **Change:** success is evaluated over the feasible targets (at least one collision-free branch, checked with MoveIt's state validity).
  - Also reported: false rejections (feasible but rejected) and returned-but-colliding solutions (must be 0).

## 11. Amendment to Phase 1 (2026-11-15): IKFast input geometry
- **Input format.** The OpenRAVE Docker image has no `collada_urdf`, and the generator's Dockerfile installs it from the end-of-life ROS Indigo repositories. The arm chain is therefore written directly as an OpenRAVE robot XML (`tools/m2b/arm_openrave_xml.py`).
  - Its forward kinematics equals `arm_ik.py` to 4e-15 m.
- **First generation.** OpenRAVE produced a solver (`TranslationZAxisAngle4D`), but in a standalone test it returned 0 solutions even for its own forward-kinematics poses.
  - **Cause:** the wrist angle was computed as atan2(−cos α, −0.404·cos α), a degenerate formula built from two nearly dependent equations (they differ by about 5e-9).
  - Those equations come from the CAD's near-right mounting angles: the TCP pitch 1.570796, a truncated π/2, and the wrist roll 1.2e-5 rad.
  - Rounding the angles to 4 decimals did not help (1.5708 is still not π/2).
- **Change.** Mounting angles within 2e-5 rad of a multiple of π/2 are snapped to it. All other angles and all lengths stay exact.
  - Geometry change: about 2 µm at the TCP; reported in V1.
- **In-container compilation.** OpenRAVE's own compile and self-test step fails (no compiler in the image). The generated `.cpp` is used, and it is tested by the standalone harness and by V1.

## 12. Result of the sympy 0.7.1 regeneration (2026-11-15, run with the student's approval)
- **Setup.** OpenRAVE was re-run with sympy 0.7.1 (the version MoveIt's generator pins), confirmed inside the container, on the snapped input of §11.
- **Result.** The new solver differs textually from the previous ones but contains the same degenerate wrist-angle formula, atan2(−cos α, −0.404·cos α). It again returns 0 solutions for poses produced by its own forward kinematics (standalone harness).
- **Conclusion.** The failure is not caused by the sympy version or by the near-right CAD angles. It comes from IKFast's derivation for `TranslationZAxisAngle4D` with this tool offset. The correct relation, sin(q4) = −cos α, is what `arm_ik.py` and the M2b.2 plugin use.
- **Decision.** M2b.1 is reported as not obtainable with this toolchain (Phase 1, step 7). Other formulations, such as a tool frame on the wrist axis with the offset handled in the plugin, are possible, but they are not pursued, because M2b.2 already provides the same capability.
