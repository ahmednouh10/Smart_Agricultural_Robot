# CAD steering linkage in MuJoCo (2026-11-21)

URDF cannot express a closed kinematic loop, so the URDF/Gazebo model steers with two independent, separately
actuated kingpins, and the CAD linkage is frozen as visual-only parts on `base_link`. In MuJoCo the linkage is
modelled as it is in the CAD and on the real robot: ONE stepper drives the lead-screw nut, which steers both wheels
through the closed loop.

## Mechanism (from the CAD export, `extract_linkage.py`)
`M8x1.25 screw (along y)` → `nut` (pin N) → `coupler` 30.00 mm → `bell-crank` (straight bar, chassis pivot P, arms
51.53 / 68.47 mm) → `two tie rods` 112.1 mm sharing the crank tip C → `knuckle arms` 73.93 mm → `vertical kingpins`.
Pin centres are circle fits to the CAD holes (fit residuals in `steering_linkage.yaml`). Straight ahead, the bell-crank
points straight back and the tie rods are lateral; the CAD is consistent to 0.003° of toe.
Masses come from the mass model's densities: nut + coupler steel (one STL with two shells), bell-crank steel, tie
rods Al6061.

## Files
| file | role |
|---|---|
| `extract_linkage.py` | CAD → `greenhouse_robot_mujoco/config/steering_linkage.yaml` + part meshes (`meshes/linkage/`) |
| `greenhouse_robot_mujoco/scripts/steering_linkage.py` | planar kinematics: nut position → kingpin angles (used by the generator, the analysis and the controller table) |
| `analyse_linkage.py` | dead points, Ackermann error, transmission angles, nut force → `linkage_analysis.json/.png` |
| `check_linkage_mujoco.py` | MuJoCo 4.0.1: mass identity, loop closure, kingpin angles vs analytic → `check_linkage_mujoco.json` |
| `ros_steer_check.py` | ROS headless: `/cmd_vel` turns, radius vs command, kingpins vs analytic, stepper torque → `ros_steer_*.json` |
| `linkage_render_below.png` | MuJoCo render from below: straight, nut +30 mm, nut −14 mm |

## Model (generate_mjcf.py `--steering linkage`, the Track A default)
- **Bodies and joints:** `steering_nut_link` (slide y), `steering_coupler_link`, `steering_crank_link` and
  `steering_tie_rod_{left,right}_link` (hinges z). The loops close with three `connect` equalities at pins A, K_left
  and K_right.
- **Constraint stiffness:** pins use `solref 0.004 1`, `solimp 0.99 0.999`. MuJoCo's default let them stretch 0.46 mm
  (2° of steer error).
- **Mass bookkeeping:** the five parts leave the chassis composite. The identity check (`check_mjcf.py`) composes
  them back at the `cad_export` keyframe.
- **Nut slide:** armature = stepper rotor reflected through the belt and screw. The motor's force limit is holding
  torque × 2π·belt/lead × efficiency.
- **Stroke:** the nut stroke ends 1 mm before the coupler–crank dead point on the right-turn side, and at the 0.70 rad
  kingpin limit on the left-turn side.
- **Controller** (`DifferentialEffortController`, `steering_mode: nut`):
  - reduces the two Ackermann references to one single-track angle;
  - looks up the nut position in the linkage table;
  - rate-limits it to 50 % of the stepper speed;
  - runs a PD that outputs nut force, clamped by the pull-out curve.
  - Gains: `greenhouse_robot_mujoco/config/steering_controller.yaml` (**proposed, pending approval**).
- **Kingpin model:** `steering:=kingpin` keeps the URDF/Gazebo model.

## Findings for the real robot (numbers in the JSON files)
1. **Right turns end at a dead point.** The coupler and bell-crank line up 16.1 mm of nut travel from straight ahead
   (`linkage_analysis.json: coupler_crank_dead_point_mm`). Right turns are limited to about 30° on the inner wheel,
   while left turns reach the 40° kingpin limit. Near the dead point, the nut force per kingpin torque rises without
   bound. Driving into it can flip the bell-crank to its other branch (seen in the first offline check). The
   commanded steer must stay clear of it.
2. **Ackermann:** the outer-wheel error vs ideal Ackermann is below 0.7° up to a 39° inner angle.
3. **Steering ratio:** at straight ahead the ratio is about 1.1° of steer per mm of nut travel. With the 2:1 belt
   in `motors.yaml`, the stepper's top speed allows only a few °/s of steering, much slower than the 176:1 proposal
   assumed. **The belt ratio needs confirming:** `motors.yaml` says 2:1, `MASS_AND_DRIVETRAIN.md` §6.0 says 1:1.
