
## 7. How the URDF models the differential

The simulation keeps **two velocity-commanded rear wheel joints**, driven by `ackermann_steering_controller`.
- **Kinematics:** an open differential lets the two wheels turn at different speeds while their mean equals the carrier speed. The controller's per-wheel speeds (inner/outer split for the turn radius) are therefore a valid kinematic model of a differential.
- **Real hardware:** the hardware plugin must command **one** motor:
  - motor speed = mean(ω_left, ω_right) × i_final (3.0) × gearmotor ratio;
  - reported wheel positions/velocities come from the motor encoder (mean), split by the commanded turn ratio, or from wheel encoders if fitted.
- **Future effort mode:** the effort-based simulation must apply an **equal torque split** (an open differential gives T_left = T_right = T_motor·i·η/2), not two independent PIDs. Otherwise one simulated wheel can deliver torque that the real differential sends to the slipping wheel.
- **Masses:**
  - the differential's 2.39 kg (sized below) and the gearmotor's 1.2 kg are in base_link;
  - the half-shafts are in the wheel links;
  - the rotating inertia of the motor and gears is neglected; it is covered by k_rot = 1.05 in the sizing.

## 8. Geometry conflicts (the CAD wins)

| item | spreadsheet | CAD / URDF | used |
|---|---|---|---|
| wheel diameter | 200 mm | 206 mm (tyre vertices r = 0.103) | 206 |
| wheelbase | 396.6 mm | 390 mm (rear axle x = −0.200, kingpins x = +0.190) | 390 |
| track | 438 mm | 440 mm rear tyre mid-planes, 280 mm kingpins, 439 mm front contact | 440 / 280 |
| link 2 length | 117.7 mm (?) | 208.8 mm (pivot to pivot) | 208.8 |
| link 1 length | 199.7 mm | 197.5 mm | 197.5 |
| lift travel | 600 mm (?) | 441.5 mm (`lift_upper` 0.42) | 0.42 |
| wheel motors | 2× NEMA 23, 3 N·m, 1:1 | CAD: no drive motor; one differential; the only NEMA 23 drives the **lift** | 1 DC gearmotor (sized) |
| steering | stepper, 20° max | lead-screw nut + bell-crank, no motor in the CAD | NEMA 17 (sized) |
| tanks | (four, student) | one `Tank-1`, not exported | 4 × 3 L placeholders |
| COM frame | Sheet 2: rear axle / ground | values fit rear chassis end / axle height | see §1 |
| robot width | ~0.49 m (coordinator) | chassis 0.51 m; wheel envelope 0.489 m | 0.51 for clearances |

## 9. Assumptions and what to measure or weigh

| # | assumption (estimate) | replace with |
|---|---|---|
| 1 | spreadsheet COM measured from the rear chassis end at axle height | **SolidWorks Mass Properties with the Sheet-2 coordinate system** (rear-axle midpoint on the ground) |
| 2 | total 35.6 kg includes everything | **weigh the robot** (and each axle: front/rear scale readings give COM X directly) |
| 3 | sheet-metal factor k = 0.20 (≈ 5.1 kg of panels) | sheet thickness/material of `sheet2`, `top`, `sides`, `back`, `five_hole_back_side`, enclosure and doors |
| 4 | 4 tanks × 3 L, 0.30 kg empty, positions at x = −0.25, y = ±0.06/±0.18 | real tank model, volume, mounting; update `TANK_*` in `mass_model.py` |
| 5 | carriage 447 g with 2 NEMA 17 | stepper model (a 17HS4401 alone is ~0.28 kg) |
| 6 | link2 234 g incl. NEMA 11 | weigh link2 |
| 7 | PLA effective density 0.55 | slicer-reported mass of the printed parts |
| 8 | solid rubber tyres 1.25 kg each | catalog wheel mass (a pneumatic 200 × 50 tyre is ~0.6 kg) |
| 9 | catalog masses: NEMA 23 1.0 kg, NEMA 17 0.28/0.40 kg, NEMA 11 0.15 kg, valves 0.25 kg each, pump 0.75 kg, Jetson 0.18, Pi 0.10, TB6600 0.18 each | datasheets / kitchen scale |
| 10 | electronics box on the front floor deck at (0.30, 0.15, 0.10) | real layout; the stowed wrist is ~6 cm above the box top |
| 11 | C_rr 0.08–0.15 (agricultural soil), μ 0.3–0.5 (paper in the project root), cable dragged on the ground | measure the pull force of the robot on the real floor |
| 12 | steering levers 60/120/35 mm, M8×1.25 screw | measure the knuckle-arm and rod-eye positions, the screw lead |
| 13 | design speed 0.3 m/s (nominal 0.2) | mission requirement |

## 10. Verification (clean env, ROS_DOMAIN_ID 77)

| check | result |
|---|---|
| `colcon build` | 3 packages; `colcon test` 3/3 pass |
| `xacro sim_mode:={mock,gazebo,real}` + `check_urdf`; full tanks (`tank_fill_N:=1`) | all "Successfully Parsed XML" |
| `check_mass_urdf.py` | 17 inertias OK (PD + triangle); empty 35.604 kg COM (167.0, 7.4, 316.7) mm; full 47.920 kg COM (111.2, 5.5, 333.2) mm |
| mock bringup (`mock_moveit.launch.py`) | 4/4 controllers active; MoveIt `check_state_validity` home **valid**, stow **valid**; stow trajectory SUCCEEDED; stowed TCP at x = +0.331 (inside the 0.35 m chassis front) |
| gzserver, `tank_fill:=0` | 4/4 active; z −1.09 mm, roll −2.8e-5, pitch 5.2e-4 rad over 6 s (creep < 10 µm/s); worst-case arm (lift 0.42, shoulder 1.57, pitch 0.7) SUCCEEDED, base unmoved |
| gzserver, `tank_fill:=1` | 4/4 active; z −1.10 mm, roll −2.8e-5, pitch 4.1e-4 rad; no sinking or jitter |
