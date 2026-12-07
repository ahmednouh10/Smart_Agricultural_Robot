# Software standards: talk script (~3 minutes, ~450 spoken words)

Spoken text in plain paragraphs; *[bracketed italics]* = what to show. Every claim is backed by a file in the evidence
table at the end. **"Follows"** = visible in the code; **"guided by"** = design reference, not verified or certified.

---

**1. Opening (20 s)**
Our software follows three groups of standards: the ROS Enhancement Proposals, called REPs; IEEE 754 in our serial link;
and ISO, IEC and IEEE standards that guided our safety and AI design. I will say clearly which ones are implemented and
which are design guidance.

**2. ROS REPs (60 s)**
*[show the TF tree: odom → base_footprint → base_link → arm → camera optical frame]*
REP 103 sets units and axes. Every quantity is SI, and the unit is written into the field name, such as `lift_z_m` or
`timeout_s`; even our 1.2 millimetre tolerance is stored in metres. The robot uses x forward, y left, z up, and each camera
has an optical frame with z out of the lens, so a pixel and a depth become a 3D point without hand-made rotations.
REP 105 names the mobile-base frames. Our Ackermann controller publishes `odom` to `base_footprint`, and the arm and camera
hang from `base_link`. We follow it in part: there is no `map` frame yet; a per-row frame comes with the state estimator.
Our seventeen packages follow REP 144 naming, sixteen use the REP 149 format 3 manifest, and REP 2000 fixes the platform:
ROS 2 Humble on Ubuntu 22.04.

**3. Interfaces and the serial link (35 s)**
Long, cancellable tasks are actions, quick queries are services, and state is a topic. All motors go through ros2_control
at 100 Hz, so the same nodes run on the robot and in MuJoCo.
Between the Pi and the ESP32, every number is an IEEE 754 32-bit float, sent little-endian. Each packet carries a sequence
number and a CRC-16 checksum, and COBS framing marks where it starts and ends, so a corrupted packet is dropped, never
executed.

**4. Safety standards (45 s)**
*[show: ISO 12100 hazard → standard → code layer]*
An ISO 12100 risk assessment identified the hazards: a person in the aisle, pinch points, and the blade. Following
ISO 13849-1 and ISO 13850, and the safe stop on signal loss required by ISO 4254-1 and ISO 18497, we built three stop
layers. The ESP32 watchdog brings every axis to rest if commands stop for 200 milliseconds. A safety supervisor publishes
eleven health flags at 50 Hz. And the behavior tree re-checks them on every tick; a failure halts the mission and runs the
safe stop. The halt may only cancel motions, never start one, and the arm must be re-homed before work continues.

**5. AI standards (20 s)**
ISO/IEC 22989 and 25059 defined how we evaluate the leaf detector: per-class recall, not only the average, weighed against
processing time on the robot. The IEEE 7000 series guided open reporting, including the configurations that failed.

**6. Limits and close (25 s)**
The REPs and IEEE 754 are implemented in the code. The ISO standards guided the design, but we calculated no Performance
Level and nothing is certified; that comes before a real deployment.
In short, the REPs make our software a well-behaved part of ROS, and the safety standards gave us three independent stop
layers, from the firmware up to the mission.

---

## Evidence table (for slides and questions)

| Claim in the talk | Standard | Evidence (file) | Status |
|---|---|---|---|
| SI units in field names, 1.2 mm stored as 0.0012 m | REP 103 | `ros2_ws/src/greenhouse_interfaces/action/AlignAtStandoff.action`, `msg/CutTarget.msg`, `msg/SafetyStatus.msg` | Follows |
| Body axes x forward, y left, z up | REP 103 | `ros2_ws/tools/generate_body.py:235`, `ros2_ws/URDF_ANALYSIS.md` §3.2 | Follows |
| Camera optical frame z forward, x right, y down | REP 103 | `ros2_ws/tools/generate_body.py:327`, `greenhouse_perception/camera_model.py:3` | Follows |
| `odom` → `base_footprint` from the Ackermann controller | REP 105 | `greenhouse_robot_bringup/config/controllers.yaml:48-49` | Follows |
| No `map` frame yet; `row` frame planned for step 6 | REP 105 | `docs/rnd/2026-11-26/B_base_navigation_estimation.md:136`, `:288` | Partial |
| 17 packages named `greenhouse_*` | REP 144 | `ros2_ws/src/` | Follows |
| 16 of 17 `package.xml` format 3 (IKFast plugin = format 2, unused) | REP 149 | `ros2_ws/src/*/package.xml` | Follows (1 exception) |
| ROS 2 Humble, Ubuntu 22.04, Python 3.10 | REP 2000 | project environment | Follows |
| Actions for long tasks, services for queries, topics for state | ROS 2 design guidelines (not a REP) | `greenhouse_interfaces/{action,srv,msg}` | Follows |
| ros2_control at 100 Hz | ROS 2 framework | `greenhouse_robot_bringup/config/controllers.yaml:5` | Follows |
| Floats IEEE 754 binary32, little-endian | IEEE 754 | `greenhouse_robot_hardware/include/greenhouse_robot_hardware/protocol.hpp:6` | Implemented |
| CRC-16/CCITT-FALSE (polynomial 0x1021) + COBS framing + sequence number | de facto (CCITT polynomial) | `protocol.hpp:5`, `:22`, `:27` | Implemented |
| 200 ms watchdog → every axis decelerates to rest and holds | ISO 4254-1 / ISO 18497 (loss of signal) | `hw_config.hpp:14`, `motors.yaml:152`, `firmware_core.hpp:147`, `:164` | Guided by |
| 11 health flags at 50 Hz | ISO 13849-1 (safety function) | `greenhouse_interfaces/msg/SafetyStatus.msg` | Guided by |
| E-stop / watchdog fail `SystemHealthy` | ISO 13850 / ISO 13849-1 | `greenhouse_bt/src/bt_context.cpp:210-211` | Guided by |
| Reactive check every tick → `SafeStop`; `onHalted` never starts a motion | ISO 13849-1 | `greenhouse_bt/trees/main_tree.xml` (Brain tree), `greenhouse_bt/include/greenhouse_bt/ros_nodes.hpp:4`, `:67` | Guided by |
| Hazards, 50 cm width | ISO 12100 | `docs/overleaf/main.tex:683`, `:799` | Guided by |
| ISO 10218 as reference only | ISO 10218 | `docs/overleaf/main.tex:422` | Reference |
| Per-class metrics, recall vs onboard time for model choice | ISO/IEC 22989, ISO/IEC 25059 | `docs/overleaf/main.tex:2032`, `:2086` | Guided by |
| Open reporting of failed configurations | IEEE 7000 / 7001 / 7003 | `docs/overleaf/main.tex:511`, `:1984` | Guided by |
| No ISO 13849-1 Performance Level calculated, nothing certified | — | no PLr / MTTFd / DC calculation in the thesis or code | Limit |

## Likely examiner questions

**"Are you compliant with ISO 13849-1?"**
No. We used its design principles, a separate safety layer and a defined stop function, but we did not calculate the
required Performance Level (PLr) or the achieved one (category, MTTFd, diagnostic coverage). That is future work before
deployment.

**"Is your E-stop a software stop?"**
Our software reacts to the E-stop flag at two levels: the ESP32 firmware and the behavior tree. An ISO 13850 emergency
stop should also cut power in hardware, independent of any software. Describe the hardware E-stop circuit here if the
team has one; otherwise say that a hardwired E-stop is part of the deployment work.

**"What kind of stop does the watchdog make?"**
A controlled stop: each axis decelerates within its acceleration limit and then holds position with power on, so the lift
does not drop. That fits a loss-of-signal stop. It is not a substitute for the emergency stop.

**"Why REP 105 only in part?"**
REP 105 allows a robot without global localisation to run with `odom` alone. We have no `map` yet because the robot works
station by station along a row; the `row` frame with per-station correction comes with the EKF in step 6.

**"Why not use a standard protocol such as micro-ROS or Modbus?"**
We needed time-stamped set-points on a shared clock and a firmware that runs the same code in the simulator. A small custom
protocol on standard building blocks (IEEE 754 floats, CRC-16/CCITT, COBS) gave us that with tests on both sides.

**"How did the AI standards change anything?"**
They changed how we chose the model: per-class recall and onboard processing time, not the single highest average score.
That is why Model 3 was chosen.
