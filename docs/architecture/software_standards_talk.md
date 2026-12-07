# Software standards: talk script (~6.5 minutes, ~1,000 spoken words at 150 words/min)

Spoken text in plain paragraphs; *[bracketed italics]* = what to show or point at. Every claim is backed by a file in the
evidence table at the end. Wording rule used throughout: **"follows"** = visible in the code; **"guided by"** = used as a
design reference, not verified or certified.

---

**1. Opening (35 s)**
Our software follows three groups of standards. First, the ROS Enhancement Proposals, called REPs: the conventions that let
our nodes work with the rest of the ROS ecosystem. Second, one IEEE standard built into the serial protocol. Third, the ISO,
IEC and IEEE safety and AI standards that guided the design of the stop logic and the perception model. I will go from the
most concrete to the least, and I will say clearly which ones are implemented and which ones are design guidance.

**2. REP 103: units and axes (50 s)**
*[show the URDF frame tree with base_link axes and the camera optical frame]*
REP 103 is the standard we follow most closely. It has two parts.
First, units. Every quantity is SI: metres, seconds, radians, volts. You can see it in our interface definitions, where the
unit is written into the field name: `lift_z_m`, `timeout_s`, `battery_v`. Even our 1.2 millimetre alignment tolerance is
stored as `0.0012` metres, never as millimetres.
Second, axes. The robot body uses x forward, y left, z up. The camera has a separate optical frame where z points out of the
lens, x right and y down, because that is how image pixels are laid out. Our URDF generator creates both frames for each
camera stream, so the perception code can turn a pixel and a depth into a 3D point without any hand-made rotation.

**3. REP 105: frames for a mobile base (40 s)**
*[show the TF chain odom → base_footprint → base_link → arm → camera]*
REP 105 defines the names and the meaning of the frames on a mobile robot. Our Ackermann controller publishes the `odom`
frame, which moves smoothly and never jumps, and attaches the robot at `base_footprint`, the point on the floor under the
robot. `base_link` sits on the chassis, and the arm and camera hang from it.
We follow REP 105 only in part: we have no `map` frame yet, because there is no global localisation. The plan is a `row`
frame that plays the role of `map`, corrected once per station, which comes with the state estimator in step 6.

**4. Packaging: REP 144, REP 149, REP 2000 (25 s)**
Our seventeen packages follow REP 144 naming: lowercase, with underscores, all with the `greenhouse_` prefix. Sixteen use
the format 3 package manifest of REP 149; the one exception is an auto-generated IKFast package that we do not use. And
REP 2000 fixes our platform: ROS 2 Humble on Ubuntu 22.04 with Python 3.10, which we never change.

**5. ROS 2 interface conventions (35 s)**
Beyond the REPs, we follow the ROS 2 design guidelines for choosing interfaces. Anything that takes time and can be
cancelled is an action: moving the arm, driving a segment, inspecting a window, aligning at the standoff. Quick questions
are services, such as asking for the next target. Continuous state is a topic, such as the safety status at 50 Hz. All
motors go through ros2_control, the standard control framework, at 100 Hz. Because of this, the same nodes run unchanged
on the real robot and in our MuJoCo simulation.

**6. IEEE 754 in the serial link (30 s)**
*[show one frame layout: type | seq | payload | CRC16, COBS-framed]*
Between the Raspberry Pi and the ESP32 we wrote our own serial protocol. Every number in it is an IEEE 754 32-bit float,
sent little-endian, so the Pi and the ESP32 read exactly the same bits. Each packet carries a sequence number and a
CRC-16 checksum using the standard CCITT polynomial, and COBS framing marks where each packet starts and ends. A corrupted
or lost packet is detected and dropped, and is never executed.

**7. Safety standards: from risk to code (95 s)**
*[show the chain: ISO 12100 hazard → design measure → code]*
For safety we started with ISO 12100, the general method for risk assessment. It identified the hazards: a person entering
the aisle, pinch points at the arm joints, and the shear blade. The design answer to the first one is mechanical: a 50 cm
wide robot leaves no room for a person to pass it.
The software answer comes from ISO 13849-1 and ISO 13850, on safety functions and emergency stops, and from ISO 4254-1 and
ISO 18497 for agricultural and highly automated agricultural machines, which ask for a safe stop on a fault or on loss of
the control signal. We implemented this in three layers.
First, the ESP32 firmware: if no valid command arrives for 200 milliseconds, the watchdog fires and every axis decelerates
to rest and holds. That is the loss-of-signal stop, and it runs without the Pi.
Second, the safety supervisor on the Pi publishes eleven health flags at 50 Hz: E-stop, link, watchdog, fault, controllers,
clock, position valid, and others.
Third, the behavior tree re-checks that status on every tick through a reactive sequence. If any flag fails, the mission is
halted, and the halt is only allowed to cancel motions, never to start one. Then the safe-stop branch takes over and the arm
must be re-homed before work continues.
ISO 10218 for industrial robots was used as a reference only, because our arm is not an industrial robot cell.

**8. AI standards for the perception model (40 s)**
For the leaf detector we used ISO/IEC 22989 for shared AI terms and ISO/IEC 25059 for AI quality. These defined how we
report the model: precision, recall and F1 per class, not only the average, because an average can hide a weak disease
class. ISO/IEC 25059 also shaped the model choice: we picked the model with the best balance between recall and processing
time on the robot, not the one with the highest score.
The IEEE 7000 series, on ethics, transparency and algorithmic bias, guided how we report our results openly, including the
training configurations that did not work.

**9. Honest limits (20 s)**
To be precise about our claims: the REPs and IEEE 754 are implemented and visible in the code. The ISO and IEC standards
guided the design, but we did not calculate a Performance Level under ISO 13849-1, and nothing is certified. That would be
the first task before a real greenhouse deployment.

**Close (15 s)**
In short: the REPs make our software a well-behaved part of the ROS ecosystem, IEEE 754 makes the serial link exact, and the
safety standards gave us a stop logic in three independent layers, from the firmware up to the mission.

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
