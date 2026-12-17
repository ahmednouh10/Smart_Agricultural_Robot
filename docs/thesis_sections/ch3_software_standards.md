# Chapter 3 addition: Software Standards and Design Constraints (draft)

> **Note for the author (not thesis text):** insert the sections below after "Other Design Constraints" in Chapter 3.
> Section numbers are placeholders (3.x). Also apply the two corrections at the end of this file to the existing chapter text.

---

## 3.x Standards Applied in the Software Design

The software of the robot comprises:
- the mission logic on the main controller (Raspberry Pi 4, ROS 2);
- the motion planning and control layers;
- the motor-controller firmware (two ESP32 boards, one for the arm and one for the base).

It is the part of the system that carries out most of the safety measures required by the standards in Table 3.1. Table 3.3 lists the standards that shaped the software, the requirement each one places on it, how the software meets that requirement, and how far that has been verified so far. As in Section 3.1, the standards are used as design guidance and are cited by designation.

**Table 3.3: Standards applied in the software design.**

| Standard | Requirement on the software | How the software meets it | Verification status |
|---|---|---|---|
| ISO 12100 | Identify each hazard and define a risk-reduction measure for it | A fault table assigns a detection method and a defined reaction to every hazard the software can see (Table 3.4). Unintended base motion is prevented by locking the wheels while the arm works. A person entering the aisle is addressed by requiring an operator confirmation before every drive. | Reactions implemented and unit-tested; fault-injection tests in the integrated simulation are planned |
| ISO 13850 | Emergency stop overrides all functions, stays latched, and its reset must not restart the machine | The emergency stop is hard-wired and read by an interrupt in the motor controller. It cuts the motor drivers, except the lift, whose lead screw is not self-locking and therefore keeps its holding current. Releasing the button never re-enables the motors: the main controller must send an explicit enable command, the operator must reset the mission, and the arm re-homes before any new motion. | Implemented in firmware and mission logic; unit-tested; not yet tested on hardware |
| ISO 4254-1 and ISO 18497 | Safe stop on a fault or on loss of signal | Loss of signal: the motor controller stops every axis if no valid command arrives for 200 ms. Faults: a safety supervisor evaluates ten conditions at 50 Hz (link, emergency stop, firmware fault, watchdog, motors enabled, arm and steering positions valid, homing complete, controllers active, clock synchronised). It reports *not healthy* if any input is missing or older than 0.5 s (fail-closed). | Implemented and unit-tested; verified in simulation with simulated status inputs |
| ISO 13849-1 | Design principles of safety-related control functions | Stopping is layered so that no single software failure removes it: (1) hard-wired emergency stop, independent of all software; (2) firmware watchdog, independent of the main controller; (3) software safe stop, checked on every decision cycle. | Design principles followed; no Performance Level has been determined (see Section 3.z) |
| ISO 10218 (reference only) | Speed limits, stopping behaviour, and a defined working envelope for the arm | Joint speed and acceleration are limited to 1.5 rad/s and 2.0 rad/s² (shoulder, elbow) and 0.04 m/s (lift), in the planner and again in the firmware. The working envelope is enforced by joint position limits and by collision checking against a 3D map built from the wrist camera. A safe stop only cancels motion and never starts a new one. | Implemented; verified in simulation |
| ISO 16119 | Spraying applied only to confirmed targets | The mission logic contains the spraying steps, but they are disabled until the sprayer hardware exists. | Reserved for future work |
| ROS REP 103 | Standard units and coordinate conventions | All software quantities use SI units (m, rad, s) and right-handed coordinate frames. | Followed throughout |
| ITU-T V.41 (CRC-16) | Error detection on the serial link | Every packet between the main controller and the motor controller carries a CRC-16 checksum (polynomial 0x1021); corrupted packets are rejected and counted. | Implemented and unit-tested |

### 3.x.1 Layered stopping

The software is organised so that stopping does not depend on a single component:

1. **Hard-wired emergency stop.** It cuts motor-driver power directly and works with no software running.
2. **Firmware watchdog.** The motor controller stops every axis after 200 ms without a valid command, even if the main controller has frozen.
3. **Software safe stop.** The mission logic re-checks the safety status at the top of the decision tree on every cycle. When the check fails, the running action is halted: arm commands are cancelled and the wheels are locked. The operator is then informed of the reason and the system waits for a reset. The safe stop never starts a motion, so it is safe to run even if the motors have lost power.

### 3.x.2 Hazards and software reactions

Table 3.4 condenses the fault table used in the software design (ISO 12100).

**Table 3.4: Hazards detected by the software and the defined reactions.**

| Hazard or fault | Detected by | Reaction |
|---|---|---|
| Emergency stop pressed | Emergency-stop input | Safe stop; restart only after enable, operator reset and re-homing |
| Loss of the controller link | Link status, firmware watchdog | Safe stop |
| Stepper motor loses steps | Encoder comparison in the firmware | Position corrected; if it cannot be corrected, fault, safe stop and re-homing |
| Stale sensor or joint data | Data age check (fail-closed) | Safe stop |
| Motion planning or execution fails for one leaf | Action failure | Arm backs off; leaf marked and retried once later; mission continues |
| Cut exceeds its 15 s time limit | Timeout | Arm backs off; leaf marked and retried once later |
| Shear contact permission not restored | Check after each cut stroke | Fault and safe stop |
| Driving to the next area fails | Drive action failure | Control handed back to the operator |

---

## 3.y Software Design Constraints

Table 3.5 lists the constraints that bounded the software design and the decision each one produced.

**Table 3.5: Software design constraints and their influence on the design.**

| Constraint | How it limited the software | Resulting decision |
|---|---|---|
| Onboard computing | The Raspberry Pi 4 cannot run the vision model fast enough to guide the arm. | Vision runs on a separate computer with an NVIDIA GPU. The Pi runs mission logic, planning and control. Time-critical motor control runs on the ESP32 microcontroller at 1 kHz. |
| Real-time timing | A general-purpose operating system cannot guarantee exact motor timing. | Control loop at 100 Hz on the Pi. Each set-point is time-stamped to execute 30 ms later on a synchronised clock, and the firmware interpolates between set-points at 1 kHz. |
| Time per leaf | Each leaf must be processed within a fixed time. | Motors alone ≤ 4 s per leaf; with camera checks, 10 s target and a 15 s hard limit enforced by a timeout in the mission logic. |
| Accuracy | The shear's capture gap is a few millimetres. | Goal tolerance 2 mm, path tolerance 5 mm on the cut approach, and a final alignment within 1.2 mm for four consecutive camera frames before cutting. |
| Contact force | The shoulder motor's torque margin is small. | The cutting approach is designed for at most 1 N of contact; only the shear may touch the plant, and only during the 30 mm cutting stroke. |
| Operating space | The aisle is 60 cm and the robot 50 cm wide. | The base parks for each work area and the arm works sideways within its reach. Steering is limited to 17.8° (minimum turning radius 1.21 m), avoiding a dead point of the steering linkage. |
| Mass and stability | Extending the arm shifts the centre of gravity on a narrow track. | Speed and acceleration limits on all joints; the base never moves while the arm is working. |
| Fixed mechanical design | No parts or joints could be added to solve a problem. | Problems were addressed in software rather than by redesign. For example, an analytic inverse-kinematics solver and damped-least-squares motion timing keep joint speeds within limits near the arm's singular configuration at full reach (the last few centimetres of reach remain a physical limit). |
| Cost | Limited budget. | Open-source software only (ROS 2, MoveIt, BehaviorTree.CPP, MuJoCo); low-cost controllers. |
| Maintainability | Components must be replaceable, and settings must stay consistent. | Standard ROS 2 control interfaces. A single configuration file generates the firmware settings and is checked at every connection. The mission is an editable XML tree. |
| Simulation before hardware | The robot had to be developed and tested before the hardware was available. | The same software runs unchanged in a physics simulation (MuJoCo) and on the robot, through a common hardware interface. |

---

## 3.z Compliance Status and Limitations

To state the system's limits openly, as Section 3.3 requires, the following points are noted:

- **No Performance Level determined (ISO 13849-1).** The main controller and its software are not a safety-rated system. The safety function that does not depend on software is the hard-wired emergency stop. Determining a Performance Level for the stop functions is left for the hardware phase.
- **No person detection (ISO 18497).** The robot cannot detect a person in the aisle. This residual risk is handled by the aisle rule in the operating instructions and by the operator confirmation required before every drive.
- **Verification so far is in simulation.** The safety reactions are implemented and unit-tested, and the full mission has been run in simulation. Fault-injection tests in the integrated simulation, and all tests on the physical robot, are still to be carried out.
- **Reduced speed near people (ISO 10218) is not implemented.** The arm's speed limits come from motor sizing, not from a collaborative-operation limit. This is acceptable only because no person may be in the aisle while the robot operates.

---

## Corrections to the existing Chapter 3 text (for the author)

1. **EU 1935/2004 (food contact).**
   - The robot now uses a leaf-cutting shear and does not handle fruit, so remove this row from Table 3.1 and the "Health of consumers" paragraph.
   - If the shear may touch fruit while cutting, keep the paragraph but reword it: replace "gripper surfaces that touch the tomatoes" with "shear surfaces that may contact the plant".
2. **"Onboard computing speed (vision)" in Table 3.2.** Replace the resulting decision with:
   > The selected model (Model 3, 640 px, 45.13 ms per image) runs on a separate computer with an NVIDIA GPU; the Raspberry Pi 4 runs mission logic and control only, because the model is too slow on the Pi to guide the arm.
3. **"Gripper cutting edge"** (Table 3.1, ISO 12100 row, and the Safety constraint): replace with **"shear cutting edge"**.
