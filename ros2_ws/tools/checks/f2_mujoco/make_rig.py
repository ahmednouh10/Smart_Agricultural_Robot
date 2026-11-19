#!/usr/bin/env python3
"""F2 test rig (MUJOCO_BASE_PLAN.md §13). Writes, from the robot URDF:
  rig_robot.xml        MJCF: the URDF as imported by MuJoCo (base fixed, wheels in the air) + `motor` actuators on the
                       2 rear wheels and 2 kingpins, ctrlrange = URDF effort limits, timestep 1 ms
  rig_description.urdf robot_description for robot_state_publisher / ros2_control, with a MujocoSystemInterface block
  rig_controllers.yaml base part of controllers_effort.yaml + the motors.yaml drive data (as sim.launch.py motor_setup)
Not a physics model of the robot: it tests the controller chain only.
Run in two steps:  python3 make_rig.py urdf      (system Python 3.10, needs xacro + ROS)
                   ~/venvs/mujoco4/bin/python make_rig.py mjcf   (MuJoCo 4.0.1)"""
import os, sys, re, subprocess, xml.etree.ElementTree as ET
HERE = os.path.dirname(os.path.abspath(__file__)); WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
SRC = os.path.join(WS, "src"); OUT = HERE
DRIVEN = ["rear_right_wheel_joint", "rear_left_wheel_joint", "front_right_steering_joint", "front_left_steering_joint"]
STATE_ONLY = ["front_right_wheel_joint", "front_left_wheel_joint"]
PLAIN = os.path.join(OUT, "rig_plain.urdf")


def urdf_step():
    import yaml
    xa = os.path.join(SRC, "greenhouse_robot_description", "urdf", "greenhouse_robot.urdf.xacro")
    plain = subprocess.run(["xacro", xa, "use_ros2_control:=false"], capture_output=True, text=True, check=True).stdout
    share = os.path.join(WS, "install", "greenhouse_robot_description", "share") + "/"
    open(PLAIN, "w").write(plain.replace("package://", share))          # MuJoCo needs file paths
    mjcf = os.path.join(OUT, "rig_robot.xml")
    def j(name, cmd):
        c = '      <command_interface name="effort"/>\n' if cmd else ""
        return (f'    <joint name="{name}">\n{c}      <state_interface name="position"/>\n'
                f'      <state_interface name="velocity"/>\n      <state_interface name="effort"/>\n    </joint>\n')
    block = ('  <ros2_control name="MujocoSystem" type="system">\n    <hardware>\n'
             '      <plugin>mujoco_ros2_control/MujocoSystemInterface</plugin>\n'
             f'      <param name="mujoco_model">{mjcf}</param>\n      <param name="headless">true</param>\n'
             '    </hardware>\n' + "".join(j(n, True) for n in DRIVEN) + "".join(j(n, False) for n in STATE_ONLY)
             + '  </ros2_control>\n')
    open(os.path.join(OUT, "rig_description.urdf"), "w").write(plain.replace("</robot>", block + "</robot>"))
    # controller parameters: base part of controllers_effort.yaml + motors.yaml drive data (sim.launch.py motor_setup)
    b = os.path.join(SRC, "greenhouse_robot_bringup", "config")
    cfg = yaml.safe_load(open(os.path.join(b, "controllers_effort.yaml")))
    mot = yaml.safe_load(open(os.path.join(b, "motors.yaml")))
    drive = mot["drive_options"][mot["default_drive"]]; steer = mot["steering"]
    p = cfg["differential_effort_controller"]["ros__parameters"]
    p["drive_motor"] = {"stall_torque": float(drive["torque"]), "no_load_speed": float(drive["max_speed"]),
                        "ratio": float(drive["ratio"]), "efficiency": float(drive["efficiency"])}
    p["drive_input"] = "speed"; p["motor_torque"] = 0.0
    p["steer_motor"] = {"holding_torque": float(steer["torque"]), "max_speed": float(steer["max_speed"]),
                        "ratio": float(steer["ratio"]), "efficiency": float(steer["efficiency"])}
    cm = cfg["controller_manager"]["ros__parameters"]
    out = {"controller_manager": {"ros__parameters": {"update_rate": cm["update_rate"], **{k: cm[k] for k in
           ("joint_state_broadcaster", "differential_effort_controller", "ackermann_steering_controller")}}},
           "differential_effort_controller": cfg["differential_effort_controller"],
           "ackermann_steering_controller": cfg["ackermann_steering_controller"]}
    yaml.safe_dump(out, open(os.path.join(OUT, "rig_controllers.yaml"), "w"), sort_keys=False)
    print("urdf step ok: rig_description.urdf, rig_controllers.yaml, rig_plain.urdf")


def mjcf_step():
    import mujoco
    root = ET.parse(PLAIN).getroot()
    lim = {jt.get("name"): float(jt.find("limit").get("effort")) for jt in root.findall("joint") if jt.find("limit") is not None}
    spec = mujoco.MjSpec.from_file(PLAIN)
    spec.option.timestep = 0.001
    # Rig premise: wheels free in the air, no ground. Contacts OFF: with the base fused into the world, MuJoCo does not
    # filter world-vs-child contacts, and the URDF collision boxes of the wheels overlap the chassis by 48-83 mm, which
    # jammed every wheel in the first run (amendment §13, 2026-11-19).
    spec.option.disableflags |= mujoco.mjtDisableBit.mjDSBL_CONTACT
    for n in DRIVEN:
        a = spec.add_actuator(); a.name = n; a.target = n; a.trntype = mujoco.mjtTrn.mjTRN_JOINT
        a.gaintype = mujoco.mjtGain.mjGAIN_FIXED; a.gainprm[0] = 1.0; a.biastype = mujoco.mjtBias.mjBIAS_NONE
        a.ctrllimited = mujoco.mjtLimited.mjLIMITED_TRUE; a.ctrlrange = [-lim[n], lim[n]]
    m = spec.compile()
    names = [m.joint(i).name for i in range(m.njnt)]
    missing = [n for n in DRIVEN + STATE_ONLY if n not in names]
    assert not missing, f"joints missing in MJCF: {missing}"
    open(os.path.join(OUT, "rig_robot.xml"), "w").write(spec.to_xml())
    print(f"mjcf step ok (MuJoCo {mujoco.__version__}): {m.nbody} bodies, {m.njnt} joints, {m.nu} actuators,",
          {n: lim[n] for n in DRIVEN})


if __name__ == "__main__":
    {"urdf": urdf_step, "mjcf": mjcf_step}[sys.argv[1]]()
