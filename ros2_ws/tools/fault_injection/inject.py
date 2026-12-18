#!/usr/bin/env python3
"""Inject one fault of the fault table (sim_results/fault_injection/RULES.md) into a running a5_sim mission and record when (ROS and wall time).
usage (with the run's ROS environment and ROS_DOMAIN_ID): python3 inject.py <F1..F10> <run_dir> <delay_s after start>"""
import json, os, subprocess, sys, time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_srvs.srv import SetBool

fault, run_dir, delay = sys.argv[1], sys.argv[2], float(sys.argv[3])
rclpy.init(); n = rclpy.create_node("fault_injector"); clk = {}
n.create_subscription(Clock, "/clock", lambda m: clk.update(t=m.clock.sec + m.clock.nanosec * 1e-9), 10)
t_end = time.time() + delay
while time.time() < t_end: rclpy.spin_once(n, timeout_sec=0.05)


def param(name, kind, value):
    cli = n.create_client(SetParameters, "/sim_hw_status/set_parameters"); cli.wait_for_service(timeout_sec=5.0); v = ParameterValue(type=kind)
    setattr(v, {ParameterType.PARAMETER_BOOL: "bool_value", ParameterType.PARAMETER_DOUBLE: "double_value", ParameterType.PARAMETER_INTEGER: "integer_value"}[kind], value)
    return cli.call_async(SetParameters.Request(parameters=[Parameter(name=name, value=v)]))


if fault == "F10":                                          # the moment, not a random time: StowArm at the end of a stop has just begun (amendment 5)
    f_bt = open(os.path.join(run_dir, "bt_events.jsonl")); f_bt.seek(0, 2); buf = ""; go = False; t_end = time.time() + 270
    while not go:
        if time.time() > t_end: raise SystemExit("F10: no StowArm within 270 s")
        buf += f_bt.read(); *lines, buf = buf.split("\n"); go = any('"name":"StowArm"' in l and '"status":"RUNNING"' in l for l in lines); rclpy.spin_once(n, timeout_sec=0.02)
while "t" not in clk: rclpy.spin_once(n, timeout_sec=0.05)
t_ros, t_wall = clk["t"], time.time(); effect = None       # effect: checked proof that the fault is there (amendment 3); None = the service answered
if fault == "F1": fut = param("estop", ParameterType.PARAMETER_BOOL, True)
elif fault == "F2": fut = param("link_lost", ParameterType.PARAMETER_BOOL, True)
elif fault == "F3": fut = param("watchdog", ParameterType.PARAMETER_BOOL, True)
elif fault == "F4":
    cli = n.create_client(SetBool, "/sim_hw_status/inject_fault"); cli.wait_for_service(timeout_sec=5.0); fut = cli.call_async(SetBool.Request(data=True))
elif fault == "F5":
    from controller_manager_msgs.srv import SwitchController
    js = {}; n.create_subscription(JointState, "/joint_states", lambda m: js.update(t=time.time()), 10); cli = n.create_client(SwitchController, "/controller_manager/switch_controller"); cli.wait_for_service(timeout_sec=5.0)
    rq = SwitchController.Request(deactivate_controllers=["joint_state_broadcaster"], strictness=SwitchController.Request.BEST_EFFORT); rq.timeout.sec = 2
    t_ros, t_wall = clk["t"], time.time(); f5 = cli.call_async(rq); rclpy.spin_until_future_complete(n, f5, timeout_sec=5.0); fut = None; t_w = time.time() + 1.0
    while time.time() < t_w: rclpy.spin_once(n, timeout_sec=0.05)
    effect = bool(f5.done() and f5.result().ok and time.time() - js.get("t", 0.0) > 0.5)       # the positions are really silent
elif fault in ("F6", "F10"):
    fut = None; n_p = len(subprocess.run(["pgrep", "-f", "gt_perception_gateway"], capture_output=True, text=True).stdout.split()); subprocess.run(["pkill", "-f", "gt_perception_gateway"]); time.sleep(2.0)
    effect = n_p > 0 and not subprocess.run(["pgrep", "-f", "gt_perception_gateway"], capture_output=True, text=True).stdout.split()
elif fault == "F7": fut = param("battery_v", ParameterType.PARAMETER_DOUBLE, 18.0)
elif fault in ("F8", "F9"): fut = param("fault_code", ParameterType.PARAMETER_INTEGER, 14 if fault == "F8" else 13)
else: raise SystemExit("unknown fault " + fault)
if fut is not None: rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0); effect = bool(fut.done())
json.dump(dict(fault=fault, t_ros=t_ros, t_wall=t_wall, delay_s=delay, done=True, effect=effect), open(os.path.join(run_dir, "inject.json"), "w")); print(fault, "injected at ROS", round(t_ros, 3), "effect", effect)
