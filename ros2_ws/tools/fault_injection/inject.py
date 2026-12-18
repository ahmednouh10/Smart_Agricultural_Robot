#!/usr/bin/env python3
"""Inject one fault of the fault table (sim_results/fault_injection/RULES.md) into a running a5_sim mission and record when (ROS and wall time).
usage (with the run's ROS environment and ROS_DOMAIN_ID): python3 inject.py <F1..F7> <run_dir> <delay_s after start>"""
import json, os, subprocess, sys, time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rosgraph_msgs.msg import Clock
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


while "t" not in clk: rclpy.spin_once(n, timeout_sec=0.05)
t_ros, t_wall = clk["t"], time.time()
if fault == "F1": fut = param("estop", ParameterType.PARAMETER_BOOL, True)
elif fault == "F2": fut = param("link_lost", ParameterType.PARAMETER_BOOL, True)
elif fault == "F3": fut = param("watchdog", ParameterType.PARAMETER_BOOL, True)
elif fault == "F4":
    cli = n.create_client(SetBool, "/sim_hw_status/inject_fault"); cli.wait_for_service(timeout_sec=5.0); fut = cli.call_async(SetBool.Request(data=True))
elif fault == "F5":
    fut = None; subprocess.run(["ros2", "control", "switch_controllers", "--deactivate", "joint_state_broadcaster", "--best-effort", "-c", "/controller_manager"], capture_output=True, timeout=20)
elif fault == "F6":
    fut = None; subprocess.run(["pkill", "-f", "gt_perception_gateway"])
elif fault == "F7": fut = param("battery_v", ParameterType.PARAMETER_DOUBLE, 18.0)
elif fault in ("F8", "F9"): fut = param("fault_code", ParameterType.PARAMETER_INTEGER, 14 if fault == "F8" else 13)
else: raise SystemExit("unknown fault " + fault)
if fut is not None: rclpy.spin_until_future_complete(n, fut, timeout_sec=5.0)
json.dump(dict(fault=fault, t_ros=t_ros, t_wall=t_wall, delay_s=delay, done=True), open(os.path.join(run_dir, "inject.json"), "w")); print(fault, "injected at ROS", round(t_ros, 3))
