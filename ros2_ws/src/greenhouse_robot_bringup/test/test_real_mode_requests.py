"""Review bug 4 (2026-12-22): the mission's mode requests (enable, hold, homing, clear fault) must reach the ESP32 on the real robot.

real.launch.py runs here with transport:=fake (the firmware core in-process, no hardware): what the BT publishes must change the firmware state,
also when the same request is sent twice in a row."""
import os
import pathlib
import random
import signal
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = str(random.choice([d for d in range(60, 101) if d not in (80, 81, 99)]))   # before rclpy: never talk to a running robot or simulation
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import pytest  # noqa: E402
import rclpy  # noqa: E402
import yaml  # noqa: E402
from controller_manager_msgs.srv import ListControllers  # noqa: E402
from control_msgs.msg import DynamicJointState  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402

SRC = pathlib.Path(__file__).resolve().parents[2]
ENABLE, HOLD, HOME_ARM = 1.0, 2.0, 3.0


def test_the_controller_of_the_bt_topic_is_configured_and_started():
    topic = yaml.safe_load((SRC / "greenhouse_bt/config/bt_executor.yaml").read_text())["bt_executor"]["ros__parameters"]["mode_command_topic"]
    name = topic.strip("/").split("/")[0]
    cfg = yaml.safe_load((SRC / "greenhouse_robot_bringup/config/controllers_real.yaml").read_text())
    assert name in cfg["controller_manager"]["ros__parameters"], f"{name} has no type in controllers_real.yaml"
    assert f'"{name}"' in (SRC / "greenhouse_robot_bringup/launch/real.launch.py").read_text(), f"{name} is never spawned"


@pytest.fixture(scope="module")
def robot(tmp_path_factory):
    log = open(tmp_path_factory.mktemp("real") / "launch.log", "w+")
    p = subprocess.Popen(["ros2", "launch", "greenhouse_robot_bringup", "real.launch.py", "transport:=fake"], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init()
    node = rclpy.create_node("mode_request_test")
    flags, seen = {}, []

    def on_state(m):
        for n, iv in zip(m.joint_names, m.interface_values):
            if n == "esp32":
                flags.update(zip(iv.interface_names, iv.values)); seen.append(dict(flags))
    node.create_subscription(DynamicJointState, "/dynamic_joint_states", on_state, 50)
    pub = node.create_publisher(Float64MultiArray, "/esp32_mode_controller/commands", 10)

    def until(pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if pred():
                return True
        return False
    ask, asked = node.create_client(ListControllers, "/controller_manager/list_controllers"), []

    def active(name):                                    # the topic exists 20-120 ms before the controller listens; a request in that gap is dropped on purpose
        if not asked and ask.service_is_ready():
            asked.append(ask.call_async(ListControllers.Request()))
        return bool(asked and asked[0].done() and any(c.name == name and c.state == "active" for c in asked.pop().result().controller))
    yield flags, seen, lambda v: pub.publish(Float64MultiArray(data=[v])), until, active
    node.destroy_node(); rclpy.shutdown()
    os.killpg(p.pid, signal.SIGINT)                      # only the process group started above
    try:
        p.wait(15)
    except subprocess.TimeoutExpired:
        os.killpg(p.pid, signal.SIGKILL)
    log.seek(0); print(log.read()[-6000:])


def test_requests_reach_the_firmware_also_twice_in_a_row(robot):
    flags, seen, send, until, active = robot
    assert until(lambda: flags.get("enabled") == 1.0, 40.0), f"the robot never came up: {flags}"
    assert until(lambda: active("esp32_mode_controller"), 15.0), "nobody listens to the BT's mode requests"
    for _ in range(2):                                   # HOLD, ENABLE, HOLD, ENABLE
        send(HOLD); assert until(lambda: flags["enabled"] == 0.0, 2.0), "HOLD did not arrive"
        send(ENABLE); assert until(lambda: flags["enabled"] == 1.0, 2.0), "ENABLE did not arrive"
    for k in range(2):                                   # the same request twice, nothing in between
        del seen[:]; send(HOME_ARM)
        assert until(lambda: any(s["homing"] == 1.0 for s in seen), 2.0), f"HOME_ARM number {k + 1} did not arrive"
        assert until(lambda: flags["homing"] == 0.0 and flags["position_valid_arm"] == 1.0, 3.0), "homing never finished"
    send(HOLD); send(ENABLE)                             # back to back, faster than one control cycle: both arrive, in order
    assert until(lambda: flags["enabled"] == 0.0, 2.0) and until(lambda: flags["enabled"] == 1.0, 2.0)
