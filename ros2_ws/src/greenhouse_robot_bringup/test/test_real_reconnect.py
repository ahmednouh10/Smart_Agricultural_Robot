"""Review recommendation 8 (2026-12-22): the USB cable of the ESP32 is pulled and put back while real.launch.py runs.

Real launch file, real serial transport, fake ESP32 on a pseudo-terminal (no hardware). The link must come back by itself, in HOLD, and only an ENABLE may
start the robot again. The pseudo-terminal goes away with the program, so this is also a restart of the board: it comes back with a new clock."""
import os
import random
import signal
import subprocess
import time

os.environ["ROS_DOMAIN_ID"] = str(random.choice([d for d in range(60, 101) if d not in (80, 81, 99)]))   # before rclpy: never talk to a running robot or simulation
os.environ["ROS_LOCALHOST_ONLY"] = "1"

import rclpy  # noqa: E402
from control_msgs.msg import DynamicJointState  # noqa: E402
from controller_manager_msgs.srv import ListControllers  # noqa: E402
from std_msgs.msg import Float64MultiArray  # noqa: E402


def stop(p):
    if p.poll() is None:
        os.killpg(p.pid, signal.SIGINT)                  # only the process groups started here
        try:
            p.wait(15)
        except subprocess.TimeoutExpired:
            os.killpg(p.pid, signal.SIGKILL)


def test_the_link_comes_back_in_hold(tmp_path):
    prefix = str(tmp_path / "esp32"); log = open(tmp_path / "launch.log", "w+")
    board = lambda: subprocess.Popen(["ros2", "run", "greenhouse_robot_hardware", "fake_esp32_pty", prefix], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    esp = board(); end = time.monotonic() + 10
    while not os.path.exists(prefix + "_robot") and time.monotonic() < end:
        time.sleep(0.1)
    robot = subprocess.Popen(["ros2", "launch", "greenhouse_robot_bringup", "real.launch.py", f"port:={prefix}_robot"], stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
    rclpy.init(); node = rclpy.create_node("reconnect_test"); flags, rx = {}, [0.0]

    def on_state(m):
        for n, iv in zip(m.joint_names, m.interface_values):
            if n == "esp32":
                flags.update(zip(iv.interface_names, iv.values)); rx[0] = time.monotonic()
    node.create_subscription(DynamicJointState, "/dynamic_joint_states", on_state, 50)
    pub = node.create_publisher(Float64MultiArray, "/esp32_mode_controller/commands", 10); cli = node.create_client(ListControllers, "/controller_manager/list_controllers")
    fresh = lambda: time.monotonic() - rx[0] < 0.3

    def until(pred, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
            if pred():
                return True
        return False

    def active():
        f = cli.call_async(ListControllers.Request()); assert until(f.done, 10.0)
        return {c.name for c in f.result().controller if c.state == "active"}
    try:
        assert until(lambda: fresh() and flags.get("enabled") == 1.0, 40.0), f"the robot never came up: {flags}"
        want = {"joint_state_broadcaster", "arm_controller", "blade_controller", "ackermann_steering_controller", "imu_sensor_broadcaster", "sample_clock_controller", "esp32_mode_controller"}
        end = time.monotonic() + 20
        while active() != want and time.monotonic() < end:
            time.sleep(0.2)
        assert active() == want
        until(lambda: False, 1.5)                        # link_keeper looks once a second or faster: it has seen them all running
        stop(esp)
        # Humble leaves the controllers running after a hardware error: the status must not go on saying "link ok, enabled" from the last values
        assert until(lambda: fresh() and flags["link_ok"] == 0.0 and flags["enabled"] == 0.0, 2.0), f"2 s after the cable was pulled the status still says {flags}"
        until(lambda: False, 4.0); esp = board()
        assert until(lambda: fresh() and flags.get("link_ok") == 1.0, 20.0), "the link did not come back"
        assert until(lambda: False, 1.5) is False and flags["enabled"] == 0.0, "the robot must come back in HOLD"
        end = time.monotonic() + 10
        while active() != want and time.monotonic() < end:
            time.sleep(0.2)
        assert active() == want, "the controllers that ran before must run again"
        assert flags["enabled"] == 0.0
        pub.publish(Float64MultiArray(data=[1.0])); assert until(lambda: flags["enabled"] == 1.0, 5.0), "ENABLE did not work after the reconnect"
    finally:
        stop(robot); stop(esp); node.destroy_node(); rclpy.shutdown(); log.seek(0); print(log.read()[-7000:])
