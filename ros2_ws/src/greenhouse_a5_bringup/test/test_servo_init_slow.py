"""servo_init on the real robot's launch (desk test 2026-12-22): everything starts at once, so start_servo waits for the first joint states and answers after more than 5 s.
servo_init gave up, and Servo was never paused at the start."""
import os
import threading
import time

os.environ.setdefault("ROS_LOCALHOST_ONLY", "1")

import pytest  # noqa: E402
import rclpy  # noqa: E402
from rclpy.executors import MultiThreadedExecutor  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402

from greenhouse_a5_bringup import servo_init  # noqa: E402


@pytest.mark.parametrize("answer_s, code, calls", [("0.3", 1, ["start_servo"]), ("10.0", 0, ["start_servo", "pause_servo"])])
def test_it_waits_as_long_as_it_is_told(answer_s, code, calls):
    got, ctx = [], rclpy.Context()
    rclpy.init(context=ctx)
    srv = rclpy.create_node("slow_servo", context=ctx)

    def answer(name, delay):
        def cb(_rq, rs):
            got.append(name); time.sleep(delay); rs.success = True
            return rs
        return cb
    srv.create_service(Trigger, "/slow_servo/start_servo", answer("start_servo", 1.0)); srv.create_service(Trigger, "/slow_servo/pause_servo", answer("pause_servo", 0.0))
    ex = MultiThreadedExecutor(2, context=ctx); ex.add_node(srv); th = threading.Thread(target=ex.spin, daemon=True); th.start()
    try:
        with pytest.raises(SystemExit) as e:
            servo_init.main(["--ros-args", "-p", "ns:=/slow_servo", "-p", "answer_s:=" + answer_s])
        time.sleep(1.1)
        assert e.value.code == code and got == calls
    finally:
        ex.shutdown(); ctx.try_shutdown(); th.join(5)


def test_the_real_launch_gives_servo_time(tmp_path):
    from test_real_mission_launch import build, params
    nodes, _, _, _ = build("real_mission", tmp_path)
    assert params(nodes["servo_init"])["answer_s"] >= 60.0
