"""M3: positive controls with the REAL twist_mux 4.3.0 process and our YAML, private DDS domain (conftest).

(a) no lock publisher -> teleop blocked at start-up; (b) lock false at 10 Hz -> teleop passes (this makes (a) non-void);
(c) lock true -> teleop and row blocked and NO zero Twist is published; (d) /cmd_vel_hold (255) passes while locked;
(e) lock publisher stops -> output stops within 0.5 s + slack; (f) priority: teleop beats row.
"""
import os
import pathlib
import shutil
import signal
import subprocess
import time

import pytest
import rclpy
from conftest import PKG, record
from geometry_msgs.msg import Twist
from harness import Spinner
from rclpy.node import Node
from std_msgs.msg import Bool

MUX = "/opt/ros/humble/lib/twist_mux/twist_mux"

pytestmark = pytest.mark.skipif(not pathlib.Path(MUX).exists(), reason="twist_mux 4.3.0 is not installed")


class MuxBench(Node):
    def __init__(self):
        super().__init__("mux_bench")
        self.out = []                                    # (t, linear.x, angular.z)
        self.create_subscription(Twist, "/cmd_vel_out", lambda m: self.out.append((time.monotonic(), m.linear.x, m.angular.z)), 100)
        self.pubs = {k: self.create_publisher(Twist, t, 10) for k, t in
                     (("teleop", "/cmd_vel_teleop"), ("row", "/cmd_vel_row"), ("hold", "/cmd_vel_hold"))}
        self.lock_pub = self.create_publisher(Bool, "/hold_chassis", 10)
        self.vals = {"teleop": None, "row": None, "hold": None}      # value to publish (None = silent)
        self.lock = None                                 # None = no lock publisher, True/False = publish at 10 Hz
        self.create_timer(0.05, self._tick_cmds)         # 20 Hz commands
        self.create_timer(0.1, self._tick_lock)          # 10 Hz lock
        self.lock_last_pub = None

    def _tick_cmds(self):
        for k, v in self.vals.items():
            if v is not None:
                m = Twist()
                m.linear.x = float(v)
                self.pubs[k].publish(m)

    def _tick_lock(self):
        if self.lock is not None:
            m = Bool()
            m.data = bool(self.lock)
            self.lock_pub.publish(m)
            self.lock_last_pub = time.monotonic()

    def count_since(self, t):
        return [o for o in self.out if o[0] >= t]


@pytest.fixture(scope="module")
def bench():
    proc = subprocess.Popen([MUX, "--ros-args", "--params-file", str(PKG / "config" / "twist_mux.yaml")],
                            stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, env=dict(os.environ), start_new_session=True)
    node = MuxBench()
    sp = Spinner(node, threads=2)
    time.sleep(1.5)                                      # start-up and discovery
    assert proc.poll() is None, proc.stderr.read().decode()
    yield node
    sp.close()
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)


def window(b, secs):
    t0 = time.monotonic()
    time.sleep(secs)
    return b.count_since(t0)


def test_M3_sequence(bench):
    b = bench
    # (a) locked at start-up: no lock publisher, teleop publishing
    b.vals["teleop"] = 0.3
    n_a = len(window(b, 1.5))
    assert n_a == 0, "teleop passed although the lock was never published"
    # (b) bench override: lock false at 10 Hz -> teleop passes (positive control of (a))
    b.lock = False
    n_b = window(b, 1.5)
    assert len(n_b) >= 10 and all(o[1] == pytest.approx(0.3) for o in n_b[-5:])
    # (f) priority: teleop (100) beats row (50) when both publish; row alone passes
    b.vals["row"] = 0.1
    w = window(b, 1.0)
    assert len(w) >= 10 and all(o[1] == pytest.approx(0.3) for o in w[2:])
    b.vals["teleop"] = None
    time.sleep(0.8)                                      # teleop timeout 0.5 s
    w = window(b, 1.0)
    assert len(w) >= 10 and all(o[1] == pytest.approx(0.1) for o in w)
    # (c) lock true: teleop and row blocked, nothing published (in particular no zero Twist)
    b.vals["teleop"] = 0.3
    b.lock = True
    time.sleep(0.3)
    t_lock = time.monotonic()
    w = window(b, 1.5)
    n_c = len(w)
    assert n_c == 0, f"{n_c} messages while locked (zero Twist published? values {[o[1] for o in w][:5]})"
    # (d) /cmd_vel_hold (255, same as the lock) passes while locked: an explicit zero reaches the output
    b.vals["hold"] = 0.0
    w = window(b, 1.0)
    assert len(w) >= 10 and all(o[1] == 0.0 for o in w), "hold topic did not pass or a non-zero command leaked"
    b.vals["hold"] = None
    # (e) lock publisher dies while unlocked: output stops within the lock timeout
    b.lock = False
    window(b, 1.0)
    assert len(b.count_since(time.monotonic() - 0.3)) > 0
    b.lock = None
    t_dead = b.lock_last_pub
    time.sleep(1.2)
    last_out = max(o[0] for o in b.out)
    stop_after = last_out - t_dead
    assert stop_after <= 0.5 + 0.3, stop_after
    assert len(window(b, 1.0)) == 0
    record("M3_a_msgs_without_lock_publisher", n_a)
    record("M3_b_msgs_with_lock_false_1.5s", len(n_b))
    record("M3_c_msgs_while_locked_1.5s", n_c)
    record("M3_c_zero_twist_published_on_lock", n_c > 0)
    record("M3_e_output_stops_after_lock_publisher_dies_s", stop_after)
    del t_lock
