"""row_drive on the fused estimate (along_row): the filter keeps publishing when a sensor dies, so the drive must watch the sensors itself."""
import math
import time

import pytest
from greenhouse_interfaces.action import DriveSegment  # noqa: F401  (interfaces sourced)
from harness import DriveClient, Plant, Recorder, Spinner, overrides, wait_until
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Imu

from greenhouse_base_executive.row_drive import RowDrive

OK, ODOM_LOST = 0, 4


class Filter(Node):
    """/odom -> /odometry/filtered (the row is turned by 30 deg in odom) at 50 Hz, ALSO when /odom or the gyro is silent; and the gyro itself."""

    def __init__(self, plant):
        super().__init__("fake_filter")
        self.plant, self.gyro_on = plant, True
        self.pub, self.imu = self.create_publisher(Odometry, "/odometry/filtered", 10), self.create_publisher(Imu, "/imu/zeroed", 10)
        self.create_timer(0.02, self._tick)

    def _tick(self):
        a, m = math.radians(30), Odometry()
        m.pose.pose.position.x, m.pose.pose.position.y = self.plant.x * math.cos(a), self.plant.x * math.sin(a)
        m.pose.pose.orientation.w, m.pose.pose.orientation.z = math.cos(a / 2), math.sin(a / 2)
        self.pub.publish(m)
        if self.gyro_on:
            self.imu.publish(Imu())


@pytest.fixture
def rig():
    plant = Plant(); flt = Filter(plant); rec = Recorder(); cl = DriveClient()
    drive = RowDrive(parameter_overrides=overrides(along_row=True, odom_topic="/odometry/filtered"))
    sp = Spinner(drive, plant, flt, rec, cl)
    assert cl.ac.wait_for_server(timeout_sec=10.0)
    time.sleep(0.5)
    yield plant, flt, rec, cl
    sp.close()


@pytest.mark.parametrize("dist", [0.4, -0.3])
def test_distance_along_a_turned_row(rig, dist):
    plant, _, _, cl = rig
    res = cl.result(cl.send(dist, 0.2, 20.0))
    assert res.result.error_code == OK and abs(plant.x - dist) <= 0.005


@pytest.mark.parametrize("dead", ["wheel", "gyro"])
def test_dead_sensor_ends_the_drive_although_the_filter_goes_on(rig, dead):
    plant, flt, rec, cl = rig
    mark = rec.mark(); gh = cl.send(3.0, 0.2, 30.0)
    assert wait_until(lambda: plant.x > 0.08, 6.0) is not None
    if dead == "wheel":
        plant.frozen = True
    else:
        flt.gyro_on = False
    t0 = time.monotonic(); res = cl.result(gh, 5.0)
    assert res.result.error_code == ODOM_LOST and time.monotonic() - t0 <= 0.75
    time.sleep(0.3)
    assert rec.msgs[mark:][-1][1] == 0.0
