"""gyro_zero: /imu/data + /odom (wheel speed) -> /imu/zeroed for the position filter (robot_localization), and the learned bias on ~/bias.
Nothing is published until the bias was measured once with the robot standing (about 3 s after the start)."""
from __future__ import annotations

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64

from greenhouse_base_executive.gyro_zero_logic import GyroZero, ZeroParams


class GyroZeroNode(Node):
    def __init__(self, **kwargs):
        super().__init__("gyro_zero", **kwargs)
        for k, v in vars(ZeroParams()).items():
            self.declare_parameter(k, float(v))
        self.declare_parameter("rate_variance", 2.0e-6)          # (rad/s)^2 of the corrected rate while moving; ASSUMED (noise of the assumed gyro after its filter)
        self.z = GyroZero(ZeroParams(**{k: float(self.get_parameter(k).value) for k in vars(ZeroParams())}))
        self.var = float(self.get_parameter("rate_variance").value)
        self.pub = self.create_publisher(Imu, "/imu/zeroed", 10)
        self.pub_bias = self.create_publisher(Float64, "~/bias", 10)
        self.create_subscription(Odometry, "/odom", lambda m: self.z.wheel(self._t(m), m.twist.twist.linear.x), qos_profile_sensor_data)
        self.create_subscription(Imu, "/imu/data", self._on_imu, qos_profile_sensor_data)

    @staticmethod
    def _t(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def _on_imu(self, m: Imu) -> None:
        known = self.z.bias is not None
        r = self.z.gyro(self._t(m), m.angular_velocity.z)
        if r is None:
            return
        if not known:
            self.get_logger().info(f"gyro bias measured: {self.z.bias:.5f} rad/s")
        out = Imu()
        out.header = m.header
        out.orientation_covariance[0] = -1.0                     # no orientation
        out.linear_acceleration_covariance[0] = -1.0             # not used
        out.angular_velocity.z = float(r)
        out.angular_velocity_covariance = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, self.var]
        self.pub.publish(out)
        self.pub_bias.publish(Float64(data=float(self.z.bias)))


def main(args=None):
    rclpy.init(args=args)
    n = GyroZeroNode()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
