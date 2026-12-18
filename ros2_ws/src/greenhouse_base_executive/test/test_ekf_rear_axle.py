"""Regression 2026-12-18: the wheel odometry is the speed of the REAR AXLE. The filter must turn it into the motion of base_footprint (0.20 m ahead): real ekf_node, the robot's own settings."""
import math, os, re, signal, subprocess, time
import pytest, yaml
BR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "greenhouse_robot_bringup")


def test_filter_moves_the_centre_not_the_rear_axle():
    pytest.importorskip("rclpy"); import rclpy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu
    if subprocess.run(["ros2", "pkg", "prefix", "robot_localization"], capture_output=True).returncode: pytest.skip("robot_localization not installed")
    child = yaml.safe_load(open(f"{BR}/config/ekf_odom_tf_off.yaml"))["ackermann_steering_controller"]["ros__parameters"]["base_frame_id"]
    m = re.search(r'"--x", "([-\d.]+)", "--frame-id", "base_footprint", "--child-frame-id", "(\w+)"', open(f"{BR}/launch/real.launch.py").read()); lever, frame = -float(m[1]), m[2]
    assert frame == child and lever == pytest.approx(0.20)
    run = lambda *a: subprocess.Popen(["ros2", "run", *a], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
    ps = [run("tf2_ros", "static_transform_publisher", "--x", str(-lever), "--frame-id", "base_footprint", "--child-frame-id", frame),
          run("robot_localization", "ekf_node", "--ros-args", "-r", "__node:=ekf_filter_node", "--params-file", f"{BR}/config/ekf.yaml")]
    own = not rclpy.ok()
    if own: rclpy.init()
    n = rclpy.create_node("ekf_axle_test"); got = []
    try:
        n.create_subscription(Odometry, "/odometry/filtered", got.append, 50); po, pi = n.create_publisher(Odometry, "/odom", 50), n.create_publisher(Imu, "/imu/zeroed", 50)
        v, w = 0.2, 0.1

        def feed(sec, v, w):
            t0 = time.time()
            while time.time() - t0 < sec:
                st = n.get_clock().now().to_msg(); o = Odometry(); o.header.stamp = st; o.header.frame_id = "odom"; o.child_frame_id = frame; o.twist.twist.linear.x = v; o.twist.covariance[0] = 0.001
                i = Imu(); i.header.stamp = st; i.header.frame_id = "base_footprint"; i.angular_velocity.z = w; i.angular_velocity_covariance[8] = 1e-6; i.orientation_covariance[0] = -1.0
                po.publish(o); pi.publish(i); rclpy.spin_once(n, timeout_sec=0.0); time.sleep(0.01)
        t0 = time.time()
        while (not got or po.get_subscription_count() == 0 or pi.get_subscription_count() == 0) and time.time() - t0 < 20: feed(0.2, 0.0, 0.0)
        feed(1.5, 0.0, 0.0); a = got[-1].pose.pose; feed(5.0, v, w); feed(1.0, 0.0, 0.0); b = got[-1].pose.pose
        yaw = lambda p: 2 * math.atan2(p.orientation.z, p.orientation.w); th = yaw(b) - yaw(a); dx, dy = b.position.x - a.position.x, b.position.y - a.position.y; c, s = math.cos(yaw(a)), math.sin(yaw(a))
        along, side = c * dx + s * dy, -s * dx + c * dy; R = v / w
        assert 0.4 < th < 0.6
        assert side == pytest.approx(R * (1 - math.cos(th)) + lever * math.sin(th), abs=0.015)          # centre; the rear axle alone would give about 0.1 m less
        assert along == pytest.approx(R * math.sin(th) - lever * (1 - math.cos(th)), abs=0.02)
    finally:
        for p in ps:
            os.killpg(p.pid, signal.SIGINT)
            try: p.wait(5)
            except subprocess.TimeoutExpired: os.killpg(p.pid, signal.SIGKILL)
        n.destroy_node()
        if own: rclpy.shutdown()
