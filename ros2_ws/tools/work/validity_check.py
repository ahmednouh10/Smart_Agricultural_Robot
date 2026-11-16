import time, rclpy
from rclpy.node import Node
from moveit_msgs.srv import GetStateValidity
from moveit_msgs.msg import RobotState
from sensor_msgs.msg import JointState
from rclpy.action import ActionClient
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
import tf2_ros
ARM = ["lift_joint", "shoulder_joint", "elbow_joint", "wrist_pitch_joint"]
rclpy.init(); n = Node("validity_check"); buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
def wait(f, t=20):
    e = time.time() + t
    while not f.done() and time.time() < e: rclpy.spin_once(n, timeout_sec=0.05)
    return f.result()
sv = n.create_client(GetStateValidity, "/check_state_validity"); sv.wait_for_service(timeout_sec=20)
for name, q in [("home", [0, 0, 0, 0]), ("stow", [0, 1.4, -2.4, 0])]:
    r = GetStateValidity.Request(); r.group_name = "arm"; r.robot_state = RobotState(); r.robot_state.joint_state = JointState(name=ARM, position=[float(v) for v in q])
    res = wait(sv.call_async(r)); print(f"{name}: valid={res.valid} contacts={[(c.contact_body_1, c.contact_body_2) for c in res.contacts][:3]}")
ac = ActionClient(n, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"); ac.wait_for_server(timeout_sec=10)
g = FollowJointTrajectory.Goal(); g.trajectory.joint_names = ARM; pt = JointTrajectoryPoint(); pt.positions = [0.0, 1.4, -2.4, 0.0]; pt.time_from_start.sec = 2; g.trajectory.points = [pt]
h = wait(ac.send_goal_async(g)); res = wait(h.get_result_async(), 15); print("stow trajectory error_code", res.result.error_code)
e = time.time() + 1.5
while time.time() < e: rclpy.spin_once(n, timeout_sec=0.05)
for f in ["tcp", "wrist_link", "arm_link2", "camera_link"]:
    t = buf.lookup_transform("base_link", f, rclpy.time.Time()).transform.translation
    print(f"stow {f:12s} in base_link: x={t.x:+.3f} y={t.y:+.3f} z={t.z:+.3f}  (chassis x[-0.35,0.35] y[-0.26,0.25])")
rclpy.shutdown()
