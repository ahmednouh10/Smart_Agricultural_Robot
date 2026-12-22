"""Real robot bringup: ros2_control with sim_mode:=real and greenhouse_robot_hardware/GreenhouseRobotSystem (one serial
link to the robot's ESP32, greenhouse_robot_hardware/PROTOCOL.md; one board since 2026-12-18, an I2C multiplexer serves the sensors).

ros2 launch greenhouse_robot_bringup real.launch.py [port:=/dev/esp32] [transport:=serial|fake] [camera:=true] [use_ekf:=false]

- transport:=fake runs the ESP32's firmware core in-process (no hardware): a dry run of the whole real bringup.
- port:=/tmp/gh_fake_esp32_robot with `ros2 run greenhouse_robot_hardware fake_esp32_pty`
  exercises the real serial path. A board that answers with another board id or config hash is refused at startup.
- controllers.yaml + controllers_real.yaml (arm_controller sends position + velocity).
- Optional Intel RealSense D405 driver (sudo apt install ros-humble-realsense2-camera).
  IMPORTANT: the driver is started with publish_tf:=false. The URDF already contains camera_link,
  camera_color_frame, camera_*_optical_frame (same names as the driver's defaults) published by
  robot_state_publisher; a second publisher would make the TF tree fight. Replace the CAD camera pose in the
  URDF with the hand-eye calibration result instead of letting the driver publish its own extrinsics.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

BASE_REMAPS = [
    ("/ackermann_steering_controller/tf_odometry", "/tf"),
    ("/ackermann_steering_controller/odometry", "/odom"),
    ("/ackermann_steering_controller/reference_unstamped", "/cmd_vel"),
    ("/imu_sensor_broadcaster/imu", "/imu/data"),
]


def generate_launch_description():
    desc = FindPackageShare("greenhouse_robot_description")
    bringup = FindPackageShare("greenhouse_robot_bringup")
    use_ekf = LaunchConfiguration("use_ekf")
    robot_description = {"robot_description": ParameterValue(Command([
        "xacro ", PathJoinSubstitution([desc, "urdf", "greenhouse_robot.urdf.xacro"]),
        " sim_mode:=real hardware_plugin:=", LaunchConfiguration("hardware_plugin"),
        " hw_transport:=", LaunchConfiguration("transport"), " hw_port:=", LaunchConfiguration("port")]), value_type=str)}
    common = ["--controller-manager", "/controller_manager", "--controller-manager-timeout", "30"]

    return LaunchDescription([
        DeclareLaunchArgument("hardware_plugin", default_value="greenhouse_robot_hardware/GreenhouseRobotSystem", description="ros2_control SystemInterface plugin (pkg/Class) for the real robot"),
        DeclareLaunchArgument("transport", default_value="serial", description="serial = the ESP32 on `port`; fake = an in-process fake ESP32"),
        DeclareLaunchArgument("port", default_value="/dev/esp32", description="serial port of the ESP32 (udev name, PROTOCOL.md 2; one board since 2026-12-18)"),
        DeclareLaunchArgument("camera", default_value="false", description="start realsense2_camera (D405)"),
        DeclareLaunchArgument("use_ekf", default_value="false", description="true = robot_localization owns odom->base_footprint (odometry TF off)"),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[robot_description], output="screen"),
        Node(package="controller_manager", executable="ros2_control_node",
             parameters=[PathJoinSubstitution([bringup, "config", "controllers.yaml"]),
                         PathJoinSubstitution([bringup, "config", "controllers_real.yaml"])],
             remappings=BASE_REMAPS + [("~/robot_description", "/robot_description")], output="screen"),
        *[Node(package="controller_manager", executable="spawner", arguments=[c] + common)
          for c in ["joint_state_broadcaster", "arm_controller", "blade_controller", "imu_sensor_broadcaster", "sample_clock_controller", "esp32_mode_controller"]],
        Node(package="controller_manager", executable="spawner", condition=UnlessCondition(use_ekf),
             arguments=["ackermann_steering_controller"] + common),
        Node(package="controller_manager", executable="spawner", condition=IfCondition(use_ekf),
             arguments=["ackermann_steering_controller", "--param-file",
                        PathJoinSubstitution([bringup, "config", "ekf_odom_tf_off.yaml"])] + common),
        # a lost ESP32 link is configured again by itself, always into HOLD
        Node(package="greenhouse_base_executive", executable="link_keeper", name="link_keeper", output="screen"),
        # position estimate: wheel speed + turn rate (gyro bias removed while standing) -> /odometry/filtered and the TF odom -> base_footprint
        Node(package="greenhouse_base_executive", executable="gyro_zero", name="gyro_zero", condition=IfCondition(use_ekf), output="screen"),
        # the wheel odometry is measured at the rear axle (wheelbase comment in controllers.yaml); the filter needs to know where that is
        Node(package="tf2_ros", executable="static_transform_publisher", name="rear_axle_frame", condition=IfCondition(use_ekf),
             arguments=["--x", "-0.20", "--frame-id", "base_footprint", "--child-frame-id", "rear_axle"]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node", condition=IfCondition(use_ekf), output="screen",
             parameters=[PathJoinSubstitution([bringup, "config", "ekf.yaml"])]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(PathJoinSubstitution(
                [FindPackageShare("realsense2_camera"), "launch", "rs_launch.py"])),
            condition=IfCondition(LaunchConfiguration("camera")),
            launch_arguments={
                "camera_name": "camera",
                "camera_namespace": "",
                "publish_tf": "false",                       # URDF owns the camera frames
                "enable_color": "true",
                "enable_depth": "true",
                "align_depth.enable": "true",
                "depth_module.depth_profile": "848x480x30",  # D405 native 16:9, 87x58 deg
                "depth_module.color_profile": "848x480x30",
            }.items()),
    ])
