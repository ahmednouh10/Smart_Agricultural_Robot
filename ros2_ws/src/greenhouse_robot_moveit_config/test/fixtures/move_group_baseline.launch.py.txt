"""move_group for the greenhouse robot arm. Expects robot_state_publisher + controllers to be running
(mock.launch.py or sim.launch.py from greenhouse_robot_bringup).

ros2 launch greenhouse_robot_moveit_config move_group.launch.py [use_sim_time:=true] [sim_mode:=gazebo]
    [kinematics:=kinematics_analytic_plugin.yaml (default, exact 4-DOF IK) | kinematics.yaml | kinematics_kdl_pitchlock.yaml |
                 kinematics_pick_ik.yaml | kinematics_pick_ik_orient.yaml]
    [pipelines:=ompl,chomp,ompl_chomp,pilz_industrial_motion_planner]   (first = default)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(sim_mode="mock", kinematics="kinematics_analytic_plugin.yaml", pipelines=("ompl",)):
    desc = get_package_share_directory("greenhouse_robot_description")
    return (MoveItConfigsBuilder("greenhouse_robot", package_name="greenhouse_robot_moveit_config")
            .robot_description(file_path=os.path.join(desc, "urdf", "greenhouse_robot.urdf.xacro"),
                               mappings={"sim_mode": sim_mode, "controllers_file": "/dev/null"})
            .robot_description_semantic(file_path="config/greenhouse_robot.srdf")
            .robot_description_kinematics(file_path="config/" + kinematics)
            .joint_limits(file_path="config/joint_limits.yaml")
            .trajectory_execution(file_path="config/moveit_controllers.yaml")
            .planning_pipelines(pipelines=list(pipelines), default_planning_pipeline=pipelines[0])
            .pilz_cartesian_limits(file_path="config/pilz_cartesian_limits.yaml")
            .planning_scene_monitor(publish_robot_description=False, publish_robot_description_semantic=True)
            .to_moveit_configs())


def launch_setup(context):
    cfg = moveit_config(LaunchConfiguration("sim_mode").perform(context), LaunchConfiguration("kinematics").perform(context),
                        [x.strip() for x in LaunchConfiguration("pipelines").perform(context).split(",") if x.strip()])
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    nodes = [Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                  parameters=[cfg.to_dict(), {"use_sim_time": use_sim_time}])]
    if LaunchConfiguration("rviz").perform(context) == "true":
        rviz_cfg = os.path.join(get_package_share_directory("greenhouse_robot_moveit_config"), "config", "moveit.rviz")
        nodes.append(Node(package="rviz2", executable="rviz2", output="log", arguments=["-d", rviz_cfg],
                          parameters=[cfg.robot_description, cfg.robot_description_semantic,
                                      cfg.robot_description_kinematics, cfg.planning_pipelines,
                                      cfg.joint_limits, {"use_sim_time": use_sim_time}]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false", description="true when running with Gazebo (/clock)"),
        DeclareLaunchArgument("sim_mode", default_value="mock", description="robot description variant: mock | gazebo | gazebo_effort | real"),
        DeclareLaunchArgument("rviz", default_value="false", description="true = start RViz"),
        DeclareLaunchArgument("kinematics", default_value="kinematics_analytic_plugin.yaml", description="IK config in config/: kinematics_analytic_plugin.yaml (exact 4-DOF, default) | kinematics.yaml (KDL position-only) | kinematics_kdl_pitchlock.yaml | kinematics_pick_ik*.yaml"),
        DeclareLaunchArgument("pipelines", default_value="ompl", description="comma-separated planning pipelines, first = default (ompl, chomp, ompl_chomp, pilz_industrial_motion_planner)"),
        OpaqueFunction(function=launch_setup),
    ])
