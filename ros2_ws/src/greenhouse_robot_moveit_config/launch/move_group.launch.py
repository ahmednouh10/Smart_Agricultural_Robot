"""move_group for the greenhouse robot arm. Expects robot_state_publisher + controllers to be running
(mock.launch.py or sim.launch.py from greenhouse_robot_bringup).

ros2 launch greenhouse_robot_moveit_config move_group.launch.py [use_sim_time:=true] [sim_mode:=gazebo]
    [kinematics:=kinematics_analytic_plugin.yaml (default, exact 4-DOF IK) | kinematics.yaml | kinematics_kdl_pitchlock.yaml |
                 kinematics_pick_ik.yaml | kinematics_pick_ik_orient.yaml]
    [pipelines:=ompl,chomp,ompl_chomp,pilz_industrial_motion_planner]   (first = default)
    [octomap:=false (default) | true]   stock MoveIt OctoMap from the D405 depth image (A5, Phase 2). OFF = the launch is identical to
        the one without this argument (test/test_octomap_launch.py proves it). ON loads config/sensors_3d_d405.yaml and
        [octomap_resolution:=<m>]            override of the 0.01 m in that file (empty = keep the file value)
        [depth_info_topic:=/camera/color/camera_info]   remap of /camera/aligned_depth_to_color/camera_info (the sim camera does not
                                              publish it; real camera with align_depth: depth_info_topic:="")
        [octomap_gl:=nvidia (default) | software | none]   OpenGL for the self filter (mesh_filter opens a hidden GLUT window):
                                              nvidia = NVIDIA GLX offload (laptop; never the AMD iGPU), software = Mesa CPU renderer
                                              (fallback), none = set nothing (Pi: run the whole launch under `xvfb-run -a`).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def moveit_config(sim_mode="mock", kinematics="kinematics_analytic_plugin.yaml", pipelines=("ompl",), octomap=False):
    desc = get_package_share_directory("greenhouse_robot_description")
    builder = MoveItConfigsBuilder("greenhouse_robot", package_name="greenhouse_robot_moveit_config")
    if octomap:     # only then: adds `sensors`, `d405_depth.*`, `octomap_resolution` to the move_group parameters
        builder = builder.sensors_3d(file_path=OCTOMAP_SENSORS_FILE)
    return (builder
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


# --- OctoMap (A5 Phase 2, default OFF) ---------------------------------------------------------------------------------------------
OCTOMAP_SENSORS_FILE = "config/sensors_3d_d405.yaml"          # relative to greenhouse_robot_moveit_config; NOT sensors_3d.yaml (auto-loaded)
DEPTH_INFO_TOPIC_EXPECTED = "/camera/aligned_depth_to_color/camera_info"   # image_transport: <namespace of image_topic>/camera_info
# OpenGL environment for the self filter. nvidia: PRIME render offload (laptop, NVIDIA only, never the AMD iGPU); software: Mesa llvmpipe
# on the CPU (fallback, under the thermal guard); none: nothing set (Pi under xvfb-run).
OCTOMAP_GL_ENV = {
    "nvidia": {"__NV_PRIME_RENDER_OFFLOAD": "1", "__GLX_VENDOR_LIBRARY_NAME": "nvidia"},
    "software": {"LIBGL_ALWAYS_SOFTWARE": "1"},
    "none": {},
}


def octomap_node_options(octomap, depth_info_topic, octomap_gl, octomap_resolution=""):
    """(extra parameter dicts, remappings, additional_env) for the move_group Node. All empty when octomap is False."""
    if not octomap:
        return [], [], {}
    if octomap_gl not in OCTOMAP_GL_ENV:
        raise RuntimeError("octomap_gl must be one of %s, got %r" % (sorted(OCTOMAP_GL_ENV), octomap_gl))
    params = [{"octomap_resolution": float(octomap_resolution)}] if str(octomap_resolution).strip() else []
    remaps = [(DEPTH_INFO_TOPIC_EXPECTED, depth_info_topic)] if depth_info_topic else []
    return params, remaps, dict(OCTOMAP_GL_ENV[octomap_gl])


def launch_setup(context):
    octomap = LaunchConfiguration("octomap").perform(context) == "true"
    cfg = moveit_config(LaunchConfiguration("sim_mode").perform(context), LaunchConfiguration("kinematics").perform(context),
                        [x.strip() for x in LaunchConfiguration("pipelines").perform(context).split(",") if x.strip()],
                        octomap=octomap)
    use_sim_time = LaunchConfiguration("use_sim_time").perform(context) == "true"
    if octomap:
        extra_params, remaps, env = octomap_node_options(
            True, LaunchConfiguration("depth_info_topic").perform(context), LaunchConfiguration("octomap_gl").perform(context),
            LaunchConfiguration("octomap_resolution").perform(context))
        nodes = [Node(package="moveit_ros_move_group", executable="move_group", output="screen",
                      parameters=[cfg.to_dict(), {"use_sim_time": use_sim_time}] + extra_params,
                      remappings=remaps, additional_env=env)]
    else:    # exactly the node of the launch before the octomap argument existed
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
        DeclareLaunchArgument("octomap", default_value="false", description="true = stock MoveIt OctoMap from the D405 depth image (loads config/sensors_3d_d405.yaml, remaps camera_info, sets the GL environment); false = launch unchanged"),
        DeclareLaunchArgument("octomap_resolution", default_value="", description="octomap only: voxel size in m, overrides the 0.01 of sensors_3d_d405.yaml (empty = keep)"),
        DeclareLaunchArgument("depth_info_topic", default_value="/camera/color/camera_info", description="octomap only: remap target of /camera/aligned_depth_to_color/camera_info. Sim camera: the colour info (aligned depth has the colour intrinsics). Real camera with align_depth: empty string = no remap"),
        DeclareLaunchArgument("octomap_gl", default_value="nvidia", description="octomap only, OpenGL for the self filter: nvidia (NVIDIA GLX offload, default) | software (Mesa CPU, fallback) | none (set nothing; Pi under xvfb-run)"),
        OpaqueFunction(function=launch_setup),
    ])
