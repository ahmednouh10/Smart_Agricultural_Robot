cmake_minimum_required(VERSION 3.16)
project(greenhouse_mujoco_plugins)

# leaf_cut: MuJoCo engine plugin of the greenhouse simulation (pure MuJoCo, no ROS at run time), so that the same library runs in
# Track A (mujoco_ros2_control finds it through the ament index resource "mujoco_plugins") and in Track B (Python:
# mujoco.mj_loadPluginLibrary(<prefix>/lib/greenhouse_mujoco_plugins/mujoco_plugin/libgreenhouse_leaf_cut.so)).
find_package(ament_cmake REQUIRED)
find_package(mujoco_vendor REQUIRED)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -O2)

add_library(greenhouse_leaf_cut SHARED src/leaf_cut.cpp)
target_link_libraries(greenhouse_leaf_cut PRIVATE mujoco::mujoco)

install(TARGETS greenhouse_leaf_cut LIBRARY DESTINATION lib/${PROJECT_NAME}/mujoco_plugin)
# soft_joint_publisher: plugin of mujoco_ros2_control's node (Track A only), plant joint positions for the simulated camera
find_package(rclcpp REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(mujoco_ros2_control_plugins REQUIRED)
add_library(greenhouse_soft_joint_publisher SHARED src/soft_joint_publisher.cpp)
target_link_libraries(greenhouse_soft_joint_publisher mujoco::mujoco mujoco_ros2_control_plugins::mujoco_ros2_control_plugins)
ament_target_dependencies(greenhouse_soft_joint_publisher rclcpp pluginlib sensor_msgs realtime_tools)
install(TARGETS greenhouse_soft_joint_publisher LIBRARY DESTINATION lib)
pluginlib_export_plugin_description_file(mujoco_ros2_control_plugins ros2_control_plugins.xml)

ament_index_register_resource(mujoco_plugins CONTENT "lib/${PROJECT_NAME}/mujoco_plugin")
ament_package()
