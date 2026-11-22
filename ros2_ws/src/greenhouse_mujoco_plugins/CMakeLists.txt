cmake_minimum_required(VERSION 3.16)
project(greenhouse_mujoco_plugins)

# MuJoCo engine plugins of the greenhouse simulation (pure MuJoCo, no ROS at run time), so that the same library runs in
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
ament_index_register_resource(mujoco_plugins CONTENT "lib/${PROJECT_NAME}/mujoco_plugin")
ament_package()
