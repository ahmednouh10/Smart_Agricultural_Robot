cmake_minimum_required(VERSION 3.8)
project(greenhouse_robot_gazebo)

# Optimised build unless the caller chooses (colcon passes nothing by default, which gives an unoptimised build).
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
find_package(ament_cmake REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(leaf_cut_plugin SHARED src/leaf_cut_plugin.cpp)
target_compile_features(leaf_cut_plugin PUBLIC cxx_std_17)
ament_target_dependencies(leaf_cut_plugin gazebo_dev gazebo_ros rclcpp std_msgs)
install(TARGETS leaf_cut_plugin LIBRARY DESTINATION lib)

ament_package()
