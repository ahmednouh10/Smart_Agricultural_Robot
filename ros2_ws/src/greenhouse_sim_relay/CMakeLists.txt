cmake_minimum_required(VERSION 3.8)
project(greenhouse_sim_relay)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(topic_throttle src/topic_throttle.cpp)
ament_target_dependencies(topic_throttle rclcpp)
install(TARGETS topic_throttle DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_throttle_core test/test_throttle_core.cpp)
endif()

ament_package()
