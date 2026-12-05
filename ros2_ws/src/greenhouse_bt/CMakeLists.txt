cmake_minimum_required(VERSION 3.8)
project(greenhouse_bt)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
option(GREENHOUSE_BT_TSAN "build with ThreadSanitizer (pass rule B11)" OFF)
if(GREENHOUSE_BT_TSAN)
  add_compile_options(-fsanitize=thread -g -O1)
  add_link_options(-fsanitize=thread)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(behaviortree_cpp REQUIRED)   # v4 (4.11.1). NEVER link behaviortree_cpp_v3 into the same binary (both use namespace BT).
find_package(ament_index_cpp REQUIRED)
find_package(greenhouse_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(action_msgs REQUIRED)

set(DEPS rclcpp rclcpp_action behaviortree_cpp ament_index_cpp greenhouse_interfaces std_msgs std_srvs geometry_msgs nav_msgs
  sensor_msgs trajectory_msgs control_msgs moveit_msgs action_msgs)

add_library(greenhouse_bt_nodes
  src/arm_ownership.cpp
  src/acm_utils.cpp
  src/bt_context.cpp
  src/nodes_basic.cpp
  src/nodes_perception.cpp
  src/nodes_arm.cpp
  src/scoped_allow_octomap.cpp
  src/executor_setup.cpp)
target_include_directories(greenhouse_bt_nodes PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(greenhouse_bt_nodes ${DEPS})

add_executable(bt_executor src/bt_executor.cpp)
target_link_libraries(bt_executor greenhouse_bt_nodes)
ament_target_dependencies(bt_executor ${DEPS})

install(TARGETS greenhouse_bt_nodes bt_executor
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS bt_executor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY trees config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_library(TINYXML2_LIB tinyxml2)

  # pure logic, no ROS
  ament_add_gtest(test_logic test/test_logic.cpp)
  target_link_libraries(test_logic greenhouse_bt_nodes)
  ament_target_dependencies(test_logic ${DEPS})

  # in-process rclcpp with mocked servers (one shared mock world: test/mock_world.hpp)
  foreach(t test_safety_halt test_arm_nodes test_octomap test_base_operator test_tree)
    ament_add_gtest(${t} test/${t}.cpp TIMEOUT 300 SKIP_LINKING_MAIN_LIBRARIES)   # own main(): rclcpp::init once
    target_link_libraries(${t} greenhouse_bt_nodes)
    ament_target_dependencies(${t} ${DEPS})
    target_compile_definitions(${t} PRIVATE TREE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/trees")
  endforeach()
  target_link_libraries(test_tree ${TINYXML2_LIB})
endif()

ament_package()
