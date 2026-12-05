cmake_minimum_required(VERSION 3.8)
project(greenhouse_robot_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  # A5 Phase 2: light launch/parameter tests of the octomap switch (no simulation, no move_group process)
  ament_add_pytest_test(test_octomap_launch test/test_octomap_launch.py TIMEOUT 300)
endif()

ament_package()
