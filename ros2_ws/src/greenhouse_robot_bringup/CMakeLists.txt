cmake_minimum_required(VERSION 3.8)
project(greenhouse_robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds models
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/live_plot.py scripts/base_scenario.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_real_mode_requests test/test_real_mode_requests.py TIMEOUT 120)
  ament_add_pytest_test(test_real_reconnect test/test_real_reconnect.py TIMEOUT 150)
endif()

ament_package()
