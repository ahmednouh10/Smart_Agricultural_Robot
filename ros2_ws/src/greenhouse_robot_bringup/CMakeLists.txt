cmake_minimum_required(VERSION 3.8)
project(greenhouse_robot_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch worlds models
  DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/live_plot.py scripts/base_scenario.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
