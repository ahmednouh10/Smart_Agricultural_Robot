cmake_minimum_required(VERSION 3.8)
project(greenhouse_robot_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes launch rviz config
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  # xacro -> check_urdf for every sim_mode
  find_program(XACRO_EXE xacro)
  find_program(CHECK_URDF_EXE check_urdf)
  if(XACRO_EXE AND CHECK_URDF_EXE)
    foreach(mode mock gazebo gazebo_effort real)
      add_test(NAME check_urdf_${mode}
        COMMAND sh -c "${XACRO_EXE} ${CMAKE_CURRENT_SOURCE_DIR}/urdf/greenhouse_robot.urdf.xacro sim_mode:=${mode} controllers_file:=/dev/null > ${CMAKE_CURRENT_BINARY_DIR}/robot_${mode}.urdf && ${CHECK_URDF_EXE} ${CMAKE_CURRENT_BINARY_DIR}/robot_${mode}.urdf")
      set_tests_properties(check_urdf_${mode} PROPERTIES
        ENVIRONMENT "AMENT_PREFIX_PATH=${CMAKE_INSTALL_PREFIX}:$ENV{AMENT_PREFIX_PATH}")
    endforeach()
  endif()
endif()

ament_package()
