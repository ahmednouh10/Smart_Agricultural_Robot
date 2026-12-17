cmake_minimum_required(VERSION 3.8)
project(greenhouse_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SafetyStatus.msg"
  "msg/CutTarget.msg"
  "srv/NextTarget.srv"
  "srv/Blacklist.srv"
  "srv/RequeueBlacklisted.srv"
  "srv/GetLookPose.srv"
  "srv/RefineCutPoint.srv"
  "srv/CaptureScan.srv"
  "action/InspectWindow.action"
  "action/AlignAtStandoff.action"
  "action/MoveArm.action"
  "action/DriveSegment.action"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
