cmake_minimum_required(VERSION 3.8)
project(resq_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/SemanticDetection.msg"
  "msg/SurvivorRecord.msg"
  "msg/LandmarkRecord.msg"
  "msg/RescueClue.msg"
  "msg/BlockedRegion.msg"
  "msg/BlockedRegionArray.msg"
  "msg/MissionEvent.msg"
  "msg/RescueConfirmation.msg"
  "msg/TraversabilityScores.msg"
  "srv/GetSemanticMemory.srv"
  "srv/ResolveClue.srv"
  "srv/ConfirmRescue.srv"
  "srv/UpdateRecordStatus.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs nav_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
