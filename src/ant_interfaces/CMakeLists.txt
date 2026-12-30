cmake_minimum_required(VERSION 3.8)
project(ant_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ItemQuantity.msg"
  "msg/MarkerDetection.msg"
  "msg/MissionState.msg"
  "msg/ObstacleInfo.msg"
  "msg/ZonePeople.msg"
  "msg/FleetPlanRequest.msg"
  "msg/FleetPlan.msg"
  "msg/FleetAck.msg"
  "msg/FleetProgress.msg"
  "msg/TrackCommand.msg"
  "msg/TrackStatus.msg"
  "action/Drive.action"
  "srv/CallRobot.srv"
  "srv/CancelMission.srv"
  "srv/ConfirmEmpty.srv"
  "srv/ConfirmLoad.srv"
  "srv/ConfirmReceipt.srv"
  "srv/ConfirmUnload.srv"
  "srv/ConfirmZone.srv"
  "srv/HoldDeparture.srv"
  "srv/ResumeMission.srv"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
