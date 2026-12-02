cmake_minimum_required(VERSION 3.16)
project(forestpilot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ExplorationTarget.msg"
  "msg/ExplorationFeedback.msg"
  "msg/InputStatus.msg"
  "msg/MissionStatus.msg"
  "msg/NavigationPermission.msg"
  "msg/NavigationStatus.msg"
  "msg/OccupancyGrid3D.msg"
  "msg/OccupancyVoxel.msg"
  "msg/SafetyEvent.msg"
  "msg/SafetyStatus.msg"
  "msg/SafeResponseRequest.msg"
  "msg/TrackedTarget.msg"
  "msg/TrajectoryCandidate.msg"
  "msg/TrajectoryPoint.msg"
  "msg/VehicleState.msg"
  "srv/CheckClearance.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
