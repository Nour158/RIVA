cmake_minimum_required(VERSION 3.8)
project(riva_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationStatus.msg"
  "msg/GuidanceCommand.msg"
  "msg/NavigationGoal.msg"
  "msg/NavigationStatus.msg"
  "msg/VisionTarget.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  "msg/MotorRequest.msg"
  "msg/ActuatorCommand.msg"
  "msg/ActuatorStatus.msg"
  "msg/SafetyStatus.msg"
  "msg/MissionState.msg"
  "msg/Telemetry.msg"
  DEPENDENCIES std_msgs geometry_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
