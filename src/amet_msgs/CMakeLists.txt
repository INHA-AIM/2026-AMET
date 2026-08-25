cmake_minimum_required(VERSION 3.8)
project(amet_msgs)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LanePoint.msg"
  "msg/RoadCorridor.msg"
  "msg/PlanningLaneResult.msg"
  "msg/PerceptionState.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  DEPENDENCIES builtin_interfaces std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
