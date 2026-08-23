cmake_minimum_required(VERSION 3.8)
project(amet_lidar_perception)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(amet_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

add_library(amet_lidar_core STATIC
  src/geometry.cpp
  src/clustering.cpp
  src/obstacle_detector.cpp
)
target_compile_features(amet_lidar_core PUBLIC cxx_std_17)
target_include_directories(amet_lidar_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(lidar_obstacle_node src/lidar_obstacle_node.cpp)
target_compile_features(lidar_obstacle_node PUBLIC cxx_std_17)
target_link_libraries(lidar_obstacle_node amet_lidar_core)
ament_target_dependencies(
  lidar_obstacle_node
  amet_msgs
  builtin_interfaces
  geometry_msgs
  rclcpp
  sensor_msgs
  std_msgs
  visualization_msgs
)

install(TARGETS amet_lidar_core lidar_obstacle_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_geometry test/test_geometry.cpp)
  target_link_libraries(test_geometry amet_lidar_core)
  ament_add_gtest(test_clustering test/test_clustering.cpp)
  target_link_libraries(test_clustering amet_lidar_core)
  ament_add_gtest(test_obstacle_detector test/test_obstacle_detector.cpp)
  target_link_libraries(test_obstacle_detector amet_lidar_core)
  ament_add_gtest(test_obstacle_hold test/test_obstacle_hold.cpp)
  target_link_libraries(test_obstacle_hold amet_lidar_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(amet_lidar_core)
ament_package()
