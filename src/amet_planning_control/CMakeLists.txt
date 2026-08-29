cmake_minimum_required(VERSION 3.8)
project(amet_planning_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(amet_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_library(amet_planning_control_core STATIC
  src/Global/global.cpp
  src/CollisionCheck/collision_check.cpp
  src/Planning/planning.cpp
  src/Planning/path_conditioner.cpp
  src/Planning/path_memory.cpp
  src/Planning/feasible_path_memory.cpp
  src/Planning/directional_recovery.cpp
  src/Planning/corner_inside_blender.cpp
  src/Planning/lane_pick.cpp
  src/Planning/avoidance_latch.cpp
  src/Control/control.cpp
  src/Control/speed_planner.cpp
)
target_compile_features(amet_planning_control_core PUBLIC cxx_std_17)
target_include_directories(amet_planning_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

add_executable(control_node src/main.cpp)
target_compile_features(control_node PUBLIC cxx_std_17)
target_link_libraries(control_node amet_planning_control_core)
ament_target_dependencies(control_node amet_msgs geometry_msgs nav_msgs rclcpp std_msgs)

add_executable(collision_check_probe src/collision_check_probe.cpp)
target_compile_features(collision_check_probe PUBLIC cxx_std_17)
target_link_libraries(collision_check_probe amet_planning_control_core)
ament_target_dependencies(collision_check_probe amet_msgs rclcpp)

add_executable(lane_replay_probe src/lane_replay_probe.cpp)
target_compile_features(lane_replay_probe PUBLIC cxx_std_17)
target_link_libraries(lane_replay_probe amet_planning_control_core)
ament_target_dependencies(lane_replay_probe amet_msgs rclcpp)

install(TARGETS control_node collision_check_probe lane_replay_probe
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY src/CollisionCheck src/Control src/Planning src/Global
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.hpp"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_global test/test_global.cpp)
  target_compile_features(test_global PUBLIC cxx_std_17)
  target_link_libraries(test_global amet_planning_control_core)

  ament_add_gtest(test_control test/test_control.cpp)
  target_compile_features(test_control PUBLIC cxx_std_17)
  target_link_libraries(test_control amet_planning_control_core)

  ament_add_gtest(test_speed_planner test/test_speed_planner.cpp)
  target_compile_features(test_speed_planner PUBLIC cxx_std_17)
  target_link_libraries(test_speed_planner amet_planning_control_core)

  ament_add_gtest(test_planning test/test_planning.cpp)
  target_compile_features(test_planning PUBLIC cxx_std_17)
  target_link_libraries(test_planning amet_planning_control_core)

  ament_add_gtest(test_path_conditioner test/test_path_conditioner.cpp)
  target_compile_features(test_path_conditioner PUBLIC cxx_std_17)
  target_link_libraries(test_path_conditioner amet_planning_control_core)

  ament_add_gtest(test_path_memory test/test_path_memory.cpp)
  target_compile_features(test_path_memory PUBLIC cxx_std_17)
  target_link_libraries(test_path_memory amet_planning_control_core)

  ament_add_gtest(test_feasible_path_memory test/test_feasible_path_memory.cpp)
  target_compile_features(test_feasible_path_memory PUBLIC cxx_std_17)
  target_link_libraries(test_feasible_path_memory amet_planning_control_core)

  ament_add_gtest(test_directional_recovery test/test_directional_recovery.cpp)
  target_compile_features(test_directional_recovery PUBLIC cxx_std_17)
  target_link_libraries(test_directional_recovery amet_planning_control_core)

  ament_add_gtest(test_corner_inside_blender test/test_corner_inside_blender.cpp)
  target_compile_features(test_corner_inside_blender PUBLIC cxx_std_17)
  target_link_libraries(test_corner_inside_blender amet_planning_control_core)

  ament_add_gtest(test_lane_pick test/test_lane_pick.cpp)
  target_compile_features(test_lane_pick PUBLIC cxx_std_17)
  target_link_libraries(test_lane_pick amet_planning_control_core)

  ament_add_gtest(test_avoidance_latch test/test_avoidance_latch.cpp)
  target_compile_features(test_avoidance_latch PUBLIC cxx_std_17)
  target_link_libraries(test_avoidance_latch amet_planning_control_core)

  ament_add_gtest(
    test_collision_check
    test/test_collision_check.cpp
  )
  target_compile_features(test_collision_check PUBLIC cxx_std_17)
  target_link_libraries(
    test_collision_check
    amet_planning_control_core
  )
endif()

ament_package()
