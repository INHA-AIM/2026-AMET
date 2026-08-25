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
find_package(visualization_msgs REQUIRED)

add_library(amet_planning_control_core STATIC
  src/Global/global.cpp
  src/CollisionCheck/collision_check.cpp
  src/Planning/planning.cpp
  src/Control/control.cpp
  src/Corridor/corridor.cpp
)
target_compile_features(amet_planning_control_core PUBLIC cxx_std_17)
target_include_directories(amet_planning_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

add_executable(control_node src/main.cpp)
target_compile_features(control_node PUBLIC cxx_std_17)
target_link_libraries(control_node amet_planning_control_core)
ament_target_dependencies(control_node amet_msgs geometry_msgs nav_msgs rclcpp visualization_msgs)

add_executable(collision_check_probe src/collision_check_probe.cpp)
target_compile_features(collision_check_probe PUBLIC cxx_std_17)
target_link_libraries(collision_check_probe amet_planning_control_core)
ament_target_dependencies(collision_check_probe amet_msgs rclcpp)

add_executable(corridor_shadow_node src/corridor_shadow_node.cpp)
target_compile_features(corridor_shadow_node PUBLIC cxx_std_17)
target_link_libraries(corridor_shadow_node amet_planning_control_core)
ament_target_dependencies(corridor_shadow_node amet_msgs geometry_msgs nav_msgs rclcpp std_msgs)

install(TARGETS control_node collision_check_probe corridor_shadow_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY src/CollisionCheck src/Control src/Planning src/Global src/Corridor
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

  ament_add_gtest(test_planning test/test_planning.cpp)
  target_compile_features(test_planning PUBLIC cxx_std_17)
  target_link_libraries(test_planning amet_planning_control_core)

  ament_add_gtest(test_corridor test/test_corridor.cpp)
  target_compile_features(test_corridor PUBLIC cxx_std_17)
  target_link_libraries(test_corridor amet_planning_control_core)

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
