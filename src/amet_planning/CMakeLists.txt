cmake_minimum_required(VERSION 3.8)
project(amet_planning)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(amet_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_library(amet_planning_core STATIC
  src/CollisionCheck/collision_check.cpp
)

target_compile_features(amet_planning_core PUBLIC cxx_std_17)

target_include_directories(amet_planning_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

add_executable(
  collision_check_node
  src/collision_check_node.cpp
)

target_compile_features(
  collision_check_node
  PUBLIC cxx_std_17
)

target_link_libraries(
  collision_check_node
  amet_planning_core
)

ament_target_dependencies(
  collision_check_node
  amet_msgs
  rclcpp
)

# main.cpp가 만들어진 이후 활성화
# add_executable(planning_node src/main.cpp)
# target_compile_features(planning_node PUBLIC cxx_std_17)
# target_link_libraries(planning_node amet_planning_core)
# ament_target_dependencies(
#   planning_node
#   amet_msgs
#   geometry_msgs
#   rclcpp
# )

install(
  TARGETS amet_planning_core
  ARCHIVE DESTINATION lib
)

install(
  TARGETS collision_check_node
  DESTINATION lib/${PROJECT_NAME}
)

# planning_node 생성 이후 활성화
# install(
#   TARGETS planning_node
#   DESTINATION lib/${PROJECT_NAME}
# )

install(
  DIRECTORY src/CollisionCheck
  DESTINATION include/${PROJECT_NAME}
  FILES_MATCHING PATTERN "*.hpp"
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(
    test_collision_check
    test/test_collision_check.cpp
  )

  target_compile_features(test_collision_check PUBLIC cxx_std_17)
  target_link_libraries(test_collision_check amet_planning_core)
endif()

ament_package()