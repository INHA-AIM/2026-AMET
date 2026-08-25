cmake_minimum_required(VERSION 3.8)
project(amet_won)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core highgui imgcodecs imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ncnn QUIET)

add_library(road_bev_core src/road_bev.cpp)
target_include_directories(road_bev_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(road_bev_core ${OpenCV_LIBRARIES})

add_library(road_bev_visualization src/road_bev_visualizer.cpp)
target_include_directories(road_bev_visualization
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(road_bev_visualization road_bev_core ${OpenCV_LIBRARIES})

if(ncnn_FOUND)
  add_library(road_semantic_ncnn src/road_semantic_ncnn.cpp)
  target_include_directories(road_semantic_ncnn
    PUBLIC
      $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
      $<INSTALL_INTERFACE:include>
      ${OpenCV_INCLUDE_DIRS}
  )
  target_link_libraries(road_semantic_ncnn ncnn ${OpenCV_LIBRARIES})

  add_executable(road_bev_node src/road_bev_node.cpp)
  target_include_directories(road_bev_node PRIVATE ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(
    road_bev_node
    road_bev_core
    road_bev_visualization
    road_semantic_ncnn
    ${OpenCV_LIBRARIES}
  )
  ament_target_dependencies(
    road_bev_node geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs)

  install(
    TARGETS road_semantic_ncnn road_bev_node
    ARCHIVE DESTINATION lib
    LIBRARY DESTINATION lib
    RUNTIME DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(WARNING
    "ncnn C++ library was not found: building BEV core/tests without road_bev_node")
endif()

install(
  TARGETS road_bev_core road_bev_visualization
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_road_bev test/test_road_bev.cpp)
  if(TARGET test_road_bev)
    target_include_directories(test_road_bev PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(test_road_bev road_bev_core ${OpenCV_LIBRARIES})
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(road_bev_core road_bev_visualization)
ament_export_dependencies(OpenCV)
ament_package()
