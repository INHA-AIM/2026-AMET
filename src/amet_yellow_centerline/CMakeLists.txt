cmake_minimum_required(VERSION 3.8)
project(amet_yellow_centerline)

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
find_package(amet_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core highgui imgcodecs imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(yellow_centerline_core
  src/yellow_centerline.cpp
)
target_include_directories(yellow_centerline_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(yellow_centerline_core ${OpenCV_LIBRARIES})

add_library(yellow_centerline_visualization
  src/yellow_centerline_visualizer.cpp
)
target_include_directories(yellow_centerline_visualization
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(yellow_centerline_visualization ${OpenCV_LIBRARIES})

add_executable(yellow_centerline_node
  src/yellow_centerline_node.cpp
)
target_include_directories(yellow_centerline_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(yellow_centerline_node
  yellow_centerline_core
  yellow_centerline_visualization
  ${OpenCV_LIBRARIES}
)
ament_target_dependencies(yellow_centerline_node
  amet_msgs
  rclcpp
  sensor_msgs
  std_msgs
)

install(
  TARGETS
    yellow_centerline_core
    yellow_centerline_visualization
    yellow_centerline_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_yellow_centerline test/test_yellow_centerline.cpp)
  if(TARGET test_yellow_centerline)
    target_include_directories(test_yellow_centerline PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(
      test_yellow_centerline yellow_centerline_core ${OpenCV_LIBRARIES})
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(yellow_centerline_core yellow_centerline_visualization)
ament_export_dependencies(OpenCV)
ament_package()
