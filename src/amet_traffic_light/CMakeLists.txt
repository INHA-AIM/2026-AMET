cmake_minimum_required(VERSION 3.8)
project(amet_traffic_light)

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
find_package(OpenCV REQUIRED COMPONENTS core highgui imgcodecs imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(traffic_light_core src/traffic_light.cpp)
target_include_directories(traffic_light_core
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
    ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(traffic_light_core ${OpenCV_LIBRARIES})

add_executable(traffic_light_node src/traffic_light_node.cpp)
target_include_directories(traffic_light_node PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(traffic_light_node traffic_light_core ${OpenCV_LIBRARIES})
ament_target_dependencies(traffic_light_node rclcpp sensor_msgs std_msgs)

install(
  TARGETS traffic_light_core traffic_light_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_traffic_light test/test_traffic_light.cpp)
  if(TARGET test_traffic_light)
    target_include_directories(test_traffic_light PRIVATE ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(test_traffic_light traffic_light_core ${OpenCV_LIBRARIES})
  endif()
endif()

ament_export_include_directories(include)
ament_export_libraries(traffic_light_core)
ament_export_dependencies(OpenCV)
ament_package()
