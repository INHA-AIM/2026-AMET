cmake_minimum_required(VERSION 3.8)
project(amet_bringup)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/amet_mock_sensors
  scripts/e2e_probe
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
# The integrated launch resolves the semantic model from the installed package
# so ./run.sh does not depend on the caller's working directory.
install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../models/road_segmentation/"
  DESTINATION share/${PROJECT_NAME}/models/road_segmentation
)
install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../config/"
  DESTINATION share/${PROJECT_NAME}/config
)

ament_package()
