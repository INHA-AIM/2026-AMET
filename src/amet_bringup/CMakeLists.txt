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
# road Sem 모델을 share 로 복사해 launch 기본값이 항상 풀리게 한다.
# config 를 아래에서 같은 방식으로 설치하고 있고, 이렇게 해야 --symlink-install
# 여부와 실행 위치에 상관없이 FindPackageShare 로 찾을 수 있다.
install(
  DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}/../../models/road_segmentation/"
  DESTINATION share/${PROJECT_NAME}/models/road_segmentation
)
# Keep simulation labels, routes and historical parameters out of the ROS install.
set(AMET_CONFIG "${CMAKE_CURRENT_SOURCE_DIR}/../../config")
install(FILES "${AMET_CONFIG}/system.yaml" DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY "${AMET_CONFIG}/vehicle" "${AMET_CONFIG}/mock"
  DESTINATION share/${PROJECT_NAME}/config)

ament_package()
