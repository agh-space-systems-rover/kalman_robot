cmake_minimum_required(VERSION 3.8)
project(kalman_foxglove)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY launch config layouts
  DESTINATION share/${PROJECT_NAME}
)

ament_package()