cmake_minimum_required(VERSION 3.8)
project(group17_localisation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/covariance_adapter.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()
