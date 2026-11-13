cmake_minimum_required(VERSION 3.8)
project(group17_localisation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/covariance_adapter.py scripts/mapping_handoff.py scripts/mapping_audit.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES scripts/fusion_checks.py scripts/mapping_checks.py DESTINATION lib/${PROJECT_NAME})
ament_package()


