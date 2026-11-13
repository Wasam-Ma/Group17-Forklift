cmake_minimum_required(VERSION 3.16)
project(group17_forklift)
find_package(ament_cmake REQUIRED)
install(DIRECTORY meshes config launch tools rviz urdf DESTINATION share/${PROJECT_NAME})
# Explicit permissions also force a normal PROGRAMS install under ament's symlink
# installer. Python's ZIP extractor does not preserve executable source-file bits.
install(PROGRAMS tools/drive.py tools/lift.py tools/smoke_test.py tools/aruco_node.py
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
ament_package()
