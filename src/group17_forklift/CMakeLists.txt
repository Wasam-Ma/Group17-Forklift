cmake_minimum_required(VERSION 3.16)
project(group17_forklift)
find_package(ament_cmake REQUIRED)
install(DIRECTORY meshes config launch tools rviz urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS tools/drive.py tools/lift.py tools/smoke_test.py tools/aruco_node.py tools/survey_landmarks.py
  tools/alignment_test.py tools/pickup_verifier.py tools/lift_completion.py
  DESTINATION lib/${PROJECT_NAME}
  PERMISSIONS OWNER_READ OWNER_WRITE OWNER_EXECUTE GROUP_READ GROUP_EXECUTE WORLD_READ WORLD_EXECUTE)
install(FILES tools/vision_core.py tools/upright_marker.py tools/lift_completion_core.py DESTINATION lib/${PROJECT_NAME})
ament_package()
