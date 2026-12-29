cmake_minimum_required(VERSION 3.8)
project(anveshika_slam)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(
  PROGRAMS scripts/depth_to_points.py scripts/visual_odom_gate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
