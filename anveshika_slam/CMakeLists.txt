cmake_minimum_required(VERSION 3.8)
project(anveshika_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(depth_to_points src/depth_to_points.cpp)
ament_target_dependencies(depth_to_points rclcpp sensor_msgs)

add_executable(visual_odom_gate src/visual_odom_gate.cpp)
ament_target_dependencies(visual_odom_gate nav_msgs rclcpp)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(
  TARGETS depth_to_points visual_odom_gate
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
