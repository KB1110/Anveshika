cmake_minimum_required(VERSION 3.8)
project(anveshika_slam)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(depth_to_points src/depth_to_points.cpp)
ament_target_dependencies(depth_to_points rclcpp sensor_msgs)

add_executable(visual_odom_gate src/visual_odom_gate.cpp)
ament_target_dependencies(visual_odom_gate nav_msgs rclcpp)

add_executable(wheel_slip src/wheel_slip.cpp)
target_link_libraries(wheel_slip Eigen3::Eigen)
ament_target_dependencies(wheel_slip nav_msgs rclcpp std_msgs)

install(
  DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}/
)

install(
  TARGETS depth_to_points visual_odom_gate wheel_slip
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_grip_estimator test/test_grip_estimator.cpp)
  target_link_libraries(test_grip_estimator Eigen3::Eigen)
endif()

ament_package()
