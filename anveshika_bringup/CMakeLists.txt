cmake_minimum_required(VERSION 3.8)
project(anveshika_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(imu_orientation_noise src/imu_orientation_noise.cpp)
target_link_libraries(imu_orientation_noise Eigen3::Eigen)
ament_target_dependencies(imu_orientation_noise rclcpp sensor_msgs)

install(
  DIRECTORY launch rviz params worlds
  DESTINATION share/${PROJECT_NAME}/
)

install(
  TARGETS imu_orientation_noise
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
