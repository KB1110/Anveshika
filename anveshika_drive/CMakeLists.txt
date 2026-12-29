cmake_minimum_required(VERSION 3.8)
project(anveshika_drive)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(kinematics STATIC src/kinematics.cpp src/safety_stop.cpp)
target_include_directories(kinematics PUBLIC include)
target_link_libraries(kinematics PUBLIC Eigen3::Eigen)

add_executable(drive_node src/drive_node.cpp)
target_link_libraries(drive_node kinematics)
ament_target_dependencies(drive_node
  geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs tf2_eigen tf2_ros)

install(TARGETS drive_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_kinematics test/test_kinematics.cpp)
  target_link_libraries(test_kinematics kinematics)
  ament_add_gtest(test_safety_stop test/test_safety_stop.cpp)
  target_link_libraries(test_safety_stop kinematics)
endif()

ament_package()
