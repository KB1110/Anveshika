cmake_minimum_required(VERSION 3.8)
project(anveshika_hardware)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

include_directories(include)

add_executable(stm32_node src/stm32_node.cpp src/serial_port.cpp)
target_link_libraries(stm32_node Eigen3::Eigen)
ament_target_dependencies(stm32_node diagnostic_msgs rclcpp sensor_msgs std_msgs)

# For trying things out without the rover
add_executable(fake_stm32 src/fake_stm32.cpp)

install(TARGETS stm32_node fake_stm32 DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# The firmware is built with PlatformIO, see README.md

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_control test/test_arm_control.cpp)
  ament_add_gtest(test_protocol test/test_protocol.cpp)
  ament_add_gtest(test_wheel_control test/test_wheel_control.cpp)
  ament_add_gtest(test_stm32_clock test/test_stm32_clock.cpp)
endif()

ament_package()
