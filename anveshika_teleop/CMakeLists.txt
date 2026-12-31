cmake_minimum_required(VERSION 3.8)
project(anveshika_teleop)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(anveshika_drive REQUIRED)
find_package(anveshika_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(manual STATIC src/keys.cpp src/driving.cpp)
target_include_directories(manual PUBLIC include)
target_link_libraries(manual PUBLIC anveshika_drive::kinematics Eigen3::Eigen)

add_executable(teleop src/teleop.cpp)
target_link_libraries(teleop manual)
ament_target_dependencies(teleop anveshika_interfaces geometry_msgs rclcpp std_msgs std_srvs)

install(TARGETS teleop DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_teleop test/test_teleop.cpp)
  target_link_libraries(test_teleop manual)
endif()

ament_package()
