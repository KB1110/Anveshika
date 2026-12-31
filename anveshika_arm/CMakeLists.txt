cmake_minimum_required(VERSION 3.8)
project(anveshika_arm)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(anveshika_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(urdf REQUIRED)

add_library(planner STATIC src/kinematics.cpp src/planner.cpp)
target_include_directories(planner PUBLIC include)
target_link_libraries(planner Eigen3::Eigen)
ament_target_dependencies(planner urdf)

add_executable(arm_node src/arm_node.cpp)
target_link_libraries(arm_node planner)
ament_target_dependencies(arm_node
  anveshika_interfaces geometry_msgs rclcpp rclcpp_action std_msgs std_srvs tf2_eigen tf2_ros)

install(TARGETS arm_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_planner test/test_planner.cpp)
  target_link_libraries(test_planner planner)
endif()

ament_package()
