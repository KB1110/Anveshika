cmake_minimum_required(VERSION 3.8)
project(anveshika_navigation)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(anveshika_drive REQUIRED)
find_package(anveshika_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(navigation STATIC
  src/hybrid_astar.cpp src/path_follower.cpp src/planning_map.cpp)
target_include_directories(navigation PUBLIC include)
target_link_libraries(navigation PUBLIC Eigen3::Eigen anveshika_drive::kinematics)

add_executable(navigator_node src/navigator_node.cpp)
target_link_libraries(navigator_node navigation)
ament_target_dependencies(navigator_node
  anveshika_interfaces geometry_msgs message_filters nav_msgs rclcpp rclcpp_action sensor_msgs
  std_msgs std_srvs tf2_eigen tf2_ros)

install(TARGETS navigator_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_navigation test/test_navigation.cpp)
  target_link_libraries(test_navigation navigation)
endif()

ament_package()
