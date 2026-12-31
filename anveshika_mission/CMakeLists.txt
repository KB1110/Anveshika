cmake_minimum_required(VERSION 3.8)
project(anveshika_mission)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(anveshika_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(mission STATIC src/mission.cpp src/target.cpp)
target_include_directories(mission PUBLIC include)
target_link_libraries(mission PUBLIC Eigen3::Eigen)

add_executable(mission_node src/mission_node.cpp)
target_link_libraries(mission_node mission)
ament_target_dependencies(mission_node
  anveshika_interfaces geometry_msgs nav_msgs rclcpp rclcpp_action std_msgs std_srvs tf2_eigen
  tf2_ros)

install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission test/test_mission.cpp)
  target_link_libraries(test_mission mission)
endif()

ament_package()
