cmake_minimum_required(VERSION 3.8)
project(anveshika_terrain)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(terrain_grid STATIC src/terrain_grid.cpp)
target_include_directories(terrain_grid PUBLIC include)
target_link_libraries(terrain_grid PUBLIC Eigen3::Eigen)

add_executable(terrain_node src/terrain_node.cpp)
target_link_libraries(terrain_node terrain_grid)
ament_target_dependencies(terrain_node nav_msgs rclcpp sensor_msgs tf2_eigen tf2_ros)

install(TARGETS terrain_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_terrain_grid test/test_terrain_grid.cpp)
  target_link_libraries(test_terrain_grid terrain_grid)
endif()

ament_package()
