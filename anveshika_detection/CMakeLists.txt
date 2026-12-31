cmake_minimum_required(VERSION 3.8)
project(anveshika_detection)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(anveshika_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(message_filters REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(detector STATIC src/detector.cpp)
target_include_directories(detector PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(detector Eigen3::Eigen ${OpenCV_LIBS})

add_executable(detection_node src/detection_node.cpp)
target_link_libraries(detection_node detector)
ament_target_dependencies(detection_node
  anveshika_interfaces cv_bridge message_filters rclcpp sensor_msgs tf2_eigen tf2_ros)

install(TARGETS detection_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch params DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_detector test/test_detector.cpp)
  target_link_libraries(test_detector detector)
endif()

ament_package()
