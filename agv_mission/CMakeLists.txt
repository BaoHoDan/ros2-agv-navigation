cmake_minimum_required(VERSION 3.8)
project(agv_mission)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

add_executable(agv src/agv.cpp)
target_include_directories(agv PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(agv rclcpp rclcpp_action std_msgs geometry_msgs nav_msgs sensor_msgs nav2_msgs
  lifecycle_msgs visualization_msgs vision_msgs tf2 tf2_ros)

install(TARGETS agv DESTINATION lib/${PROJECT_NAME})

ament_package()
