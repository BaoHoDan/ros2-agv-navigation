cmake_minimum_required(VERSION 3.8)
project(agv_nav_cpp)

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
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(nav_mode_gate src/nav_mode_gate.cpp)
ament_target_dependencies(nav_mode_gate rclcpp std_msgs action_msgs nav_msgs sensor_msgs geometry_msgs tf2 tf2_ros)

add_executable(demo_runner src/demo_runner.cpp)
ament_target_dependencies(demo_runner rclcpp rclcpp_action std_msgs sensor_msgs nav_msgs geometry_msgs
  action_msgs nav2_msgs lifecycle_msgs tf2_ros tf2)
# tên target của yaml-cpp khác nhau giữa các bản (Ubuntu 22.04: yaml-cpp; bản mới: yaml-cpp::yaml-cpp)
if(TARGET yaml-cpp::yaml-cpp)
  target_link_libraries(demo_runner yaml-cpp::yaml-cpp)
elseif(TARGET yaml-cpp)
  target_link_libraries(demo_runner yaml-cpp)
else()
  target_link_libraries(demo_runner ${YAML_CPP_LIBRARIES})
endif()

add_executable(explorer src/explorer.cpp)
ament_target_dependencies(explorer rclcpp rclcpp_action std_msgs nav_msgs geometry_msgs action_msgs nav2_msgs
  lifecycle_msgs visualization_msgs tf2_ros tf2)

install(TARGETS nav_mode_gate demo_runner explorer DESTINATION lib/${PROJECT_NAME})

ament_package()
