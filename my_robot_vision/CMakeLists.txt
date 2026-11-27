cmake_minimum_required(VERSION 3.8)
project(my_robot_vision)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)

# 1. Node điều khiển Phone Camera
add_executable(phone_camera_control_node src/phone_camera_control_node.cpp)
ament_target_dependencies(phone_camera_control_node 
  rclcpp 
  std_srvs
)

# 2. Node điều khiển Xoay 360 độ quanh người (360 Orbit Controller)
add_executable(person_orbit_360_node src/person_orbit_360_node.cpp)
ament_target_dependencies(person_orbit_360_node
  rclcpp
  geometry_msgs
  nav_msgs
  std_msgs
  std_srvs
  tf2
)

# Cài đặt file thực thi nhị phân
install(TARGETS
  phone_camera_control_node
  person_orbit_360_node
  DESTINATION lib/${PROJECT_NAME}
)

# Cài đặt script python
install(PROGRAMS
  scripts/tri_person_detector_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()


