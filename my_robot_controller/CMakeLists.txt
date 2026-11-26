cmake_minimum_required(VERSION 3.8)
project(my_robot_controller)

# 1. Tìm các dependencies (Đã bổ sung Eigen3 và geometry_msgs)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED) # Bắt buộc phải có để chạy EKF

# 2. Khai báo Node EKF Fusion
add_executable(ekf_fusion_node src/ekf_fusion_node.cpp)
add_executable(robot_main_controller src/robot_controller.cpp)
add_executable(scan_filter_node src/scan_filter_node.cpp)

# Liên kết thư viện Eigen3
target_link_libraries(ekf_fusion_node Eigen3::Eigen)

ament_target_dependencies(ekf_fusion_node
  rclcpp
  sensor_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  tf2_ros
  geometry_msgs
)

ament_target_dependencies(robot_main_controller
  rclcpp
  sensor_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
  geometry_msgs
)

ament_target_dependencies(scan_filter_node
  rclcpp
  sensor_msgs
)

# 4. Cài đặt các file thực thi vào thư mục lib để dùng được lệnh 'ros2 run'
install(TARGETS
  ekf_fusion_node
  robot_main_controller
  scan_filter_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()