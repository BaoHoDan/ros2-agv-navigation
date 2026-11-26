cmake_minimum_required(VERSION 3.8)
project(my_robot_sensors)

# 1. Tìm các dependencies cần thiết
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

# 2. Định nghĩa file thực thi (Executable)
# Tên node là mpu6050_node, file nguồn nằm trong thư mục src/
add_executable(imu_node src/imu_node.cpp)
add_executable(uart_node src/uart_node.cpp)

# 3. Khai báo các thư viện phụ thuộc cho node
ament_target_dependencies(imu_node
  rclcpp
  sensor_msgs
)

ament_target_dependencies(uart_node 
  rclcpp 
  std_msgs
)

# 4. Cài đặt (Install) - Để ROS 2 có thể tìm thấy file chạy sau khi build
install(TARGETS
  imu_node
  uart_node
  DESTINATION lib/${PROJECT_NAME}
)

# 5. Cài đặt thư mục launch hoặc config nếu có (Tùy chọn)
# install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()