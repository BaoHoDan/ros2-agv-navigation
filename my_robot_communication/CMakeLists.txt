cmake_minimum_required(VERSION 3.8)
project(my_robot_communication)

# 1. Tìm các dependencies cần thiết
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(open62541 REQUIRED)
find_package(nlohmann_json REQUIRED) # [MỚI] Tìm thư viện nlohmann_json

# 2. Báo cho CMake biết thư mục include ở đâu
include_directories(include)

# ==============================================================================
# TARGET 1: plc_gateway_node
# ==============================================================================
add_executable(plc_gateway_node 
  src/main.cpp
  src/plc_gateway_node.cpp
  src/modbus_backend.cpp
  src/opcua_backend.cpp
)

target_include_directories(plc_gateway_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(plc_gateway_node 
  rclcpp 
  std_msgs
)
target_link_libraries(plc_gateway_node open62541::open62541)

# ==============================================================================
# TARGET 2: udp_node
# ==============================================================================
add_executable(udp_node src/udp_node.cpp)
ament_target_dependencies(udp_node
  rclcpp
  std_msgs
)

# ==============================================================================
# TARGET 3: vda5050_node [MỚI ĐƯỢC THÊM VÀO]
# ==============================================================================
add_executable(vda5050_node src/vda5050_node.cpp)

# Thêm dependencies ROS 2
ament_target_dependencies(vda5050_node
  rclcpp
  std_msgs
)

# Link thư viện nlohmann_json và mosquitto (C và C++)
target_link_libraries(vda5050_node 
  nlohmann_json::nlohmann_json
  mosquitto        # Core MQTT C library
  mosquittopp      # C++ wrapper cho mosquitto
)

# ==============================================================================
# TARGET 4: safety_monitor_node
# ==============================================================================
add_executable(safety_monitor_node src/safety_monitor_node.cpp)
ament_target_dependencies(safety_monitor_node
  rclcpp
  std_msgs
)

target_link_libraries(safety_monitor_node 
  nlohmann_json::nlohmann_json
  mosquitto        
  mosquittopp      
)


# ==============================================================================
# 5. Cài đặt (Install)
# ==============================================================================
install(TARGETS
  plc_gateway_node
  udp_node
  vda5050_node    
  safety_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()