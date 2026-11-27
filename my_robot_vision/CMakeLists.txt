cmake_minimum_required(VERSION 3.8)
project(my_robot_vision)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(apriltag REQUIRED)
find_package(OpenCV REQUIRED)

add_executable(tag_detector_node src/tag_detector_node.cpp)

ament_target_dependencies(tag_detector_node
  rclcpp
  yaml-cpp
  sensor_msgs
  geometry_msgs
  std_msgs
  vision_msgs
  tf2_ros
  tf2_geometry_msgs
)

target_include_directories(tag_detector_node PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

if(TARGET apriltag::apriltag)
  target_link_libraries(tag_detector_node
    apriltag::apriltag
    ${OpenCV_LIBS}
  )
else()
  target_include_directories(tag_detector_node PRIVATE ${apriltag_INCLUDE_DIRS})
  target_link_libraries(tag_detector_node
    ${apriltag_LIBRARIES}
    ${apriltag_LIBS}
    ${OpenCV_LIBS}
  )
endif()

install(TARGETS
  tag_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()