cmake_minimum_required(VERSION 3.8)
project(odom_sanitizer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# odom_sanitizer 是 EKF 前置质检节点，只依赖 ROS 2 基础消息和 rclcpp。
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# 输出可执行文件：订阅 raw odom/IMU/cmd_vel，发布改写协方差后的 healthy odom。
add_executable(odom_sanitizer_node src/odom_sanitizer_node.cpp)
ament_target_dependencies(
  odom_sanitizer_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
)

install(TARGETS
  odom_sanitizer_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
