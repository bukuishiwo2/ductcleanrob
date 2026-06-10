cmake_minimum_required(VERSION 3.8)
project(sbus_tcp_process)

# C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)

# Find and dependencies for all node executables
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)
find_package(image2rtsp REQUIRED)
pkg_check_modules(JSONCPP jsoncpp)
set(dependencies "rclcpp" "std_msgs" "geometry_msgs" "obstacle_dect_msgs" "image2rtsp")

# Generate the interfaces
find_package(rosidl_default_generators REQUIRED)
set(msg_files
  "msg/Sbus.msg"
  DEPENDENCIES std_msgs
)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)


# sbus_serial_node: include the generated interfaces
add_executable(sbus_serial_node src/sbus_serial_node.cpp src/sbus_serial_driver.cpp)
ament_target_dependencies(sbus_serial_node ${dependencies})
target_link_libraries(sbus_serial_node "${cpp_typesupport_target}")

add_executable(sbus_monitor_node src/sbus_monitor.cpp)
ament_target_dependencies(sbus_monitor_node ${dependencies} )
target_link_libraries(sbus_monitor_node "${cpp_typesupport_target}")

# sbus_cmd_vel_node: include the generated interfaces
add_executable(sbus_cmd_vel_node src/sbus_cmd_vel_node.cpp)
ament_target_dependencies(sbus_cmd_vel_node ${dependencies})
target_link_libraries(sbus_cmd_vel_node "${cpp_typesupport_target}")

# sbus_channel_publisher_node: include the generated interfaces
add_executable(sbus_channel_publisher_node src/sbus_channel_publisher_node.cpp)
ament_target_dependencies(sbus_channel_publisher_node ${dependencies})
target_link_libraries(sbus_channel_publisher_node "${cpp_typesupport_target}")

# robot_control_node: include the generated interfaces
add_executable(robot_control_node src/robot_control_node.cpp src/robot_control.cpp)
ament_target_dependencies(robot_control_node ${dependencies})
target_link_libraries(robot_control_node "${cpp_typesupport_target}")
target_link_libraries(robot_control_node ${JSONCPP_LIBRARIES})
target_include_directories(robot_control_node PRIVATE ${JSONCPP_INCLUDE_DIRS})


# robot_second_control_node: include the generated interfaces
add_executable(robot_second_control src/second_remote_control.cpp)
ament_target_dependencies(robot_second_control ${dependencies})
target_link_libraries(robot_second_control ${JSONCPP_LIBRARIES})
target_include_directories(robot_second_control PRIVATE ${JSONCPP_INCLUDE_DIRS})

# ptz_node: include the generated interfaces
add_executable(ptz_node src/ptz_node.cpp)
ament_target_dependencies(ptz_node ${dependencies})
target_link_libraries(ptz_node "${cpp_typesupport_target}")
target_link_libraries(ptz_node pthread)
# target_link_libraries(robot_control_node wiringPi)


# tcp_data_node: TCP data receiver and JSON validator
add_executable(tcp_data_node src/tcp_data_node.cpp)
ament_target_dependencies(tcp_data_node ${dependencies})
target_link_libraries(tcp_data_node ${JSONCPP_LIBRARIES})
target_include_directories(tcp_data_node PRIVATE ${JSONCPP_INCLUDE_DIRS})

# Separate executable for the calibration
add_executable(sbus_calibrate src/sbus_calibrate.cpp src/sbus_serial_driver.cpp)

# app_alive_check_node: TCP connection monitor
add_executable(app_alive_check_node src/app_alive_check.cpp)
ament_target_dependencies(app_alive_check_node ${dependencies})

# Install executables in lib
install(
	TARGETS sbus_serial_node sbus_cmd_vel_node robot_control_node robot_second_control ptz_node sbus_channel_publisher_node tcp_data_node
	sbus_monitor_node
  app_alive_check_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files.
install(DIRECTORY
  launch config
  DESTINATION share/${PROJECT_NAME}/
)

# Install calibration binary in share
install(
	TARGETS sbus_calibrate
	DESTINATION share/${PROJECT_NAME}
)

ament_package()