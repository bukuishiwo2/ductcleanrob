cmake_minimum_required(VERSION 3.8)
project(ductcleanrob_arm)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(can_msgs REQUIRED)
find_package(ros2_socketcan REQUIRED)
find_package(ros2_socketcan_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_executable(ductcleanrob_arm_node 
                src/ros2/ductcleanrob_arm_node.cpp 
                src/hardware/canbus_manager.cpp 
                src/hardware/motor_damiao.cpp 
                src/hardware/motor_acmemach.cpp
                src/algorithm/kinematics.cpp
                src/algorithm/safety_monitor.cpp
                src/ros2/ros_communicator.cpp
                src/logic/manual_controller.cpp
                src/logic/auto_controller.cpp
)
target_include_directories(ductcleanrob_arm_node PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_compile_features(ductcleanrob_arm_node PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(ductcleanrob_arm_node rclcpp std_msgs sensor_msgs can_msgs ros2_socketcan ros2_socketcan_msgs nav_msgs obstacle_dect_msgs geometry_msgs)

add_executable(test_canbus src/test_canbus.cpp src/hardware/canbus_manager.cpp)
target_include_directories(test_canbus PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(test_canbus rclcpp can_msgs ros2_socketcan ros2_socketcan_msgs)

add_executable(test_damiao src/test_damiao.cpp src/hardware/canbus_manager.cpp src/hardware/motor_damiao.cpp src/hardware/motor_acmemach.cpp)
target_include_directories(test_damiao PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(test_damiao rclcpp can_msgs ros2_socketcan ros2_socketcan_msgs)

install(TARGETS 
        ductcleanrob_arm_node 
        test_canbus
        test_damiao
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
