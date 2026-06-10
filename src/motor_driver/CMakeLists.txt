cmake_minimum_required(VERSION 3.8)
project(motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(can_msgs REQUIRED)
find_package(ros2_socketcan REQUIRED)
find_package(ros2_socketcan_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rcutils REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(serial_driver REQUIRED)
find_package(std_msgs REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)

include_directories(
  include
  ${sensor_msgs_INCLUDE_DIRS}  # 显式包含 sensor_msgs 头文件路径
)
# 添加头文件搜索路径
include_directories(include)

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


# 定义可执行文件列表
set(DEPENDENCIES
  "rclcpp"
  "sensor_msgs"
  "std_msgs"
  "ros2_socketcan_msgs"
  "ros2_socketcan"
  "geometry_msgs"
  "tf2"
  "tf2_ros"
  "nav_msgs"
  "serial_driver"
)

add_executable(RobStrite_Motor src/RobSride_Motor/RobStrite_Motor.cpp src/RobSride_Motor/robstride.cpp)
add_executable(Wheel_Motor_Driver src/M1502E_Motor/Wheel_Motor_Driver.cpp src/M1502E_Motor/wheelmotor.cpp) 
add_executable(can_motor_node src/Can/can.cpp src/Can/can_motor_node.cpp)
add_executable(can_robstride_node src/Can/can.cpp src/Can/can_robstride_node.cpp)
# add_executable(can_motor_dm_node src/Can/can.cpp src/Can/can_motor_dm_node.cpp)
# add_executable(can_acmemach_node src/Can/can.cpp src/Can/can_acmemach_node.cpp)
add_executable(can_battery_node src/Can/can.cpp src/Can/can_battery_node.cpp)
add_executable(diff_drive_controller src/odometry.cpp src/diff_drive_controller.cpp) 
add_executable(M0601C_Motor src/M0601C_Motor/Wheel_Motor_Driver.cpp src/M0601C_Motor/wheelmotor.cpp) 
add_executable(Damiao_Motor src/DM_Motor/damiao.cpp src/DM_Motor/DM_Motor.cpp src/HO7213/motor_Acmemach.cpp) 
# add_executable(Acmemach_motor src/HO7213/Acmemach_motor_node.cpp src/HO7213/motor_Acmemach.cpp) 
add_executable(batter_level_node src/batter_level_driver.cpp) 
# add_executable(test_my_DM src/DM_Motor/DM_Motor.cpp src/DM_Motor/test_my_DM.cpp)

ament_target_dependencies(RobStrite_Motor rclcpp sensor_msgs std_msgs ros2_socketcan ros2_socketcan_msgs)
ament_target_dependencies(Wheel_Motor_Driver rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs geometry_msgs sensor_msgs)
ament_target_dependencies(can_motor_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs sensor_msgs geometry_msgs)
ament_target_dependencies(can_robstride_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs sensor_msgs geometry_msgs)
# ament_target_dependencies(can_motor_dm_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs sensor_msgs geometry_msgs)
# ament_target_dependencies(can_acmemach_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs sensor_msgs geometry_msgs)
ament_target_dependencies(can_battery_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs sensor_msgs geometry_msgs)
ament_target_dependencies(diff_drive_controller rclcpp std_msgs sensor_msgs geometry_msgs sensor_msgs message_filters nav_msgs tf2 tf2_ros std_srvs)
ament_target_dependencies(M0601C_Motor rclcpp std_msgs sensor_msgs geometry_msgs sensor_msgs serial_driver tf2 obstacle_dect_msgs)
ament_target_dependencies(Damiao_Motor rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs geometry_msgs sensor_msgs obstacle_dect_msgs nav_msgs)
# ament_target_dependencies(Acmemach_motor rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs geometry_msgs sensor_msgs)
ament_target_dependencies(batter_level_node rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs geometry_msgs sensor_msgs can_msgs)
# ament_target_dependencies(test_my_DM rclcpp std_msgs ros2_socketcan ros2_socketcan_msgs geometry_msgs sensor_msgs can_msgs)

# 复制launch文件
install(
  DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# Install param files
install(DIRECTORY param/
  DESTINATION share/${PROJECT_NAME}/param
)

install(TARGETS
  RobStrite_Motor
  Wheel_Motor_Driver
  can_motor_node
  # can_motor_dm_node
  # can_acmemach_node
  can_robstride_node
  diff_drive_controller
  M0601C_Motor
  Damiao_Motor
  # Acmemach_motor
  can_battery_node
  batter_level_node
  DESTINATION lib/${PROJECT_NAME})

# 遍历可执行文件列表，添加可执行文件并链接依赖项
foreach(EXECUTABLE ${EXECUTABLES})
  # 添加可执行文件
  add_executable(${EXECUTABLE} src/${EXECUTABLE}.cpp)
  
  # 链接依赖项
  ament_target_dependencies(${EXECUTABLE}
    rclcpp
    ros2_socketcan
    ros2_socketcan_msgs
    sensor_msgs
  )
  
  # 安装可执行文件
  install(TARGETS ${EXECUTABLE}
    DESTINATION lib/${PROJECT_NAME}
  )
endforeach()

# colcon build 

ament_package()
