cmake_minimum_required(VERSION 3.8)
project(obstacle_dect)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)
find_package(rtabmap_msgs REQUIRED)
find_package(nav2_map_server REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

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

ament_export_dependencies(rosidl_default_runtime)

# ==================== 旧节点（已被新节点替代，暂时保留以备测试） ====================

# laser_warning_node - 已被 obstacle_perception_node 替代
# add_executable(laser_warning_node src/laser_warning_node.cpp)
# ament_target_dependencies(laser_warning_node rclcpp sensor_msgs std_msgs obstacle_dect_msgs)

# obstacle_dect_sides_node - 已被 obstacle_perception_node 替代
# add_executable(obstacle_dect_sides_node src/obstacle_dect_sides_node.cpp)
# ament_target_dependencies(obstacle_dect_sides_node rclcpp sensor_msgs std_msgs obstacle_dect_msgs)

# obstacle_dect_unified_node 原占位项（源文件缺失，已由 obstacle_perception_node 实现）
# add_executable(obstacle_dect_unified_node src/obstacle_dect_unified_node.cpp)
# ament_target_dependencies(obstacle_dect_unified_node rclcpp sensor_msgs std_msgs obstacle_dect_msgs)

# map_obstacle_dect - 已被 map_obstacle_unified 替代（第一阶段重构）
# add_executable(map_obstacle_dect src/map_obstacle_dect.cpp)
# ament_target_dependencies(map_obstacle_dect rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs visualization_msgs obstacle_dect_msgs rtabmap_msgs std_srvs std_msgs)

# map_obstacle_avoiding - 已被 map_obstacle_unified 替代（第一阶段重构）
# add_executable(map_obstacle_avoiding src/map_obstacle_avoiding.cpp)
# ament_target_dependencies(map_obstacle_avoiding rclcpp nav_msgs std_msgs tf2_ros tf2_geometry_msgs geometry_msgs obstacle_dect_msgs)

# ==================== 新节点（第一阶段重构后的节点） ====================

# 第一阶段重构：统一的地图障碍检测与避障决策节点
# 替代了 map_obstacle_dect + map_obstacle_avoiding
add_executable(map_obstacle_unified src/map_obstacle_unified.cpp)
ament_target_dependencies(map_obstacle_unified rclcpp nav_msgs geometry_msgs tf2_ros tf2_geometry_msgs visualization_msgs obstacle_dect_msgs std_msgs)

# SLAM 管理节点：统一管理 RTAB-Map 生命周期
# 从避障节点中分离出来的独立 SLAM 管理
add_executable(slam_manager_node src/slam_manager_node.cpp)
ament_target_dependencies(slam_manager_node rclcpp std_msgs std_srvs obstacle_dect_msgs rtabmap_msgs)

# 自适应里程计置信度节点：动态调整 wheel/VO 协方差，供 EKF 融合
add_executable(adaptive_odometry_node src/adaptive_odometry_node.cpp)
ament_target_dependencies(adaptive_odometry_node rclcpp std_msgs sensor_msgs geometry_msgs nav_msgs rtabmap_msgs tf2)

# ── obstacle_perception_node：统一感知节点 ──
# 替代了 laser_warning_node + obstacle_dect_sides_node
add_executable(obstacle_perception_node src/obstacle_perception_node.cpp)
ament_target_dependencies(obstacle_perception_node rclcpp sensor_msgs std_msgs obstacle_dect_msgs)

# ── branch_detector_node：管道分支识别状态机 ──
# 仅消费 /sidesObsMinDist 的【原始 alpha/perp_dist 数组】+ /wheel_absolute_odom
# 自身完成 动态侧距基线 → 单射线开/合判定 → F/M/R 三档比例 → 状态机
# 输出 /branch/info（BranchInfo），供 driving_control 在阶段 C 订阅
add_executable(branch_detector_node src/branch_detector_node.cpp)
ament_target_dependencies(branch_detector_node rclcpp std_msgs obstacle_dect_msgs)

# ==================== 其他节点（保持不变） ====================

add_executable(save_map src/map_save.cpp)
ament_target_dependencies(save_map rclcpp rclcpp_lifecycle nav2_map_server)

add_executable(nav_commander src/nav_commander.cpp)
ament_target_dependencies(nav_commander rclcpp geometry_msgs std_msgs nav2_msgs rclcpp_action)

# ==================== 安装配置 ====================

install(TARGETS 
  # 旧节点（已注释）
  # laser_warning_node
  # obstacle_dect_sides_node 
  # map_obstacle_dect
  # map_obstacle_avoiding
  
  # 新节点（第一阶段重构）
  map_obstacle_unified
  slam_manager_node
  adaptive_odometry_node
  obstacle_perception_node

  # 分支识别节点（与 perception/avoidance 完全解耦的独立状态机）
  branch_detector_node

  # 其他节点
  save_map
  nav_commander
  
  DESTINATION lib/${PROJECT_NAME})

# 3 install
install(DIRECTORY launch params
  DESTINATION share/${PROJECT_NAME})

ament_package()