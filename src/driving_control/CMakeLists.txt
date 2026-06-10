cmake_minimum_required(VERSION 3.8)
project(driving_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)

include_directories(include)

# 唯一可执行目标：driving_control_node（main + 调度）+ 三模块（纯逻辑，无 main）
add_executable(driving_control_node
  src/driving_control_node.cpp
  src/operation_mode_module.cpp
  src/driving_action_module.cpp 
)
target_include_directories(driving_control_node PUBLIC include)
ament_target_dependencies(driving_control_node
  rclcpp std_msgs geometry_msgs sensor_msgs std_srvs nav_msgs obstacle_dect_msgs tf2)

install(TARGETS driving_control_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
