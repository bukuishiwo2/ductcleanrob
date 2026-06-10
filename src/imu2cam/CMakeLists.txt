cmake_minimum_required(VERSION 3.8)
project(imu2cam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(rclcpp_components REQUIRED)

# ❶ 库名从 imu2cam_node → imu2cam_component（避免与最终可执行文件重名）
add_library(imu2cam_component SHARED src/imu2cam_node.cpp)
target_include_directories(imu2cam_component PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(imu2cam_component
  rclcpp sensor_msgs Eigen3 tf2_eigen rclcpp_components)

# ❷ 注册 component 时同样使用新库名 imu2cam_component
rclcpp_components_register_node(
  imu2cam_component
  PLUGIN "Imu2CamNode"
  EXECUTABLE imu2cam_node)   # 生成的可执行文件仍可叫 imu2cam_node，无冲突

# ❸ 后续 install 与 export 也对应新库名
install(TARGETS imu2cam_component
  EXPORT export_imu2cam_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_export_targets(export_imu2cam_component HAS_LIBRARY_TARGET)
ament_package()