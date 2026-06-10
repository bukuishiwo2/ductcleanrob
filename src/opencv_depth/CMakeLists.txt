cmake_minimum_required(VERSION 3.8)
project(opencv_depth)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(message_filters REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(tf2_sensor_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(PCL REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(image_geometry REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)

include_directories(include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)

add_executable(depth_process src/depth_process.cpp)
ament_target_dependencies(depth_process rclcpp sensor_msgs cv_bridge)
target_link_libraries(depth_process ${OpenCV_LIBS})

add_executable(depression_detector src/depression_detector.cpp)
ament_target_dependencies(depression_detector 
  rclcpp 
  sensor_msgs 
  cv_bridge 
  tf2_ros 
  tf2_sensor_msgs 
  tf2_eigen 
  tf2_geometry_msgs 
  PCL 
  pcl_conversions 
  image_geometry
  visualization_msgs
  obstacle_dect_msgs
  Eigen)
target_link_libraries(depression_detector ${OpenCV_LIBS})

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

install(TARGETS 
  depth_process
  depression_detector
  DESTINATION lib/${PROJECT_NAME})

ament_package()
