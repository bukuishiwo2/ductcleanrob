# cmake_minimum_required(VERSION 3.8)
# project(ductcleanrob_description)

# if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
#   add_compile_options(-Wall -Wextra -Wpedantic)
# endif()

# # find dependencies
# find_package(ament_cmake REQUIRED)
# find_package(rclcpp REQUIRED)
# find_package(robot_state_publisher REQUIRED)


# # 2. 编译参数
# # 用 C++17 标准 / 打开所有警告
# # set(CMAKE_CXX_STANDARD 17)
# # set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# # uncomment the following section in order to fill in
# # further dependencies manually.
# # find_package(<dependency> REQUIRED)
# install(
#   DIRECTORY urdf meshes launch 
#   DESTINATION share/${PROJECT_NAME}
# )


# if(BUILD_TESTING)
#   find_package(ament_lint_auto REQUIRED)
#   # the following line skips the linter which checks for copyrights
#   # comment the line when a copyright and license is added to all source files
#   set(ament_cmake_copyright_FOUND TRUE)
#   # the following line skips cpplint (only works in a git repo)
#   # comment the line when this package is in a git repo and when
#   # a copyright and license is added to all source files
#   set(ament_cmake_cpplint_FOUND TRUE)
#   ament_lint_auto_find_test_dependencies()
# endif()


# ament_package()



# test 0812 for simulation by rtabmap
cmake_minimum_required(VERSION 3.8)
project(ductcleanrob_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# 2. 编译参数
# 用 C++17 标准 / 打开所有警告
# set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")

# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)
install(
  DIRECTORY config urdf meshes launch
  DESTINATION share/${PROJECT_NAME}
)

# add_library(gazebo_ros_diff_drive SHARED
#   src/gazebo_ros_diff_drive.cpp
# )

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

# 链接依赖库
# ament_target_dependencies(gazebo_ros_diff_drive
#   rclcpp
#   geometry_msgs
#   gazebo_ros
#   sensor_msgs
#   nav_msgs
#   tf2_geometry_msgs
# )

# target_link_libraries(gazebo_ros_diff_drive
#   ${gazebo_LIBRARIES}
# )
#  编译器 到指定的目录 找对应的头文件
# target_include_directories(gazebo_ros_diff_drive PUBLIC
#   $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
#   ${rclcpp_INCLUDE_DIRS}
#   ${geometry_msgs_INCLUDE_DIRS}
#   ${gazebo_ros_INCLUDE_DIRS}
#   ${gazebo_INCLUDE_DIRS}
# )

link_directories(${gazebo_LIBRARY_DIRS})

#  插件so库输出到install目录
# install(TARGETS gazebo_ros_diff_drive
#   LIBRARY DESTINATION lib
# )

ament_package()
