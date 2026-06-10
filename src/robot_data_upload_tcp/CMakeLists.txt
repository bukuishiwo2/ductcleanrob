cmake_minimum_required(VERSION 3.8)
project(robot_data_upload_tcp)


# C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

include_directories(include)



# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(Boost REQUIRED COMPONENTS system thread chrono)
find_package(nlohmann_json REQUIRED)
find_package(obstacle_dect_msgs REQUIRED)
find_package(OpenSSL REQUIRED)



find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Oas.msg"
)

# 创建一个接口目标，以便可执行文件可以依赖它
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(robot_data_upload_tcp_node src/robot_data_upload_tcp_node.cpp
                                          src/robot_data_upload_tcp.cpp
                                          src/TcpClient.cpp)

target_include_directories(robot_data_upload_tcp_node PRIVATE include)

ament_target_dependencies(robot_data_upload_tcp_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  Boost
  nlohmann_json
  obstacle_dect_msgs
)

# 链接到生成的消息接口
target_link_libraries(robot_data_upload_tcp_node "${cpp_typesupport_target}" OpenSSL::Crypto)

install(TARGETS
  robot_data_upload_tcp_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY launch config
    DESTINATION share/${PROJECT_NAME}
)

ament_package()