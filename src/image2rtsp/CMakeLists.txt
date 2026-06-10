cmake_minimum_required(VERSION 3.5)
project(image2rtsp)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

# Suppress all warnings
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -w")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(PkgConfig REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/RtspConfigParams.msg"
  DEPENDENCIES std_msgs
)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
ament_export_dependencies(rosidl_default_runtime)
find_package(OpenCV REQUIRED)
pkg_check_modules(GST REQUIRED 
  gstreamer-1.0
  gstreamer-app-1.0
  gstreamer-rtsp-server-1.0
)
include_directories(${OpenCV_INCLUDE_DIRS})

file(GLOB SOURCES src/video.cpp)

add_executable(image2rtsp_node src/image2rtsp.cpp ${SOURCES})
set_target_properties(image2rtsp_node PROPERTIES OUTPUT_NAME image2rtsp)
ament_target_dependencies(image2rtsp_node rclcpp sensor_msgs)

include_directories(
  ${GST_INCLUDE_DIRS}
  )
target_link_libraries(image2rtsp_node
  ${GST_LIBRARIES}
  ${OpenCV_LIBS}
  "${cpp_typesupport_target}"
  )

install(TARGETS
  image2rtsp_node
  DESTINATION lib/${PROJECT_NAME}
  )

install(
  DIRECTORY 
  config 
  launch
  DESTINATION share/${PROJECT_NAME}
  )

install(PROGRAMS
  src/v4l2-node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME v4l2_node
)


ament_package()
