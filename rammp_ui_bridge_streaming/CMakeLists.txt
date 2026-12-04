cmake_minimum_required(VERSION 3.8)
project(rammp_ui_bridge_streaming)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(nlohmann_json REQUIRED)
# Decodes the fisheyes' JPEG frames (camera_frames.cpp).
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(rammp_common_interfaces REQUIRED)
find_package(rammp_ui_bridge_interfaces REQUIRED)

include_directories(include)

add_library(rmss_protocol src/rmss_protocol.cpp)
target_include_directories(rmss_protocol PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)

add_library(stream_sender src/stream_sender.cpp)
target_include_directories(stream_sender PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(stream_sender PUBLIC rmss_protocol nlohmann_json::nlohmann_json)

add_library(camera_frames src/camera_frames.cpp)
target_include_directories(camera_frames PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(camera_frames SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_frames PUBLIC stream_sender PRIVATE ${OpenCV_LIBS})

add_executable(camera_stream_node src/camera_stream_node.cpp)
target_link_libraries(camera_stream_node PRIVATE stream_sender camera_frames)
ament_target_dependencies(camera_stream_node PUBLIC
  rclcpp sensor_msgs geometry_msgs tf2 tf2_ros rammp_common_interfaces
  rammp_ui_bridge_interfaces)

install(TARGETS
  rmss_protocol
  stream_sender
  camera_frames
  camera_stream_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_rmss_protocol test/test_rmss_protocol.cpp)
  target_link_libraries(test_rmss_protocol rmss_protocol)
  ament_add_gtest(test_stream_sender test/test_stream_sender.cpp)
  target_link_libraries(test_stream_sender stream_sender)
  ament_add_gtest(test_camera_frames test/test_camera_frames.cpp)
  target_link_libraries(test_camera_frames camera_frames ${OpenCV_LIBS})
  target_include_directories(test_camera_frames SYSTEM PRIVATE ${OpenCV_INCLUDE_DIRS})
endif()

ament_package()
