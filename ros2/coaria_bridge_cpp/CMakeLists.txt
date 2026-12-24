cmake_minimum_required(VERSION 3.8)
project(coaria_bridge_cpp CXX)

# EXPERIMENTAL: C++ ROS front-end of the SIM bridge, opt-in with --frontend cpp.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(coaria_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(coaria_bridge_cpp src/frontend.cpp)
target_link_libraries(coaria_bridge_cpp
  rclcpp::rclcpp
  ${coaria_msgs_TARGETS}
  ${diagnostic_msgs_TARGETS}
  ${rosgraph_msgs_TARGETS}
  ${sensor_msgs_TARGETS})

# measurement tool: lockstep benchmark client in C++ (scripts/bench_ros2_genesis_rtf.py
# --client-impl cpp)
add_executable(coaria_lockstep_client src/lockstep_client.cpp)
target_link_libraries(coaria_lockstep_client rclcpp::rclcpp ${coaria_msgs_TARGETS})

install(TARGETS coaria_bridge_cpp coaria_lockstep_client DESTINATION lib/${PROJECT_NAME})
ament_package()
