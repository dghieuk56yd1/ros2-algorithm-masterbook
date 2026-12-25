cmake_minimum_required(VERSION 3.8)
project(my_robot_cpp)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)               # without this line CMake does not optimise
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(safety_gate src/safety_gate.cpp)
ament_target_dependencies(safety_gate rclcpp geometry_msgs sensor_msgs)

install(TARGETS safety_gate DESTINATION lib/${PROJECT_NAME})
ament_package()
