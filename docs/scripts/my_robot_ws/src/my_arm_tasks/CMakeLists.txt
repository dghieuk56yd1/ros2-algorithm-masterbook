cmake_minimum_required(VERSION 3.8)
project(my_arm_tasks)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(shape_msgs REQUIRED)

add_executable(pick_place src/pick_place.cpp)
target_compile_features(pick_place PUBLIC cxx_std_17)
target_compile_options(pick_place PRIVATE -Wall -Wextra)
target_include_directories(pick_place PRIVATE include)
ament_target_dependencies(pick_place geometry_msgs moveit_msgs moveit_ros_planning_interface rclcpp shape_msgs)

install(TARGETS pick_place DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/wave.py scripts/ik_lab.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm test/test_arm.cpp)
  target_include_directories(test_arm PRIVATE include)
endif()

ament_package()
