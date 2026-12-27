cmake_minimum_required(VERSION 3.8)
project(my_arm_moveit_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(moveit_files test/test_moveit_files.py)
endif()

ament_package()
