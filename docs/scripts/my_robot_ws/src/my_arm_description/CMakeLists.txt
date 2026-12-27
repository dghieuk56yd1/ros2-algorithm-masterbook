cmake_minimum_required(VERSION 3.8)
project(my_arm_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(arm_model test/test_arm_model.py)
endif()

ament_package()
