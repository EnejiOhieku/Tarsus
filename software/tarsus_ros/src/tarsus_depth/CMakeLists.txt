cmake_minimum_required(VERSION 3.10)
project(tarsus_depth)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/depth DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(depth test/test_depth.py)
endif()

ament_package()
