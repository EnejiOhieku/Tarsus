cmake_minimum_required(VERSION 3.10)
project(tarsus_slam)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/odometry scripts/scan DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(slam test/test_slam.py)
endif()

ament_package()
