cmake_minimum_required(VERSION 3.10)
project(tarsus_walk)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/walk DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/brain.py scripts/policy.npz DESTINATION lib/${PROJECT_NAME})      # next to the node, which loads them

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(walk test/test_brain.py)
endif()

ament_package()
