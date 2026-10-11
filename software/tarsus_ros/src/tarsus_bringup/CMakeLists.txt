cmake_minimum_required(VERSION 3.8)
project(tarsus_bringup)

find_package(ament_cmake REQUIRED)

# Install launch files
install(
  DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

# Install config files (add when available)
# install(
#   DIRECTORY config
#   DESTINATION share/${PROJECT_NAME}/
# )

ament_package()
