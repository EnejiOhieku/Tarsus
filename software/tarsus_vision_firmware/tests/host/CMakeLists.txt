# The network half of the vision firmware as a Linux program, with made-up pictures.
cmake_minimum_required(VERSION 3.16)
project(vision_host C)
set(CMAKE_C_STANDARD 11)
set(FW ${CMAKE_CURRENT_LIST_DIR}/../..)
set(Z ${FW}/components/zenoh_pico/zenoh-pico/src)
add_subdirectory(${FW}/../tarsus_core core)
file(GLOB_RECURSE ZENOH ${Z}/api/*.c ${Z}/collections/*.c ${Z}/link/*.c ${Z}/net/*.c ${Z}/protocol/*.c ${Z}/runtime/*.c
     ${Z}/session/*.c ${Z}/transport/*.c ${Z}/utils/*.c ${Z}/system/common/*.c ${Z}/system/unix/*.c)
add_executable(vision_host main.c ${FW}/main/ros_node.c ${FW}/main/vision_node.c ${ZENOH})
target_include_directories(vision_host PRIVATE ${FW}/main ${FW}/components/zenoh_pico ${FW}/components/zenoh_pico/zenoh-pico/include)
target_compile_definitions(vision_host PRIVATE ZENOH_LINUX ZENOH_GENERIC _GNU_SOURCE)
target_link_libraries(vision_host tarsus_core pthread m)
