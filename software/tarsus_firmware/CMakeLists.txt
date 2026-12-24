cmake_minimum_required(VERSION 3.20.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(tarsus_firmware VERSION 0.2.0 LANGUAGES C)

# ros_link.c reconnects itself, because the router may have moved.
zephyr_compile_definitions(Z_FEATURE_AUTO_RECONNECT=0)

add_subdirectory(../tarsus_core tarsus_core)
target_sources(app PRIVATE src/main.c src/robot.c src/ros_link.c src/store.c src/console.c)
if(CONFIG_ARCH_POSIX)
    target_sources(app PRIVATE src/board_native.c)
else()
    target_sources(app PRIVATE src/board_tarsus.c src/vision_link.c src/wifi.c)
endif()
