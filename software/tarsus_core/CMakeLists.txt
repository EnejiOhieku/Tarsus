# The portable core as a library, for ESP-IDF, Zephyr, or a plain host build.
set(TARSUS_CORE_SOURCES src/tc_a010.c src/tc_cdr.c src/tc_config.c src/tc_emote.c src/tc_gait.c src/tc_gas.c src/tc_kinematics.c src/tc_light.c
    src/tc_link.c src/tc_msgs.c src/tc_obstacle.c src/tc_params.c src/tc_robot.c src/tc_ros_types.c src/tc_stabilise.c)
if(ESP_PLATFORM)
    idf_component_register(SRCS ${TARSUS_CORE_SOURCES} INCLUDE_DIRS include)
elseif(COMMAND zephyr_library_named)      # Zephyr: part of the application
    list(TRANSFORM TARSUS_CORE_SOURCES PREPEND ${CMAKE_CURRENT_LIST_DIR}/)
    target_sources(app PRIVATE ${TARSUS_CORE_SOURCES})
    target_include_directories(app PRIVATE include)
else()
    cmake_minimum_required(VERSION 3.16)
    project(tarsus_core C)
    add_library(tarsus_core STATIC ${TARSUS_CORE_SOURCES})
    target_include_directories(tarsus_core PUBLIC include)
    target_link_libraries(tarsus_core PUBLIC m)
    set_target_properties(tarsus_core PROPERTIES C_STANDARD 11)
endif()
