# zenoh-pico 1.9.0 as an ESP-IDF component. The source is a git submodule: git submodule update --init
set(Z zenoh-pico/src)
file(GLOB_RECURSE SOURCES ${Z}/api/*.c ${Z}/collections/*.c ${Z}/link/*.c ${Z}/net/*.c ${Z}/protocol/*.c ${Z}/runtime/*.c
     ${Z}/session/*.c ${Z}/transport/*.c ${Z}/utils/*.c ${Z}/system/common/*.c ${Z}/system/espidf/*.c)
idf_component_register(SRCS ${SOURCES} INCLUDE_DIRS . zenoh-pico/include
                       REQUIRES lwip esp_netif esp_event esp_wifi esp_driver_uart esp_timer mbedtls)
target_compile_definitions(${COMPONENT_LIB} PUBLIC ZENOH_ESPIDF ZENOH_GENERIC ZENOH_COMPILER_GCC)
target_compile_options(${COMPONENT_LIB} PRIVATE -Wno-unused-parameter -Wno-maybe-uninitialized -Wno-stringop-truncation)
