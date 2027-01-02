idf_component_register(
    SRCS main.c camera.c depth.c gas.c light.c link.c network.c settings.c ros_node.c vision_node.c
    INCLUDE_DIRS .
    REQUIRES tarsus_core zenoh_pico esp32-camera esp_driver_uart esp_driver_ledc esp_adc esp_wifi esp_netif esp_event nvs_flash console esp_timer
)
