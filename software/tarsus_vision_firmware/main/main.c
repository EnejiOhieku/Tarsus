/* Tarsus vision MCU (U8). Passes JPEG and raw depth from the sensors to ROS 2 untouched, and tells the main MCU how far
 * the nearest obstacle is. Reads the gas sensor (GPIO8) and dims the camera light (GPIO42). Pins: docs/hardware.md */
#include "esp_log.h"
#include "vision.h"
#include "vision_node.h"

atomic_bool camera_ok, depth_ok, network_ok;
atomic_uchar camera_fps, depth_fps, gas_state, light_level;

static void on_change(int what)
{
    if (what & VISION_CAMERA_CHANGED) camera_settings_changed();
    if (what & VISION_DEPTH_CHANGED) depth_settings_changed();
    settings_save();
}

void app_main(void)
{
    vision_node_init();
    settings_start();
    vision_on_change = on_change;
    link_start();           /* first: the main MCU needs the obstacle distance most */
    depth_start();
    gas_start();
    network_start();
    camera_start();
    light_start();
    console_start();
    ESP_LOGI("tarsus_vision", "started");
}
