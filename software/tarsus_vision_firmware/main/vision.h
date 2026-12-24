/* What the parts of the vision firmware share. */
#pragma once
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>

/* Core 0: Wi-Fi, network, video. Core 1: depth sensor and obstacle, which nothing on the network can delay. */
#define NETWORK_CORE 0
#define SENSOR_CORE 1

extern atomic_bool camera_ok, depth_ok, network_ok;
extern atomic_uchar camera_fps, depth_fps;

void settings_start(void);          /* flash, saved parameters */
void settings_save(void);
void console_start(void);
void link_start(void);              /* UART to the main MCU */
void link_send_obstacle(bool seen, uint16_t mm);
void depth_start(void);
void depth_settings_changed(void);
void camera_start(void);
void camera_settings_changed(void);
void network_start(void);
