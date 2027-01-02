/* What the parts of the vision firmware share. */
#pragma once
#include <stdatomic.h>
#include <stdbool.h>
#include <stdint.h>
#include "tarsus/tc_gas.h"
#include "tarsus/tc_light.h"
#include "tarsus/tc_obstacle.h"

/* Core 0: Wi-Fi, network, video. Core 1: depth sensor and obstacle, which nothing on the network can delay. */
#define NETWORK_CORE 0
#define SENSOR_CORE 1

extern atomic_bool camera_ok, depth_ok, network_ok;
extern atomic_uchar camera_fps, depth_fps;
extern atomic_uchar gas_state, light_level;      /* enum tc_gas_state; percent */

void settings_start(void);          /* flash, saved parameters */
void settings_save(void);
void console_start(void);
void link_start(void);              /* UART to the main MCU */
void link_send_obstacle(struct tc_obstacle o);
struct tc_posture link_posture(void);           /* how the body stands now. Not known if the main MCU has not said so lately */
void link_send_gas(uint8_t state, float ppm);
void depth_start(void);
void depth_settings_changed(void);
void camera_start(void);
void camera_settings_changed(void);
struct tc_exposure camera_exposure(void);      /* not known while no picture is taken */
void gas_start(void);
void light_start(void);
void network_start(void);
