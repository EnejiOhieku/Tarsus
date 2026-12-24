/* The board, as the rest of the firmware sees it. board_tarsus.c is the real one, board_native.c a simulated one. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "tarsus/tc_kinematics.h"

/* Servos stay off from reset (a pull-up holds SERVO_OE high) until board_servos with on = true. */
int board_init(void);

/* Sends 18 pulses in microseconds; 0 means no pulse. on = false switches every output off at once.
 * Returns false if the bus failed. */
bool board_servos(bool on, const uint16_t pulse_us[TC_JOINTS]);

/* Sensor axes, m/s2 and rad/s. */
bool board_imu(float accel[3], float gyro[3]);
bool board_battery(float *volts);
bool board_feet(float share[TC_LEGS]);    /* voltage across each sensor, share of full scale */
void board_buzzer(bool on);
void board_led(bool on);
void board_watchdog_start(void);          /* 200 ms */
void board_watchdog_feed(void);
void board_watchdog_pause(bool pause);     /* only while the servos are off */
void board_network_start(void);
bool board_network_up(void);
bool board_gateway(char *out, int size);  /* the Wi-Fi router's address as text */
