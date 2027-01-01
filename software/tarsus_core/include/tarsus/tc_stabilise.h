/* Orientation from the IMU, and body levelling. CAD frame. No magnetometer: yaw drifts and is never used for control. */
#pragma once
#include <stdbool.h>

struct tc_attitude {
    float q[4];             /* w x y z, body to world */
    float bias[3];          /* gyro, rad/s */
    bool started;
    float turn, still, learned;     /* gyro z lately in rad/s, s at rest, s of rest so far */
};
/* gyro in rad/s, accel in m/s2 (about +9.81 on Z at rest). The first call sets the tilt from accel alone.
 * Gravity shows the gyro's error in tilt, but not in heading: that one is learned whenever the robot rests. */
void tc_attitude_update(struct tc_attitude *a, float dt, const float gyro[3], const float accel[3]);
/* Body tilt against gravity, as in tc_motion: rx about +X (front up), ry about +Y (right side down). */
void tc_attitude_tilt(const struct tc_attitude *a, float *rx, float *ry);

/* How the IMU sits on the board, from two still readings of accel: robot flat, then with its front lifted.
 * m turns a sensor vector into the CAD frame: out = m * in. False if the two readings do not differ clearly. */
bool tc_imu_mount(const float flat[3], const float front_up[3], float m[3][3]);

struct tc_level_config { bool enabled; float kp, ki, max_tilt; };
struct tc_level { float irx, iry, rx, ry; };
/* Finds the tilt to add to the legs so that the measured tilt matches the wanted one. hold stops the integral. */
void tc_level_update(struct tc_level *l, const struct tc_level_config *c, float dt, float want_rx, float want_ry, float is_rx, float is_ry, bool hold);
