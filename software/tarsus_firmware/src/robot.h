/* The running robot: one tc_robot shared by the motion, sensor and network threads. */
#pragma once
#include <zephyr/kernel.h>
#include "tarsus/tc_config.h"
#include "tarsus/tc_gas.h"
#include "tarsus/tc_link.h"
#include "tarsus/tc_msgs.h"

struct servo_cal {              /* one servo */
    int16_t centre_us;          /* pulse at joint angle zero */
    int8_t direction;           /* +1 or -1 */
    uint16_t us_per_90deg;
};
struct calibration {
    struct servo_cal servo[TC_JOINTS];      /* leg order, coxa femur tibia */
    bool servos_done;                       /* arming is refused until then */
    float imu_mount[3][3];
    bool imu_done;                          /* stabilisation stays off until then */
};

struct app {
    struct k_mutex lock;        /* held for microseconds to a few ms, never across a network or flash call */
    struct tc_robot robot;
    struct tc_main_config config, config_backup;
    struct tc_param_table params;
    struct tc_telemetry telemetry;
    struct calibration cal;
    float accel_raw[3];         /* sensor axes, smoothed, for calibration */
    bool params_dirty, cal_dirty, saving;
    int64_t obstacle_ms;        /* uptime of the last obstacle message, 0: never */
    bool link_version_ok;
    int64_t gas_ms;             /* uptime of the last gas message, 0: never */
    uint8_t gas_state;          /* enum tc_gas_state */
    uint16_t gas_ppm;
    uint32_t late_ticks;        /* motion steps that started more than 5 ms late */
    int test_joint;             /* bench test: this joint alone is powered, -1: none */
    float test_angle;
};
extern struct app app;

void robot_start(void);
bool robot_request(enum tc_source from, enum tc_request what, const char **why);
bool robot_emote(enum tc_source from, const char *name, size_t n, const char **why);
bool robot_command(enum tc_source from, const struct tc_command *c);
/* Call with the lock held after a parameter changed. */
void robot_params_changed(void);
bool robot_posture(struct tc_link_message *m);      /* for the vision MCU's obstacle stop. False while the tilt is not known */
void robot_link_message(const struct tc_link_message *m);

void store_load(void);          /* before robot_start */
void store_save_if_needed(void);
void ros_link_start(void);
void vision_link_start(void);
struct tc_stamp now_stamp(void);
