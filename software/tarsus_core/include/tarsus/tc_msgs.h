/* The ROS 2 messages Tarsus sends and receives. This is the only place that converts between the CAD frame
 * (+Y forward, +X right) and the ROS frame (+X forward, +Y left).
 * Every encoder returns the number of bytes, or 0 if the buffer is too small. */
#pragma once
#include "tarsus/tc_cdr.h"
#include "tarsus/tc_gas.h"
#include "tarsus/tc_robot.h"

struct tc_stamp { int32_t sec; uint32_t nanosec; };

struct tc_telemetry {       /* what the robot knows beyond struct tc_robot */
    float quat[4];          /* w x y z, CAD body to world */
    float gyro[3], accel[3];/* CAD frame */
    float foot[TC_LEGS];    /* 0..1 */
    float battery;          /* V, NaN if unknown */
    bool imu_ok, vision_ok, clock_ok, obstacle_seen, obstacle_clear;
    float obstacle;
    uint32_t servo_errors;
};

extern const char *const tc_joint_names[TC_JOINTS];

size_t tc_msg_joint_state(uint8_t *buf, size_t cap, struct tc_stamp t, const float q[TC_JOINTS]);
size_t tc_msg_imu(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_telemetry *m);
size_t tc_msg_battery(uint8_t *buf, size_t cap, struct tc_stamp t, float volts);
size_t tc_msg_foot_loads(uint8_t *buf, size_t cap, struct tc_stamp t, const float load[TC_LEGS]);
size_t tc_msg_status(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_robot *r, const struct tc_telemetry *m);
size_t tc_msg_gas(uint8_t *buf, size_t cap, struct tc_stamp t, const struct tc_gas *g, float alarm);
size_t tc_msg_float(uint8_t *buf, size_t cap, float v);
/* Only the part before the pixels: send the JPEG or the depth pixels straight after it, uncopied. */
size_t tc_msg_compressed_image_head(uint8_t *buf, size_t cap, struct tc_stamp t, const char *frame, uint32_t jpeg_size);
size_t tc_msg_depth_image_head(uint8_t *buf, size_t cap, struct tc_stamp t, const char *frame, uint32_t rows, uint32_t cols);
size_t tc_msg_trigger_reply(uint8_t *buf, size_t cap, bool success, const char *message);

/* False if the message is broken. Whether its values are sensible is tc_robot_command's decision. */
bool tc_msg_read_twist(const uint8_t *buf, size_t len, struct tc_command *out);
bool tc_msg_read_body_command(const uint8_t *buf, size_t len, struct tc_command *out);

/* The name in an Emote request, inside buf. NULL if broken. The reply is the same as a Trigger's. */
const char *tc_msg_read_emote(const uint8_t *buf, size_t len, size_t *n);

/* Voltage across a foot sensor, as a share of full scale, to load 0..1. Pressing lowers the voltage. */
float tc_foot_load(float share);
