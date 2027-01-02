/* The robot's behaviour: modes, who may command it, safety limits, and one 50 Hz step from sensors to joint angles.
 * Nothing here knows about hardware, threads or the network. Calls must not overlap. */
#pragma once
#include <stdint.h>
#include "tarsus/tc_emote.h"
#include "tarsus/tc_gait.h"
#include "tarsus/tc_stabilise.h"

#define TC_STEP_MOST 0.050f      /* m, the highest step a command may ask for. The gait checks every foot's whole path against the joint limits, so a body too low for it gets less */

enum tc_mode { TC_DISARMED, TC_SEATED, TC_RISING, TC_STANDING, TC_WALKING, TC_SITTING, TC_FAULT };
enum tc_source { TC_NOBODY, TC_ROS, TC_APP };
enum tc_request { TC_REQ_ARM, TC_REQ_STAND, TC_REQ_SIT, TC_REQ_STOP, TC_REQ_CLEAR_FAULT };
enum tc_stop_reason { TC_STOP_NONE, TC_STOP_REQUEST, TC_STOP_COMMANDS_LOST, TC_STOP_IDLE, TC_STOP_LOW_BATTERY, TC_STOP_TAKEOVER, TC_STOP_FAULT };
enum tc_fault {
    TC_FAULT_TILT = 1, TC_FAULT_SERVO_BUS = 2,                                      /* these two latch FAULT */
    TC_FAULT_IMU = 4, TC_FAULT_BATTERY_LOW = 8, TC_FAULT_BATTERY_CRITICAL = 16, TC_FAULT_VISION = 32,
};

/* Everything a person can configure about motion and safety. See tc_config.c for names, defaults and ranges. */
struct tc_robot_config {
    int32_t gait_type;                              /* enum tc_gait_id */
    float gait_period, gait_duty;                   /* 0: the preset's own */
    float gait_custom_phase[TC_LEGS];
    float step_height;
    float body_height, reach;
    float max_forward, max_sideways, max_turn;      /* m/s, m/s, rad/s */
    float max_tilt_command;                         /* rad */
    float accel, turn_accel, stop_accel;
    struct tc_level_config level;
    float command_timeout, lost_timeout, idle_timeout;      /* s */
    float battery_warn, battery_critical;           /* V */
    float tilt_fault;                               /* rad */
    float obstacle_stop;                            /* m */
    bool require_vision;
    bool gas_buzzer;
};
void tc_robot_config_defaults(struct tc_robot_config *c);

/* A body-level command, CAD frame. NaN in anything but a velocity means "use the parameter". */
struct tc_command {
    float vx, vy, wz;
    float height, rx, ry;
    float step_height, period, duty;        /* step_height up to TC_STEP_MOST */
    float phase[TC_LEGS];
    uint8_t gait;                                   /* enum tc_gait_id */
};
struct tc_command tc_command_velocity(float vx, float vy, float wz);

struct tc_inputs {
    float dt;                                       /* s since the last tick */
    bool imu_ok; float rx, ry;                      /* from tc_attitude_tilt */
    bool battery_ok; float battery;                 /* V, filtered */
    bool servo_ok;                                  /* the last write worked */
    bool vision_ok;                                 /* a fresh obstacle message exists */
    bool obstacle_seen; float obstacle;             /* m */
    bool obstacle_clear;                            /* nothing in the way, and the ground ahead is in sight */
    bool gas_alarm;                                 /* the vision MCU reports gas now */
};

struct tc_robot {
    struct tc_robot_config cfg;
    uint8_t mode, owner, stop_reason;
    uint32_t faults;
    struct tc_gait gait;
    struct tc_level level;
    struct tc_command cmd;
    float q[TC_JOINTS];                             /* angles to send to the servos, rad */
    uint8_t legs_on;                                /* bit per leg; a leg not on gets no pulse */
    bool outputs_on;                                /* false: SERVO_OE high */
    bool buzzer;                                    /* battery warning */
    bool gas_alarm;                                 /* and it should be heard */
    bool command_limited, gait_rejected, forward_blocked;
    uint8_t emote;                                  /* enum tc_emote_id, the one playing */
    /* internal */
    uint8_t emote_next;                             /* waits until the robot stands still and level */
    float emote_time, emote_wait, emote_fade;       /* s, s, 1 playing to 0 gone */
    struct tc_gait_def good_gait;
    float from[TC_JOINTS], to[TC_JOINTS], move;     /* joint move between seated and standing, 0..1 */
    float mode_time, arm_time, warn_time, critical_time, tilt_time, backed, clear_time;
    uint32_t last_command_ms, last_active_ms;
    uint8_t servo_failures;
    bool lost;                                      /* walking, and commands stopped coming: it stands and waits for them */
    bool stand_pending, halted, disarm_after, obstacle_latched, sit_settled;
};

void tc_robot_init(struct tc_robot *r, const struct tc_robot_config *cfg);
/* why receives a short text for the person who asked, never NULL afterwards. */
bool tc_robot_request(struct tc_robot *r, enum tc_source from, enum tc_request what, uint32_t now_ms, const char **why);
/* False if ignored: wrong owner, or a value that is not a number. An ignored command does not keep the robot moving. */
bool tc_robot_command(struct tc_robot *r, enum tc_source from, const struct tc_command *cmd, uint32_t now_ms);
/* Plays an emote once the robot stands still. name is a tc_emote_name; "" ends the one playing. Walking, stop, sit, a new
 * emote, no IMU and an empty battery end it too, always by way of the normal stance. */
bool tc_robot_emote(struct tc_robot *r, enum tc_source from, const char *name, size_t n, uint32_t now_ms, const char **why);
/* Results in r->q, legs_on, outputs_on, buzzer. */
void tc_robot_tick(struct tc_robot *r, const struct tc_inputs *in, uint32_t now_ms);
/* Whether the buzzer sounds at this moment: a short beep each second for the battery, four quick ones for gas. */
bool tc_robot_beep(const struct tc_robot *r, uint32_t now_ms);
float tc_robot_height(const struct tc_robot *r);     /* m, the middle of the body above the floor, in every mode. Calculated from the joints asked for */
bool tc_robot_may_save(const struct tc_robot *r);   /* flash writes are safe now */
const char *tc_mode_name(uint8_t mode);
const char *tc_stop_reason_text(uint8_t reason);
