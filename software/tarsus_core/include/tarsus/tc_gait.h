/* Walking. A gait is data: a period, a duty and six phase offsets.
 *
 * Feet are stateful: on the ground a foot only moves with the floor, and in the air it flies from where it
 * is to where the next step starts. So speed, body height and even the gait can change at any moment without
 * a foot target jumping. In steady walking the result equals software/tarsus_sim/gait.py. */
#pragma once
#include <stdint.h>
#include "tarsus/tc_kinematics.h"

enum tc_gait_id { TC_GAIT_DEFAULT, TC_GAIT_TRIPOD, TC_GAIT_RIPPLE, TC_GAIT_WAVE, TC_GAIT_CUSTOM, TC_GAIT_COUNT };

struct tc_gait_def {
    float period;           /* s for one cycle */
    float duty;             /* share of the cycle a foot is on the ground */
    float phase[TC_LEGS];   /* 0..1 */
};
extern const struct tc_gait_def tc_gait_presets[TC_GAIT_COUNT];     /* only TRIPOD, RIPPLE and WAVE are filled */

/* What the body should do. CAD frame: rx tilts about +X (front up), ry about +Y (right side down). */
struct tc_motion {
    float vx, vy, wz;
    float height, rx, ry;
    float step_height;
    struct tc_gait_def gait;
};

struct tc_gait_config {
    float reach;            /* neutral foot distance from the hip's yaw axis */
    float accel, turn_accel, stop_accel;    /* m/s2, rad/s2, m/s2 */
};

struct tc_foot {
    float x, y, lift;       /* on the floor under the body: x, y turn with it, lift is height above the floor */
    float base[2];          /* in the air: where the foot would be had it stayed on the floor */
    float phase;            /* 0..1, advances on the ground only */
    float air, air_total;   /* s since lifting and to landing; fixed at lift-off, so later gait changes cannot make the foot jump */
    float aim[2];           /* foothold; moves only slowly while the foot flies */
    float next_stance;      /* s on the ground this step was planned for */
    bool swing;
};

struct tc_gait {
    struct tc_gait_config cfg;
    struct tc_gait_def def;
    struct tc_foot foot[TC_LEGS];
    float v[3];
    float height, rx, ry, step_height;      /* ramped, levelling included */
    float level_rx, level_ry;               /* asked for by stabilisation, set before each tick */
    float phase;
    float q[TC_JOINTS];                     /* last valid pose */
    bool active;            /* stepping */
    bool limited;           /* the last command was reduced to fit the legs */
    bool pose_held;         /* the body pose could not move further this tick */
    uint32_t ik_errors;     /* ticks where the pose had to be held */
};

/* Three or more feet always down with the body centre well inside them, and a step time the servos and the stop rule allow. */
bool tc_gait_check(const struct tc_gait_def *def, float reach);

/* Can the body stand like this and still lift each foot? */
bool tc_gait_pose_ok(const struct tc_motion *m, float reach);

/* All feet down at their neutral places. False if that pose cannot be reached. */
bool tc_gait_reset(struct tc_gait *g, const struct tc_gait_config *cfg, const struct tc_motion *start);

/* One control step. goal->gait must have passed tc_gait_check. fast_stop uses stop_accel.
 * recentre lets a standing robot step its feet back to neutral. Result in g->q; always inside the joint limits. */
void tc_gait_tick(struct tc_gait *g, float dt, const struct tc_motion *goal, bool fast_stop, bool recentre);

/* The joints for a body moved away from g's stance while the feet stay: right, forward and up in m, then yaw, pitch
 * and roll in rad. False, and q partly written, if a leg cannot reach. */
bool tc_gait_lean(const struct tc_gait *g, const float move[6], float q[TC_JOINTS]);

/* Every foot at its neutral place. */
bool tc_gait_centred(const struct tc_gait *g);

/* Body not moving and all six feet down. */
bool tc_gait_still(const struct tc_gait *g);
int tc_gait_feet_down(const struct tc_gait *g);
/* Distance from the body centre to the edge of the polygon of the feet in mask; negative if outside. */
float tc_support_margin(const float (*xy)[2], unsigned mask);
