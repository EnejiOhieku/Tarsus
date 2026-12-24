#include "tarsus/tc_kinematics.h"
#include <math.h>

#define L1 0.030f       /* yaw axis to femur axis, outward */
#define DROP 0.0181f    /* and down from the body frame */
#define L2 0.055f       /* femur axis to knee axis */
#define L3 (0.080f - TC_FOOT_R)
#define EPS 1e-5f       /* rad; keeps poses exactly on a limit legal in single precision */

const struct tc_hip tc_hips[TC_LEGS] = {
    {0.032f, 0.053f, 60 * TC_DEG},   {0.0555f, 0, 0},       {0.032f, -0.053f, -60 * TC_DEG},
    {-0.032f, 0.053f, 120 * TC_DEG}, {-0.0555f, 0, TC_PI}, {-0.032f, -0.053f, -120 * TC_DEG},
};
const float tc_joint_min[3] = {-30 * TC_DEG, -90 * TC_DEG, -60 * TC_DEG};
const float tc_joint_max[3] = {30 * TC_DEG, 90 * TC_DEG, 90 * TC_DEG};

float tc_wrap(float a)
{
    a = fmodf(a + TC_PI, 2 * TC_PI);
    return (a < 0 ? a + 2 * TC_PI : a) - TC_PI;
}

float tc_clamp(float v, float lo, float hi) { return v < lo ? lo : v > hi ? hi : v; }

void tc_approach(float *v, float goal, float step) { *v += tc_clamp(goal - *v, -step, step); }

bool tc_leg_ok(const float q[3])
{
    for (int i = 0; i < 3; i++) {
        if (!(q[i] >= tc_joint_min[i] - EPS && q[i] <= tc_joint_max[i] + EPS)) return false;
    }
    return q[1] + q[2] >= TC_MIN_FEMUR_PLUS_TIBIA - EPS;
}

bool tc_leg_ik(int leg, const float foot[3], float q[3])
{
    const struct tc_hip *hip = &tc_hips[leg];
    float dx = foot[0] - hip->x, dy = foot[1] - hip->y;
    float r = hypotf(dx, dy) - L1, h = foot[2] + DROP;
    float s = (r * r + h * h - L2 * L2 - L3 * L3) / (2 * L2 * L3);
    if (!(fabsf(s) <= 1)) return false;     /* also catches NaN */
    float a[3];
    a[0] = tc_wrap(atan2f(dy, dx) - hip->heading);
    a[2] = asinf(s);
    a[1] = tc_wrap(atan2f(h, r) - atan2f(-L3 * cosf(a[2]), L2 + L3 * s));
    if (!tc_leg_ok(a)) return false;
    for (int i = 0; i < 3; i++) q[i] = tc_clamp(a[i], tc_joint_min[i], tc_joint_max[i]);
    return true;
}

void tc_leg_fk(int leg, const float q[3], float foot[3])
{
    const struct tc_hip *hip = &tc_hips[leg];
    float r = L1 + L2 * cosf(q[1]) + L3 * sinf(q[1] + q[2]);
    foot[0] = hip->x + r * cosf(hip->heading + q[0]);
    foot[1] = hip->y + r * sinf(hip->heading + q[0]);
    foot[2] = -DROP + L2 * sinf(q[1]) - L3 * cosf(q[1] + q[2]);
}
