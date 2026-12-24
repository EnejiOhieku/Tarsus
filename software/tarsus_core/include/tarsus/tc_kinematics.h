/* Leg geometry and inverse kinematics. Same numbers and signs as software/tarsus_sim/gait.py.
 * Lengths in m, angles in rad, CAD frame: +Y forward, +X right, +Z up. */
#pragma once
#include <stdbool.h>

#define TC_LEGS 6
#define TC_JOINTS 18
#define TC_PI 3.14159265358979f
#define TC_DEG (TC_PI / 180.0f)
#define TC_FOOT_R 0.00815f              /* the foot is a ball: its centre is the IK target */
#define TC_MIN_FEMUR_PLUS_TIBIA (-60.0f * TC_DEG)

enum tc_leg { TC_RF, TC_RM, TC_RR, TC_LF, TC_LM, TC_LR };

struct tc_hip { float x, y, heading; };
extern const struct tc_hip tc_hips[TC_LEGS];
extern const float tc_joint_min[3], tc_joint_max[3];    /* coxa, femur, tibia */

float tc_wrap(float a);
float tc_clamp(float v, float lo, float hi);
/* Moves *v towards goal by at most step. */
void tc_approach(float *v, float goal, float step);

/* Foot ball centre in the body frame to coxa, femur, tibia. False, with q untouched, if it cannot be reached safely. */
bool tc_leg_ik(int leg, const float foot[3], float q[3]);
void tc_leg_fk(int leg, const float q[3], float foot[3]);
/* True if the three angles respect every limit, the femur + tibia rule included. */
bool tc_leg_ok(const float q[3]);
