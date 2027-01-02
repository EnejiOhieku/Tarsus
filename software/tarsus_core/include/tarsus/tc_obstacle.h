/* Is something in the way? From one picture of the depth sensor and how the body stands. */
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include "tarsus/tc_a010.h"

enum { TC_POSTURE_MS = 300 };       /* an older posture is not used */

/* How the body stands: tilt as in tc_attitude_tilt (front up, right side down), rad, and m above the floor. */
struct tc_posture { bool known; float rx, ry, height; };

struct tc_obstacle_config {
    int32_t top, bottom, left, right;       /* percent of the picture. top and bottom only count for the nearest rule */
    int32_t min_pixels;                     /* so many must agree, counted at 100 x 100 */
    bool ground;                            /* follow the ground. Off: the nearest rule */
    float step, slope;                      /* m and rad: what the legs can do */
};

/* seen: something is in the way, mm from the sensor. clear: nothing is, and the ground ahead was seen right across.
 * Neither: nothing was found, but it may just be out of sight. */
struct tc_obstacle { bool seen, clear; uint16_t mm; };

/* It follows the ground ahead. What sticks out of it by more than step is in the way, up to the height of the robot, and so is
 * ground that rises faster than slope. It looks 1.6 m ahead. If the posture is not known or makes no sense, the nearest rule
 * decides. Needs 11 KB of stack. */
struct tc_obstacle tc_obstacle_find(const struct tc_obstacle_config *c, const struct tc_a010_frame *f, int unit_mm, const struct tc_posture *p);

/* The nearest rule: whatever is nearest in the region, ground or not. It never says clear.
 * Both leave out the robot's own front legs: closer than 120 mm, only the middle of the picture counts. */
struct tc_obstacle tc_obstacle_nearest(const struct tc_obstacle_config *c, const struct tc_a010_frame *f, int unit_mm);
