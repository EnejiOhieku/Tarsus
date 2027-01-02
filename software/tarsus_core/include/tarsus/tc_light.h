/* The camera light. Automatic: as bright as the camera needs for a good exposure, and off where there is light enough. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

enum tc_light_mode { TC_LIGHT_OFF, TC_LIGHT_ON, TC_LIGHT_AUTO };

/* How hard the camera's own automatic exposure is working. */
struct tc_exposure {
    bool known;
    float time;         /* share of the longest exposure, 0..1 */
    float gain;         /* 1: none */
};

/* The brightness after dt seconds, 0..1. now: the present one. most: the brightness when on, and the most in automatic. */
float tc_light_update(float now, int mode, float most, const struct tc_exposure *e, float dt);
