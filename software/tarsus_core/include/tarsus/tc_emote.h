/* Emotes: short moves on the spot. They are fixed here, so that nobody can send joint angles from outside.
 * The same moves as software/tarsus_sim/emotes.py, where new ones are designed and tried; a test compares the two. */
#pragma once
#include <stddef.h>
#include <stdint.h>
#include "tarsus/tc_kinematics.h"

enum tc_emote_id {
    TC_EMOTE_NONE, TC_EMOTE_HELLO, TC_EMOTE_BOW, TC_EMOTE_WIGGLE, TC_EMOTE_PUSHUPS, TC_EMOTE_THREAT, TC_EMOTE_RIPPLE,
    TC_EMOTE_HULA, TC_EMOTE_TWIST, TC_EMOTE_STOMP, TC_EMOTE_DANCE, TC_EMOTE_COUNT
};
#define TC_EMOTE_HEIGHT 0.066f      /* m, the stance they were made for */

/* One moment of an emote. All zero is the normal stance. */
struct tc_emote_pose {
    float right, forward, up;       /* m, how far the body moves; the feet stay */
    float yaw, pitch, roll;         /* rad: left, front up, right side down */
    float share[TC_LEGS];           /* 0..1, how far the leg goes from standing towards the angles in goal */
    float goal[TC_LEGS][3];         /* rad */
};

const char *tc_emote_name(uint8_t id);                      /* "" for none */
uint8_t tc_emote_find(const char *name, size_t n);          /* TC_EMOTE_NONE if unknown */
float tc_emote_length(uint8_t id);                          /* s */
void tc_emote_at(uint8_t id, float t, struct tc_emote_pose *out);
