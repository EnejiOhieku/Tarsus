#include "tarsus/tc_light.h"
#include <math.h>
#include "tarsus/tc_kinematics.h"

#define GOAL 1.0f       /* exposure time times gain: the longest exposure without gain */
#define CALM 0.8f       /* stops either side of it in which nothing changes, so the light does not pump */
#define SPEED 0.8f      /* per second and stop, as a share of the present brightness: the same steadiness when dim and when bright */
#define START 0.03f     /* brightness from which it grows */
#define FADE 4.0f       /* per second, when switched by a person */

float tc_light_update(float now, int mode, float most, const struct tc_exposure *e, float dt)
{
    now = isfinite(now) ? now : 0;
    most = tc_clamp(most, 0, 1);
    if (mode != TC_LIGHT_AUTO) {
        const float want = mode == TC_LIGHT_ON ? most : 0;
        return now + tc_clamp(want - now, -FADE * dt, FADE * dt);
    }
    if (!e->known) return tc_clamp(now, 0, most);       /* no picture: nothing to judge by */
    const float stops = log2f(fmaxf(e->time * e->gain, 1e-4f) / GOAL);
    const float off = stops > CALM ? stops - CALM : stops < -CALM ? stops + CALM : 0;
    now += SPEED * tc_clamp(off, -3, 3) * (now + START) * dt;
    return tc_clamp(now, 0, most);
}
