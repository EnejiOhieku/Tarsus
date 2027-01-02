#include "tarsus/tc_gas.h"
#include <math.h>
#include "tarsus/tc_kinematics.h"

#define SUPPLY 5.0f
#define OPEN_VOLTS 0.04f        /* below this nothing is connected: the load pulls the input to ground */
#define OPEN_TIME 3.0f          /* s */
#define WARM_MIN 60.0f          /* s. The data sheet asks for a day for exact readings; finding a leak needs far less */
#define WARM_MAX 240.0f
#define SETTLED 0.03f           /* share the voltage may change ... */
#define SETTLED_TIME 15.0f      /* ... in this many seconds */
#define CLEANER 20.0f           /* s: the air turned out to be cleaner than thought */
#define DRIFT 3600.0f           /* s: the sensor changes slowly, with temperature and damp */
#define ALARM_TIME 1.0f         /* s */
/* Typical methane curve: resistance = 1 at 1000 ppm, 4.4 in clean air, falling as ppm^-0.347 */
#define CLEAN 4.4f
#define POWER 0.347f

static float curve(float r) { return 1000 * powf(r, -1 / POWER); }

float tc_gas_ppm(float ratio) { return tc_clamp(curve(tc_clamp(ratio, 0.01f, 1) * CLEAN) - curve(CLEAN), 0, TC_GAS_MAX); }

float tc_gas_ratio(float ppm) { return powf((fmaxf(ppm, 0) + curve(CLEAN)) / 1000, -POWER) / CLEAN; }

void tc_gas_update(struct tc_gas *g, const struct tc_gas_config *c, float dt, float volts)
{
    if (!isfinite(volts)) return;
    volts = tc_clamp(volts, 0, SUPPLY);
    g->missing = volts < OPEN_VOLTS ? g->missing + dt : 0;
    if (g->missing >= OPEN_TIME || (g->missing > 0 && g->state == TC_GAS_NO_SENSOR)) {
        *g = (struct tc_gas){.state = TC_GAS_NO_SENSOR, .ratio = NAN, .ppm = NAN, .missing = OPEN_TIME};
        return;
    }
    if (g->state == TC_GAS_NO_SENSOR) *g = (struct tc_gas){.state = TC_GAS_WARMING, .volts = volts, .mark = volts, .ratio = NAN, .ppm = NAN};
    g->volts += (volts - g->volts) * fminf(1, dt / 0.5f);
    g->age += dt;
    const float ohm = TC_GAS_LOAD * (SUPPLY - g->volts) / fmaxf(g->volts, OPEN_VOLTS);
    if (!g->warm) {
        g->mark_age += dt;
        if (g->mark_age >= SETTLED_TIME) {
            const bool settled = fabsf(g->volts - g->mark) < SETTLED * g->mark;
            g->warm = (g->age >= WARM_MIN && settled) || g->age >= WARM_MAX;
            g->mark = g->volts; g->mark_age = 0;
        }
        if (!g->warm) return;
        g->clean = ohm;
        g->state = TC_GAS_CLEAR;
    }
    const float raw = ohm / g->clean;
    g->clean += (ohm - g->clean) * fminf(1, raw > 1 ? dt / CLEANER : raw > 0.85f ? dt / DRIFT : 0);
    g->ratio = ohm / (c->clean > 0 ? c->clean : g->clean);
    g->ppm = tc_gas_ppm(g->ratio);
    const bool on = g->state == TC_GAS_ALARM;
    const bool change = on ? g->ppm < 0.7f * c->alarm : g->ppm > c->alarm;      /* it must fall well below to end */
    g->over = change ? g->over + dt : 0;
    if (g->over >= ALARM_TIME * (on ? 3 : 1)) { g->state = on ? TC_GAS_CLEAR : TC_GAS_ALARM; g->over = 0; }
}
