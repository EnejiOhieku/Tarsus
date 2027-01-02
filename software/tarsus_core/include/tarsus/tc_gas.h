/* The MQ-4 gas sensor (methane, natural gas), from the voltage at its output to "how much gas".
 * It is not calibrated: the ppm are estimated from the typical curve of the sensor type. Good for finding where gas comes
 * from. Not a safety instrument. */
#pragma once
#include <stdbool.h>
#include <stdint.h>

#define TC_GAS_LOAD 25.0f       /* kohm, R_GAS1 + R_GAS2 on the main board */
#define TC_GAS_SHARE 0.6f       /* the MCU's pin sees this share of the sensor's output */
#define TC_GAS_MAX 10000.0f     /* ppm, the end of the sensor's range */

enum tc_gas_state { TC_GAS_NO_SENSOR, TC_GAS_WARMING, TC_GAS_CLEAR, TC_GAS_ALARM };

struct tc_gas_config {
    float clean;                /* kohm in clean air. 0: learn it after warming up */
    float alarm;                /* ppm */
};

struct tc_gas {                 /* all zero to begin with */
    uint8_t state;              /* enum tc_gas_state */
    float volts;                /* V at the sensor's output, 0..5, smoothed */
    float ratio;                /* its resistance over that in clean air: 1 in clean air, less with gas. NaN until it is warm */
    float ppm;                  /* methane, a rough estimate, 0..TC_GAS_MAX. NaN until it is warm */
    /* internal */
    bool warm;
    float clean;                /* kohm */
    float age, missing, over;   /* s */
    float mark, mark_age;       /* V, s: to see whether the reading has settled */
};

/* volts: measured at the sensor's output. dt: s since the last reading. */
void tc_gas_update(struct tc_gas *g, const struct tc_gas_config *c, float dt, float volts);
/* The estimate, and the other way round for the simulation. */
float tc_gas_ppm(float ratio);
float tc_gas_ratio(float ppm);
