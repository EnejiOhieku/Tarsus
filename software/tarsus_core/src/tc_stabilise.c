#include "tarsus/tc_stabilise.h"
#include <math.h>
#include <string.h>
#include "tarsus/tc_kinematics.h"

#define G 9.81f
#define KP 1.0f             /* 1/s, how fast gravity corrects the gyro */
#define KI 0.05f
#define MAX_BIAS 0.1f       /* rad/s */
#define REST 0.03f          /* rad/s, less than this is no movement. Steps shake the robot ten times as much */
#define OUT_RATE (15 * TC_DEG)

static void normalise(float *v, int n)
{
    float s = 0;
    for (int i = 0; i < n; i++) s += v[i] * v[i];
    s = 1 / sqrtf(s);
    for (int i = 0; i < n; i++) v[i] *= s;
}

void tc_attitude_update(struct tc_attitude *a, float dt, const float gyro[3], const float accel[3])
{
    float g[3] = {accel[0], accel[1], accel[2]}, w[3];
    float size = sqrtf(g[0] * g[0] + g[1] * g[1] + g[2] * g[2]);
    if (!isfinite(size) || !isfinite(gyro[0] + gyro[1] + gyro[2])) return;
    if (!a->started) {
        if (size < 1) return;
        normalise(g, 3);
        float q[4] = {1 + g[2], g[1], -g[0], 0};    /* the shortest turn taking measured up to world up */
        if (q[0] < 1e-3f) { q[0] = 0; q[1] = 1; q[2] = 0; }
        normalise(q, 4);
        memset(a, 0, sizeof *a);
        memcpy(a->q, q, sizeof q);
        a->started = true;
        return;
    }
    float *q = a->q, e[3] = {0};
    if (size > 0.7f * G && size < 1.3f * G) {       /* steps shake the robot: skip samples that are not mostly gravity */
        normalise(g, 3);
        float u[3] = {2 * (q[1] * q[3] - q[0] * q[2]), 2 * (q[0] * q[1] + q[2] * q[3]), q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]};
        e[0] = g[1] * u[2] - g[2] * u[1]; e[1] = g[2] * u[0] - g[0] * u[2]; e[2] = g[0] * u[1] - g[1] * u[0];
    }
    for (int i = 0; i < 3; i++) {
        a->bias[i] = tc_clamp(a->bias[i] - KI * e[i] * dt, -MAX_BIAS, MAX_BIAS);
        w[i] = (gyro[i] - a->bias[i] + KP * e[i]) * dt / 2;
    }
    a->turn += (gyro[2] - a->turn) * tc_clamp(dt / 0.25f, 0, 1);
    bool rest = fabsf(gyro[0] - a->bias[0]) < REST && fabsf(gyro[1] - a->bias[1]) < REST && fabsf(gyro[2] - a->turn) < REST && fabsf(a->turn) < MAX_BIAS;
    a->still = rest ? a->still + dt : 0;
    if (a->still > 0.5f) {                          /* the mean of all rest so far, later of the last 5 s */
        a->learned = tc_clamp(a->learned + dt, dt, 5);
        a->bias[2] += (gyro[2] - a->bias[2]) * dt / a->learned;
    }
    float d[4] = {-q[1] * w[0] - q[2] * w[1] - q[3] * w[2], q[0] * w[0] + q[2] * w[2] - q[3] * w[1],
                  q[0] * w[1] - q[1] * w[2] + q[3] * w[0], q[0] * w[2] + q[1] * w[1] - q[2] * w[0]};
    for (int i = 0; i < 4; i++) q[i] += d[i];
    normalise(q, 4);
}

void tc_attitude_tilt(const struct tc_attitude *a, float *rx, float *ry)
{
    const float *q = a->q;
    if (!a->started) { *rx = *ry = 0; return; }
    *rx = asinf(tc_clamp(2 * (q[0] * q[1] + q[2] * q[3]), -1, 1));
    *ry = atan2f(2 * (q[0] * q[2] - q[1] * q[3]), q[0] * q[0] - q[1] * q[1] - q[2] * q[2] + q[3] * q[3]);
}

bool tc_imu_mount(const float flat[3], const float front_up[3], float m[3][3])
{
    float *x = m[0], *y = m[1], *z = m[2], a = 0, b = 0;
    for (int i = 0; i < 3; i++) { a += flat[i] * flat[i]; b += front_up[i] * front_up[i]; }
    if (!(a > 64 && a < 144 && b > 64 && b < 144)) return false;        /* not still, or not a reading in m/s2 */
    memcpy(z, flat, 3 * sizeof *z); normalise(z, 3);
    memcpy(y, front_up, 3 * sizeof *y); normalise(y, 3);
    float d = y[0] * z[0] + y[1] * z[1] + y[2] * z[2];
    if (d > cosf(10 * TC_DEG) || d < 0.3f) return false;
    for (int i = 0; i < 3; i++) y[i] -= d * z[i];       /* front up: "up" gains a part along +Y */
    normalise(y, 3);
    x[0] = y[1] * z[2] - y[2] * z[1]; x[1] = y[2] * z[0] - y[0] * z[2]; x[2] = y[0] * z[1] - y[1] * z[0];
    return true;
}

static void axis(const struct tc_level_config *c, float dt, float e, bool hold, float *i, float *out)
{
    if (!hold) *i = tc_clamp(*i + c->ki * e * dt, -c->max_tilt, c->max_tilt);
    tc_approach(out, tc_clamp(*i + c->kp * e, -c->max_tilt, c->max_tilt), OUT_RATE * dt);
}

void tc_level_update(struct tc_level *l, const struct tc_level_config *c, float dt, float want_rx, float want_ry, float is_rx, float is_ry, bool hold)
{
    if (!c->enabled) {      /* let go gently */
        l->irx = l->iry = 0;
        tc_approach(&l->rx, 0, OUT_RATE * dt);
        tc_approach(&l->ry, 0, OUT_RATE * dt);
        return;
    }
    axis(c, dt, want_rx - is_rx, hold, &l->irx, &l->rx);
    axis(c, dt, want_ry - is_ry, hold, &l->iry, &l->ry);
}
