/* Runs the robot's own code for many simulated robots at once, for gpu_env.py. No behaviour of its own. */
#include <math.h>
#include "tarsus/tc_robot.h"
#include "tarsus/tc_msgs.h"

static void give(struct tc_robot *robot, const float *c, uint8_t gait, uint32_t ms)
{
    struct tc_command next = tc_command_velocity(c[0], c[1], c[2]);
    next.height = c[3]; next.rx = c[4]; next.ry = c[5]; next.step_height = c[6]; next.period = c[7]; next.duty = c[8]; next.gait = gait;
    tc_robot_command(robot, TC_ROS, &next, ms);
}

/* sense: per robot 4 samples, 5 ms apart, of accel 3, gyro 3, foot newton 6. command: vx vy wz height rx ry step period duty, for the next 20 ms.
 * seen: rx ry, gyro 3, accel 3, v 3, height, load 6 = 18 numbers */
void batch_twenty(int n, struct tc_robot *robot, struct tc_attitude *att, float *load, uint32_t *ms, const float *sense, const float *command,
                  const uint8_t *gait, float *q, uint8_t *legs, float *seen, uint8_t *mode, uint8_t *refused)
{
    #pragma omp parallel for schedule(static)
    for (int i = 0; i < n; i++) {
        const float *x = sense + 48 * i, *c = command + 9 * i;
        float *o = seen + 18 * i;
        for (int k = 0; k < 4; k++, x += 12) {
            tc_attitude_update(&att[i], 0.005f, x + 3, x);
            for (int f = 0; f < 6; f++) { const float r = 10e3f / fmaxf(x[6 + f], 1e-3f); load[6 * i + f] += 0.3f * (tc_foot_load(r / (r + 10e3f)) - load[6 * i + f]); }
        }
        x -= 12;
        struct tc_inputs in = {.dt = 0.02f, .imu_ok = att[i].started, .servo_ok = true, .battery_ok = true, .battery = 7.9f, .vision_ok = true};
        tc_attitude_tilt(&att[i], &in.rx, &in.ry);
        ms[i] += 20;
        tc_robot_tick(&robot[i], &in, ms[i]);
        refused[i] = robot[i].command_limited || robot[i].gait_rejected;
        mode[i] = robot[i].mode;
        legs[i] = robot[i].outputs_on ? robot[i].legs_on : 0;
        for (int j = 0; j < 18; j++) q[18 * i + j] = robot[i].q[j];
        o[0] = in.rx; o[1] = in.ry;
        for (int j = 0; j < 3; j++) { o[2 + j] = x[3 + j] - att[i].bias[j]; o[5 + j] = x[j]; o[8 + j] = robot[i].gait.v[j]; }
        o[11] = robot[i].gait.height;
        for (int j = 0; j < 6; j++) o[12 + j] = load[6 * i + j];
        give(&robot[i], c, gait[i], ms[i]);
    }
}

void batch_command(int n, struct tc_robot *robot, const float *command, const uint8_t *gait, const uint32_t *ms)
{
    #pragma omp parallel for schedule(static)
    for (int i = 0; i < n; i++) give(&robot[i], command + 9 * i, gait[i], ms[i]);
}
