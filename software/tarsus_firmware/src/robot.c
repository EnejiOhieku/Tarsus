/* Motion at 50 Hz and sensors at 200 Hz. Only the motion thread writes to the servos. */
#include <math.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include "board.h"
#include "robot.h"

LOG_MODULE_REGISTER(robot);

#define TICK_MS 20
#define SENSOR_MS 5

struct app app;

static uint16_t pulse(int joint, float angle)
{
    const struct servo_cal *c = &app.cal.servo[joint];
    float us = c->centre_us + c->direction * angle * (c->us_per_90deg / (TC_PI / 2));
    return (uint16_t)tc_clamp(us, 500, 2500);
}

static void motion_thread(void *a, void *b, void *c)
{
    struct k_timer timer;
    k_timer_init(&timer, NULL, NULL);
    k_timer_start(&timer, K_MSEC(TICK_MS), K_MSEC(TICK_MS));
    board_watchdog_start();
    bool servo_ok = true;
    int64_t last = k_uptime_get(), due = last;
    while (true) {
        k_timer_status_sync(&timer);
        const int64_t now = k_uptime_get();
        due += TICK_MS;
        k_mutex_lock(&app.lock, K_FOREVER);
        if (now - due > 5) { app.late_ticks++; due = now; }
        struct tc_robot *r = &app.robot;
        struct tc_telemetry *t = &app.telemetry;
        t->vision_ok = app.obstacle_ms != 0 && now - app.obstacle_ms < 500 && app.link_version_ok;
        const struct tc_attitude att = {.q = {t->quat[0], t->quat[1], t->quat[2], t->quat[3]}, .started = t->imu_ok};
        struct tc_inputs in = {
            .dt = (now - last) * 1e-3f, .imu_ok = t->imu_ok, .battery_ok = isfinite(t->battery), .battery = t->battery,
            .servo_ok = servo_ok, .vision_ok = t->vision_ok, .obstacle_seen = t->obstacle_seen, .obstacle_clear = t->obstacle_clear, .obstacle = t->obstacle,
            .gas_alarm = app.gas_state == TC_GAS_ALARM && now - app.gas_ms < 3000,
        };
        tc_attitude_tilt(&att, &in.rx, &in.ry);
        r->cfg.level.enabled = app.config.robot.level.enabled && app.cal.imu_done;
        tc_robot_tick(r, &in, (uint32_t)now);
        uint16_t us[TC_JOINTS] = {0};
        bool on = r->outputs_on;
        if (r->mode == TC_DISARMED && app.test_joint >= 0) {
            on = true;
            us[app.test_joint] = pulse(app.test_joint, app.test_angle);
        } else {
            app.test_joint = -1;
            for (int i = 0; i < TC_JOINTS; i++) if (r->legs_on >> (i / 3) & 1) us[i] = pulse(i, r->q[i]);
        }
        const bool buzz = tc_robot_beep(r, (uint32_t)now), led = r->mode == TC_FAULT ? now % 200 < 100 : r->mode != TC_DISARMED || now % 2000 < 50;
        k_mutex_unlock(&app.lock);

        servo_ok = board_servos(on, us);
        if (!servo_ok) t->servo_errors++;
        board_buzzer(buzz);
        board_led(led);
        board_watchdog_feed();
        last = now;
    }
}

static void sensor_thread(void *a, void *b, void *c)
{
    struct tc_attitude att = {0};
    float volts = NAN, load[TC_LEGS] = {0};
    int64_t last = k_uptime_get(), imu_seen = 0;
    struct k_timer timer;
    k_timer_init(&timer, NULL, NULL);
    k_timer_start(&timer, K_MSEC(SENSOR_MS), K_MSEC(SENSOR_MS));
    for (unsigned n = 0;; n++) {
        k_timer_status_sync(&timer);
        const int64_t now = k_uptime_get();
        const float dt = tc_clamp((now - last) * 1e-3f, 0.001f, 0.05f);
        last = now;
        float acc[3], gyr[3], share[TC_LEGS], v, up[3] = {0}, w[3] = {0};
        const bool imu = board_imu(acc, gyr);
        if (imu) {
            imu_seen = now;
            for (int i = 0; i < 3; i++) for (int k = 0; k < 3; k++) {
                up[i] += app.cal.imu_mount[i][k] * acc[k];
                w[i] += app.cal.imu_mount[i][k] * gyr[k];
            }
            tc_attitude_update(&att, dt, w, up);
        }
        if (board_feet(share)) for (int i = 0; i < TC_LEGS; i++) load[i] += 0.3f * (tc_foot_load(share[i]) - load[i]);
        if (n % 20 == 0) {      /* 10 Hz, smoothed over about half a second */
            if (board_battery(&v)) volts = isfinite(volts) ? volts + 0.2f * (v - volts) : v; else volts = NAN;
        }
        k_mutex_lock(&app.lock, K_FOREVER);
        struct tc_telemetry *t = &app.telemetry;
        t->imu_ok = imu_seen != 0 && now - imu_seen < 100 && att.started;
        if (imu) {
            memcpy(t->quat, att.q, sizeof t->quat);
            memcpy(t->accel, up, sizeof up);
            for (int i = 0; i < 3; i++) {
                t->gyro[i] = w[i] - att.bias[i];
                app.accel_raw[i] += 0.02f * (acc[i] - app.accel_raw[i]);
            }
        }
        memcpy(t->foot, load, sizeof load);
        t->battery = volts;
        k_mutex_unlock(&app.lock);
    }
}

void robot_params_changed(void)
{
    app.robot.cfg = app.config.robot;
    app.params_dirty = true;
}

bool robot_request(enum tc_source from, enum tc_request what, const char **why)
{
    k_mutex_lock(&app.lock, K_FOREVER);
    bool ok = false;
    if (what == TC_REQ_ARM && !app.cal.servos_done) *why = "servos are not calibrated: see the firmware README";
    else if (what == TC_REQ_ARM && app.test_joint >= 0) *why = "a servo test is running";
    else if (what == TC_REQ_ARM && app.saving) *why = "saving settings: try again";
    else ok = tc_robot_request(&app.robot, from, what, k_uptime_get_32(), why);
    k_mutex_unlock(&app.lock);
    LOG_INF("%s asked for %d: %s", from == TC_APP ? "app" : "ROS", what, *why);
    return ok;
}

bool robot_emote(enum tc_source from, const char *name, size_t n, const char **why)
{
    k_mutex_lock(&app.lock, K_FOREVER);
    bool ok = tc_robot_emote(&app.robot, from, name, n, k_uptime_get_32(), why);
    k_mutex_unlock(&app.lock);
    return ok;
}

bool robot_command(enum tc_source from, const struct tc_command *c)
{
    k_mutex_lock(&app.lock, K_FOREVER);
    bool ok = tc_robot_command(&app.robot, from, c, k_uptime_get_32());
    k_mutex_unlock(&app.lock);
    return ok;
}

bool robot_posture(struct tc_link_message *m)
{
    *m = (struct tc_link_message){.type = TC_LINK_POSTURE};
    k_mutex_lock(&app.lock, K_FOREVER);
    const struct tc_telemetry *t = &app.telemetry;
    const struct tc_attitude att = {.q = {t->quat[0], t->quat[1], t->quat[2], t->quat[3]}, .started = t->imu_ok};
    const bool known = t->imu_ok && app.cal.imu_done;       /* before that, which way the IMU sits is a guess */
    tc_attitude_tilt(&att, &m->u.posture.rx, &m->u.posture.ry);
    m->u.posture.height = tc_robot_height(&app.robot);
    k_mutex_unlock(&app.lock);
    return known;
}

void robot_link_message(const struct tc_link_message *m)
{
    k_mutex_lock(&app.lock, K_FOREVER);
    if (m->type == TC_LINK_HELLO) {
        app.link_version_ok = m->u.hello.version == TC_LINK_VERSION;
        if (!app.link_version_ok) LOG_ERR("vision firmware speaks link version %u, this one %u", m->u.hello.version, TC_LINK_VERSION);
    } else if (m->type == TC_LINK_OBSTACLE) {
        app.obstacle_ms = k_uptime_get();
        app.telemetry.obstacle_seen = m->u.obstacle.seen;
        app.telemetry.obstacle_clear = m->u.obstacle.clear;
        app.telemetry.obstacle = m->u.obstacle.mm * 1e-3f;
    } else if (m->type == TC_LINK_GAS) {
        app.gas_ms = k_uptime_get();
        app.gas_state = m->u.gas.state;
        app.gas_ppm = m->u.gas.ppm;
    }
    k_mutex_unlock(&app.lock);
}

K_THREAD_STACK_DEFINE(motion_stack, 4096);
K_THREAD_STACK_DEFINE(sensor_stack, 4096);
static struct k_thread motion_data, sensor_data;

void robot_start(void)
{
    tc_robot_init(&app.robot, &app.config.robot);
    app.telemetry.battery = NAN;
    app.test_joint = -1;
    k_thread_create(&motion_data, motion_stack, K_THREAD_STACK_SIZEOF(motion_stack), motion_thread, NULL, NULL, NULL, 0, 0, K_NO_WAIT);
    k_thread_create(&sensor_data, sensor_stack, K_THREAD_STACK_SIZEOF(sensor_stack), sensor_thread, NULL, NULL, NULL, 1, 0, K_NO_WAIT);
    k_thread_name_set(&motion_data, "motion");
    k_thread_name_set(&sensor_data, "sensors");
}
