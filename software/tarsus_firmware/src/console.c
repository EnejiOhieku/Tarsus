/* Bench commands over USB: calibration and status. Type "tarsus" for help. */
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/shell/shell.h>
#include "robot.h"

static const char *const legs[] = {"rf", "rm", "rr", "lf", "lm", "lr"}, *const parts[] = {"coxa", "femur", "tibia"};

static int joint(const struct shell *sh, char **argv)
{
    for (int l = 0; l < 6; l++) for (int p = 0; p < 3; p++) if (!strcmp(argv[1], legs[l]) && !strcmp(argv[2], parts[p])) return 3 * l + p;
    shell_error(sh, "leg: rf rm rr lf lm lr   joint: coxa femur tibia");
    return -1;
}

static bool number(const char *s, float lo, float hi, float *out)
{
    char *end;
    *out = strtof(s, &end);
    return end != s && !*end && *out >= lo && *out <= hi;
}

static bool disarmed(const struct shell *sh)
{
    if (app.robot.mode == TC_DISARMED) return true;
    shell_error(sh, "only while disarmed");
    return false;
}

static int cmd_status(const struct shell *sh, size_t argc, char **argv)
{
    k_mutex_lock(&app.lock, K_FOREVER);
    const struct tc_robot r = app.robot;
    const struct tc_telemetry t = app.telemetry;
    const uint32_t late = app.late_ticks;
    const bool gas_ms = app.gas_ms != 0;
    const uint8_t gas_state = app.gas_state;
    const uint16_t gas_ppm = app.gas_ppm;
    k_mutex_unlock(&app.lock);
    float rx, ry;
    const struct tc_attitude a = {.q = {t.quat[0], t.quat[1], t.quat[2], t.quat[3]}, .started = t.imu_ok};
    tc_attitude_tilt(&a, &rx, &ry);
    shell_print(sh, "mode %s, owner %d, faults 0x%x, last stop: %s", tc_mode_name(r.mode), r.owner, r.faults, tc_stop_reason_text(r.stop_reason));
    shell_print(sh, "battery %.2f V, front up %.1f deg, right side down %.1f deg", (double)t.battery, (double)(rx / TC_DEG), (double)(ry / TC_DEG));
    shell_print(sh, "feet %.2f %.2f %.2f  %.2f %.2f %.2f", (double)t.foot[0], (double)t.foot[1], (double)t.foot[2], (double)t.foot[3], (double)t.foot[4], (double)t.foot[5]);
    shell_print(sh, "vision %s, obstacle %s %.2f m", t.vision_ok ? "ok" : "silent", t.obstacle_seen ? "at" : t.obstacle_clear ? "none, way clear, last" : "none, last", (double)t.obstacle);
    static const char *const gas[] = {"no sensor", "warming up", "clear", "ALARM"};
    shell_print(sh, "gas %s, about %u ppm", gas_ms && gas_state < 4 ? gas[gas_state] : "unknown", gas_ppm);
    shell_print(sh, "late motion steps %u, servo bus errors %u, held poses %u", late, t.servo_errors, r.gait.ik_errors);
    shell_print(sh, "calibrated: servos %s, IMU %s", app.cal.servos_done ? "yes" : "NO", app.cal.imu_done ? "yes" : "NO");
    return 0;
}

static int cmd_move(const struct shell *sh, size_t argc, char **argv)
{
    int j = joint(sh, argv);
    float deg;
    if (j < 0 || !disarmed(sh)) return -EINVAL;
    if (!number(argv[3], tc_joint_min[j % 3] / TC_DEG, tc_joint_max[j % 3] / TC_DEG, &deg)) { shell_error(sh, "angle is outside this joint's limits"); return -EINVAL; }
    k_mutex_lock(&app.lock, K_FOREVER);
    app.test_joint = j; app.test_angle = deg * TC_DEG;
    k_mutex_unlock(&app.lock);
    shell_print(sh, "only this servo is powered. \"tarsus servo off\" when done");
    return 0;
}

static int cmd_off(const struct shell *sh, size_t argc, char **argv) { app.test_joint = -1; return 0; }

static int cmd_set(const struct shell *sh, size_t argc, char **argv)
{
    int j = joint(sh, argv);
    float centre, span = 1000;
    if (j < 0 || !disarmed(sh)) return -EINVAL;
    int dir = !strcmp(argv[4], "+") ? 1 : !strcmp(argv[4], "-") ? -1 : 0;
    if (!number(argv[3], 900, 2100, &centre) || !dir || (argc > 5 && !number(argv[5], 700, 1300, &span))) { shell_error(sh, "centre 900 to 2100 us, direction + or -, span 700 to 1300 us per 90 deg"); return -EINVAL; }
    k_mutex_lock(&app.lock, K_FOREVER);
    app.cal.servo[j] = (struct servo_cal){(int16_t)centre, (int8_t)dir, (uint16_t)span};
    app.cal_dirty = true;
    k_mutex_unlock(&app.lock);
    return 0;
}

static int cmd_show(const struct shell *sh, size_t argc, char **argv)
{
    for (int j = 0; j < TC_JOINTS; j++) {
        const struct servo_cal *c = &app.cal.servo[j];
        shell_print(sh, "%s %-5s centre %d us  direction %c  %u us per 90 deg", legs[j / 3], parts[j % 3], c->centre_us, c->direction > 0 ? '+' : '-', c->us_per_90deg);
    }
    return 0;
}

static int cmd_done(const struct shell *sh, size_t argc, char **argv)
{
    if (!disarmed(sh)) return -EINVAL;
    app.test_joint = -1; app.cal.servos_done = strcmp(argv[1], "yes") == 0; app.cal_dirty = true;
    shell_print(sh, "servos %s", app.cal.servos_done ? "calibrated: arming is allowed" : "not calibrated: arming is refused");
    return 0;
}

static float flat[3];
static int cmd_flat(const struct shell *sh, size_t argc, char **argv)
{
    memcpy(flat, app.accel_raw, sizeof flat);
    shell_print(sh, "stored. Now lift the front by about 30 deg, hold it still for 3 s and type \"tarsus imu front_up\"");
    return 0;
}

static int cmd_front_up(const struct shell *sh, size_t argc, char **argv)
{
    float m[3][3];
    if (!disarmed(sh)) return -EINVAL;
    if (!tc_imu_mount(flat, app.accel_raw, m)) { shell_error(sh, "the readings do not fit: start again with \"tarsus imu flat\""); return -EINVAL; }
    k_mutex_lock(&app.lock, K_FOREVER);
    memcpy(app.cal.imu_mount, m, sizeof m);
    app.cal.imu_done = true; app.cal_dirty = true;
    k_mutex_unlock(&app.lock);
    shell_print(sh, "stored. Check with \"tarsus status\": lifting the front must raise the first angle, lowering the right side the second");
    return 0;
}

static int cmd_router(const struct shell *sh, size_t argc, char **argv)
{
    const char *at = strcmp(argv[1], "auto") ? argv[1] : "";
    if ((at[0] && !strchr(at, ':')) || strlen(at) >= sizeof app.config.net.router) { shell_error(sh, "give address:port, or auto"); return -EINVAL; }
    k_mutex_lock(&app.lock, K_FOREVER);
    strcpy(app.config.net.router, at);
    app.params_dirty = true;
    k_mutex_unlock(&app.lock);
    shell_print(sh, "used at the next connection: reset, or restart the router");
    return 0;
}

SHELL_STATIC_SUBCMD_SET_CREATE(sub_servo,
    SHELL_CMD_ARG(move, NULL, "<leg> <joint> <deg>: power one servo and hold this joint angle", cmd_move, 4, 0),
    SHELL_CMD_ARG(off, NULL, "end the servo test", cmd_off, 1, 0),
    SHELL_CMD_ARG(set, NULL, "<leg> <joint> <centre us> <+|-> [us per 90 deg]", cmd_set, 5, 1),
    SHELL_CMD_ARG(show, NULL, "calibration of every servo", cmd_show, 1, 0),
    SHELL_CMD_ARG(calibrated, NULL, "<yes|no>: allow or refuse arming", cmd_done, 2, 0), SHELL_SUBCMD_SET_END);
SHELL_STATIC_SUBCMD_SET_CREATE(sub_imu,
    SHELL_CMD_ARG(flat, NULL, "robot flat and still", cmd_flat, 1, 0),
    SHELL_CMD_ARG(front_up, NULL, "front lifted by about 30 deg", cmd_front_up, 1, 0), SHELL_SUBCMD_SET_END);
SHELL_STATIC_SUBCMD_SET_CREATE(sub_tarsus,
    SHELL_CMD(status, NULL, "what the robot is doing", cmd_status),
    SHELL_CMD_ARG(router, NULL, "<address:port | auto>: Zenoh router to join", cmd_router, 2, 0),
    SHELL_CMD(servo, &sub_servo, "servo calibration", NULL),
    SHELL_CMD(imu, &sub_imu, "IMU direction", NULL), SHELL_SUBCMD_SET_END);
SHELL_CMD_REGISTER(tarsus, &sub_tarsus, "Tarsus status and calibration", NULL);
