#include "tarsus/tc_config.h"
#include <string.h>

/* Safety entries: the default is the loosest value allowed. Do not widen a range without review. */

static const char *const gaits[] = {"tripod", "ripple", "wave", "custom", NULL};
static const char *const lights[] = {"off", "on", "auto", NULL};
static const char *const sizes[] = {"320x240", "640x480", "800x600", "1024x768", NULL};

#define M(field) offsetof(struct tc_main_config, field)
#define R(field) offsetof(struct tc_main_config, robot.field)
#define V(field) offsetof(struct tc_vision_config, field)
#define REAL(name, at, lo, hi, unit, text) {name, TC_PARAM_DOUBLE, 0, at, lo, hi, unit, NULL, 0, text}
#define WHOLE(name, at, lo, hi, text) {name, TC_PARAM_INT, 0, at, lo, hi, 0, NULL, 0, text}
#define FLAG(name, at, text) {name, TC_PARAM_BOOL, 0, at, 0, 0, 0, NULL, 0, text}
#define CHOICE(name, at, words, first, text) {name, TC_PARAM_STRING, 0, at, 0, 0, 0, words, first, text}
#define NET(at) \
    {"net.router", TC_PARAM_STRING, sizeof(((struct tc_net_config *)0)->router), at(net.router), 0, 0, 0, NULL, 0, "Zenoh router, address:port. Empty: find it. Used at the next connection"}, \
    WHOLE("net.domain", at(net.domain), 0, 232, "ROS_DOMAIN_ID. Used at the next connection"), \
    {"net.sntp", TC_PARAM_STRING, sizeof(((struct tc_net_config *)0)->sntp), at(net.sntp), 0, 0, 0, NULL, 0, "Time server address. Empty: none"}

static const struct tc_param main_params[] = {
    CHOICE("gait.type", R(gait_type), gaits, TC_GAIT_TRIPOD, "Gait used unless a command names one"),
    REAL("gait.period", R(gait_period), 0, 2, 0, "s per cycle. 0: the gait's own"),
    REAL("gait.duty", R(gait_duty), 0, 0.95f, 0, "Share of the cycle a foot is down. 0: the gait's own"),
    {"gait.custom_phase", TC_PARAM_DOUBLE_ARRAY, TC_LEGS, R(gait_custom_phase), 0, 0.9999f, 0, NULL, 0, "Custom gait: start of each leg's cycle, rf rm rr lf lm lr"},
    REAL("gait.step_height", R(step_height), 0.010f, 0.035f, 0, "m"),
    REAL("body.height", R(body_height), 0.050f, 0.100f, 0, "m, body frame above the floor"),
    REAL("body.reach", R(reach), 0.065f, 0.095f, 0, "m, resting foot distance from its hip"),
    REAL("limits.forward", R(max_forward), 0, 0.17f, 0, "m/s"),
    REAL("limits.sideways", R(max_sideways), 0, 0.13f, 0, "m/s"),
    REAL("limits.turn", R(max_turn), 0, 1.25f, 0, "rad/s"),
    REAL("limits.tilt", R(max_tilt_command), 0, 20, TC_DEG, "deg, largest commanded roll or pitch"),
    REAL("limits.accel", R(accel), 0.05f, 0.5f, 0, "m/s2"),
    REAL("limits.turn_accel", R(turn_accel), 0.5f, 3, 0, "rad/s2"),
    FLAG("stabilise.enabled", R(level.enabled), "Keep the body level using the IMU"),
    REAL("stabilise.kp", R(level.kp), 0, 0.8f, 0, "Proportional gain"),
    REAL("stabilise.ki", R(level.ki), 0, 5, 0, "Integral gain, 1/s"),
    REAL("stabilise.max_tilt", R(level.max_tilt), 0, 12, TC_DEG, "deg, largest correction"),
    REAL("safety.command_timeout", R(command_timeout), 0.1f, 0.3f, 0, "s without a command before a walking robot stops. It walks on when commands come back"),
    REAL("safety.lost_timeout", R(lost_timeout), 0.3f, 5, 0, "s without a command before a robot that lost them sits and switches its servos off"),
    REAL("safety.idle_timeout", R(idle_timeout), 5, 30, 0, "s without a command before a standing robot sits"),
    REAL("safety.battery_warn", R(battery_warn), 7.0f, 7.8f, 0, "V, warning"),
    REAL("safety.battery_critical", R(battery_critical), 6.6f, 7.4f, 0, "V, the robot sits and switches its servos off"),
    REAL("safety.tilt_fault", R(tilt_fault), 15, 30, TC_DEG, "deg, treated as falling"),
    REAL("safety.obstacle_stop", R(obstacle_stop), 0.30f, 1.5f, 0, "m, no walking forward below this"),
    FLAG("safety.require_vision", R(require_vision), "Block walking forward when the vision MCU is silent"),
    FLAG("gas.buzzer", R(gas_buzzer), "Beep while the gas sensor reports an alarm"),
    WHOLE("telemetry.motion_rate", M(motion_rate), 1, 50, "Hz: joints, IMU, feet"),
    WHOLE("telemetry.status_rate", M(status_rate), 1, 50, "Hz: status"),
    NET(M),
};

static const struct tc_param vision_params[] = {
    FLAG("camera.enabled", V(camera_on), "Send video"),
    CHOICE("camera.size", V(camera_size), sizes, 0, "Pixels"),
    WHOLE("camera.quality", V(camera_quality), 6, 40, "JPEG: lower is better and larger"),
    WHOLE("camera.fps", V(camera_fps), 1, 30, "Highest rate. Slow Wi-Fi lowers it"),
    FLAG("camera.flip", V(camera_flip), "Turn the picture by 180 degrees"),
    FLAG("depth.enabled", V(depth_on), "Send depth. The obstacle stop works either way"),
    WHOLE("depth.binning", V(depth_binning), 1, 4, "1: 100x100, 2: 50x50, 4: 25x25"),
    WHOLE("depth.fps", V(depth_fps), 5, 19, "Frames per second"),
    WHOLE("depth.baud", V(depth_baud), 115200, 3000000, "Sensor UART speed"),
    WHOLE("depth.unit_mm", V(depth_unit), 4, 9, "mm per pixel step. Range is 254 steps"),
    WHOLE("obstacle.top", V(obstacle.top), 0, 100, "Obstacle region, percent of the image. Only used without obstacle.ground"),
    WHOLE("obstacle.bottom", V(obstacle.bottom), 0, 100, "Obstacle region, percent of the image. Only used without obstacle.ground"),
    WHOLE("obstacle.left", V(obstacle.left), 0, 100, "Obstacle region, percent of the image"),
    WHOLE("obstacle.right", V(obstacle.right), 0, 100, "Obstacle region, percent of the image"),
    WHOLE("obstacle.min_pixels", V(obstacle.min_pixels), 1, 200, "Pixels that must agree, counted at 100x100"),
    FLAG("obstacle.ground", V(obstacle.ground), "Follow the ground ahead and stop for what sticks out of it. Off: stop for anything near"),
    REAL("obstacle.step", V(obstacle.step), 0.015f, 0.040f, 0, "m, higher than this above the ground ahead is an obstacle"),
    REAL("obstacle.slope", V(obstacle.slope), 0, 13, TC_DEG, "deg, ground rising faster than this becomes an obstacle"),
    CHOICE("light.mode", V(light_mode), lights, TC_LIGHT_OFF, "Camera light. auto: as bright as the picture needs"),
    WHOLE("light.brightness", V(light_percent), 1, 100, "Percent, when on. In auto: the most"),
    REAL("gas.alarm", V(gas.alarm), 300, 10000, 0, "ppm of methane, estimated. Above this: alarm"),
    REAL("gas.clean", V(gas.clean), 0, 1000, 0, "kohm of the gas sensor in clean air. 0: learned each time it has warmed up"),
    NET(V),
};

static bool check_net(const struct tc_net_config *n, const char **why)
{
    const char *colon = strchr(n->router, ':');
    if (n->router[0] && (!colon || colon == n->router || !colon[1])) { *why = "net.router must look like 192.168.1.5:7447"; return false; }
    return true;
}

static bool check_main(const void *config, const char **why)
{
    const struct tc_main_config *c = config;
    const struct tc_robot_config *r = &c->robot;
    struct tc_gait_def d = tc_gait_presets[r->gait_type == TC_GAIT_CUSTOM ? TC_GAIT_TRIPOD : r->gait_type];
    if (r->gait_type == TC_GAIT_CUSTOM) memcpy(d.phase, r->gait_custom_phase, sizeof d.phase);
    if (r->gait_period > 0) d.period = r->gait_period;
    if (r->gait_duty > 0) d.duty = r->gait_duty;
    if (!tc_gait_check(&d, r->reach)) { *why = "this gait would leave the robot unsupported, or step too fast or too slowly"; return false; }
    if (r->battery_critical >= r->battery_warn) { *why = "safety.battery_critical must stay below safety.battery_warn"; return false; }
    struct tc_gait g;
    const struct tc_gait_config gc = {r->reach, r->accel, r->turn_accel, r->stop_accel};
    const struct tc_motion m = {.height = r->body_height, .step_height = r->step_height, .gait = d};
    if (!tc_gait_reset(&g, &gc, &m) || !tc_gait_pose_ok(&m, r->reach)) { *why = "the legs cannot reach this body height, reach and step height together"; return false; }
    return check_net(&c->net, why);
}

static bool check_vision(const void *config, const char **why)
{
    const struct tc_vision_config *c = config;
    static const int32_t bauds[] = {115200, 230400, 460800, 921600, 1000000, 2000000, 3000000};
    bool known = false;
    for (unsigned i = 0; i < sizeof bauds / sizeof *bauds; i++) known |= bauds[i] == c->depth_baud;
    if (!known) { *why = "depth.baud must be 115200, 230400, 460800, 921600, 1000000, 2000000 or 3000000"; return false; }
    if (c->depth_binning == 3) { *why = "depth.binning must be 1, 2 or 4"; return false; }
    if (c->obstacle.top + 10 > c->obstacle.bottom || c->obstacle.left + 10 > c->obstacle.right) { *why = "the obstacle region must be at least 10 percent wide and high"; return false; }
    return check_net(&c->net, why);
}

void tc_main_config_init(struct tc_param_table *t, struct tc_main_config *c, struct tc_main_config *backup)
{
    memset(c, 0, sizeof *c);
    tc_robot_config_defaults(&c->robot);
    c->motion_rate = 50; c->status_rate = 10;
    *t = (struct tc_param_table){main_params, sizeof main_params / sizeof *main_params, c, backup, sizeof *c, check_main};
}

void tc_vision_config_init(struct tc_param_table *t, struct tc_vision_config *c, struct tc_vision_config *backup)
{
    memset(c, 0, sizeof *c);
    c->camera_on = true; c->camera_size = TC_CAM_VGA; c->camera_quality = 14; c->camera_fps = 15;
    c->depth_on = true; c->depth_binning = 1; c->depth_fps = 15; c->depth_baud = 2000000; c->depth_unit = 9;
    /* The floor enters below about 60 %. It is about 1 m away there, calculated for a level sensor 0.1 m up. */
    c->obstacle = (struct tc_obstacle_config){.top = 25, .bottom = 60, .left = 25, .right = 75, .min_pixels = 12, .ground = true, .step = 0.040f, .slope = 13 * TC_DEG};
    c->light_mode = TC_LIGHT_AUTO; c->light_percent = 100; c->gas.alarm = 1000;
    *t = (struct tc_param_table){vision_params, sizeof vision_params / sizeof *vision_params, c, backup, sizeof *c, check_vision};
}
