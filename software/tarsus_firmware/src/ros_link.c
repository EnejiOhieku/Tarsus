/* The ROS 2 node /tarsus: topics, services and parameters over Zenoh. It may block or lose its connection at any
 * time; the motion thread never waits for it. */
#include <stdio.h>
#include <string.h>
#include <time.h>
#include <zephyr/logging/log.h>
#include <zephyr/net/sntp.h>
#include <zenbedded_transport/zenoh_transport.h>
#include "board.h"
#include "robot.h"
#include "tarsus/tc_ros_types.h"

LOG_MODULE_REGISTER(ros);

#define T(pkg, kind, name) #pkg "::" #kind "::dds_::" #name "_"

const char *zenbedded_app_rihs_hash(const char *type) { return tc_ros_type_hash(type); }

struct tc_stamp now_stamp(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (struct tc_stamp){(int32_t)t.tv_sec, (uint32_t)t.tv_nsec};
}

static void on_twist(const uint8_t *p, size_t n, void *arg)
{
    struct tc_command c;
    if (tc_msg_read_twist(p, n, &c)) robot_command(TC_ROS, &c);
}

static void on_body(const uint8_t *p, size_t n, void *arg)
{
    struct tc_command c;
    if (tc_msg_read_body_command(p, n, &c)) robot_command((enum tc_source)(uintptr_t)arg, &c);
}

static size_t on_trigger(const uint8_t *req, size_t len, uint8_t *resp, size_t cap, void *arg)
{
    const uintptr_t a = (uintptr_t)arg;
    const char *why = "";
    bool ok = robot_request((enum tc_source)(a >> 8), (enum tc_request)(a & 0xff), &why);
    return tc_msg_trigger_reply(resp, cap, ok, why);
}

static size_t on_emote(const uint8_t *req, size_t len, uint8_t *resp, size_t cap, void *arg)
{
    const char *why = "broken request";
    size_t n;
    const char *name = tc_msg_read_emote(req, len, &n);
    bool ok = name && robot_emote((enum tc_source)(uintptr_t)arg, name, n, &why);
    return tc_msg_trigger_reply(resp, cap, ok, why);
}

static size_t on_param(const uint8_t *req, size_t len, uint8_t *resp, size_t cap, void *arg)
{
    bool changed;
    k_mutex_lock(&app.lock, K_FOREVER);
    size_t n = tc_param_serve(&app.params, (enum tc_param_service)(uintptr_t)arg, req, len, resp, cap, &changed);
    if (changed) robot_params_changed();
    k_mutex_unlock(&app.lock);
    return n;
}

static int failures;        /* sends in a row that did not work */

static void publish(zenbedded_pub_t pub, const uint8_t *buf, size_t n)
{
    if (n) failures = zenbedded_transport_publish(pub, buf, n) ? failures + 1 : 0;
}

static zenbedded_pub_t pub_joints, pub_imu, pub_feet, pub_battery, pub_status;

static bool declare(void)
{
    static const struct { const char *name; enum tc_request what; } triggers[] = {
        {"arm", TC_REQ_ARM}, {"stand", TC_REQ_STAND}, {"sit", TC_REQ_SIT}, {"clear_fault", TC_REQ_CLEAR_FAULT}, {"stop", TC_REQ_STOP}};
    bool ok = true;
    char name[48], type[64];
    ok &= !!(pub_joints = zenbedded_transport_declare_publisher("joint_states", T(sensor_msgs, msg, JointState)));
    ok &= !!(pub_imu = zenbedded_transport_declare_publisher("imu", T(sensor_msgs, msg, Imu)));
    ok &= !!(pub_feet = zenbedded_transport_declare_publisher("foot_loads", T(tarsus_msgs, msg, FootLoads)));
    ok &= !!(pub_battery = zenbedded_transport_declare_publisher("battery", T(sensor_msgs, msg, BatteryState)));
    ok &= !!(pub_status = zenbedded_transport_declare_publisher("tarsus/status", T(tarsus_msgs, msg, RobotStatus)));
    ok &= !!zenbedded_transport_declare_subscriber("cmd_vel", T(geometry_msgs, msg, Twist), on_twist, NULL);
    ok &= !!zenbedded_transport_declare_subscriber("tarsus/body_command", T(tarsus_msgs, msg, BodyCommand), on_body, (void *)TC_ROS);
    ok &= !!zenbedded_transport_declare_subscriber("tarsus/app/body_command", T(tarsus_msgs, msg, BodyCommand), on_body, (void *)TC_APP);
    for (int i = 0; i < ARRAY_SIZE(triggers); i++) {
        for (int s = TC_ROS; s <= TC_APP; s++) {
            if (s == TC_APP && triggers[i].what == TC_REQ_STOP) continue;       /* one stop for everybody */
            snprintf(name, sizeof name, s == TC_APP ? "tarsus/app/%s" : "tarsus/%s", triggers[i].name);
            ok &= !!zenbedded_transport_declare_service(name, T(std_srvs, srv, Trigger), on_trigger, (void *)(uintptr_t)(s << 8 | triggers[i].what));
        }
    }
    ok &= !!zenbedded_transport_declare_service("tarsus/emote", T(tarsus_msgs, srv, Emote), on_emote, (void *)TC_ROS);
    ok &= !!zenbedded_transport_declare_service("tarsus/app/emote", T(tarsus_msgs, srv, Emote), on_emote, (void *)TC_APP);
    for (int i = 0; i < TC_PARAM_SERVICES; i++) {
        snprintf(name, sizeof name, "tarsus/%s", tc_param_service_names[i]);
        snprintf(type, sizeof type, "rcl_interfaces::srv::dds_::%s_", tc_param_service_types[i]);
        ok &= !!zenbedded_transport_declare_service(name, type, on_param, (void *)(uintptr_t)i);
    }
    return ok;
}

/* The configured router, then the Wi-Fi gateway (a phone hotspot running Lair), then whoever answers multicast. */
static bool connect(struct tc_net_config *net)
{
    char address[64];
    k_mutex_lock(&app.lock, K_FOREVER);
    *net = app.config.net;
    k_mutex_unlock(&app.lock);
    for (int way = 0; way < 4; way++) {
        address[0] = 0;
        if (way == 0) { if (!net->router[0]) continue; strcpy(address, net->router); }
        if (way == 1) { if (sizeof CONFIG_TARSUS_ROUTER == 1) continue; strcpy(address, CONFIG_TARSUS_ROUTER); }
        if (way == 2) { if (!board_gateway(address, 32)) continue; strcat(address, ":7447"); }
        if (zenbedded_transport_init(net->domain, "tarsus", "client", address) == 0) {
            LOG_INF("connected to Zenoh router %s", address[0] ? address : "found by multicast");
            if (declare()) return true;
            LOG_ERR("could not declare every topic and service");
            zenbedded_transport_destroy();
        }
        if (way == 0) return false;     /* an address was given on purpose: do not go elsewhere */
    }
    return false;
}

static void sync_clock(const struct tc_net_config *net)
{
    struct sntp_time t;
    if (app.telemetry.clock_ok || !net->sntp[0] || sntp_simple(net->sntp, 2000, &t)) return;
    struct timespec ts = {.tv_sec = t.seconds, .tv_nsec = (long)(((uint64_t)t.fraction * 1000000000) >> 32)};
    app.telemetry.clock_ok = clock_settime(CLOCK_REALTIME, &ts) == 0;
}

static void ros_thread(void *a, void *b, void *c)
{
    static uint8_t buf[768];
    struct tc_net_config net;
    board_network_start();
    while (true) {
        if (!board_network_up() || !connect(&net)) { k_msleep(1000); continue; }
        sync_clock(&net);
        int64_t motion = 0, status = 0, battery = 0;
        uint8_t mode = 0xff;
        failures = 0;
        while (zenbedded_transport_is_alive() && failures < 10 && board_network_up()) {
            const int64_t now = k_uptime_get();
            k_mutex_lock(&app.lock, K_FOREVER);
            const struct tc_robot r = app.robot;
            const struct tc_telemetry t = app.telemetry;
            const int motion_ms = 1000 / app.config.motion_rate, status_ms = 1000 / app.config.status_rate;
            k_mutex_unlock(&app.lock);
            const struct tc_stamp s = now_stamp();
            if (now >= motion) {
                motion = now - motion > motion_ms ? now + motion_ms : motion + motion_ms;     /* keep the average rate */
                publish(pub_joints, buf, tc_msg_joint_state(buf, sizeof buf, s, r.q));
                if (t.imu_ok) publish(pub_imu, buf, tc_msg_imu(buf, sizeof buf, s, &t));
                publish(pub_feet, buf, tc_msg_foot_loads(buf, sizeof buf, s, t.foot));
            }
            if (now >= status || r.mode != mode) {
                status = now + status_ms; mode = r.mode;
                publish(pub_status, buf, tc_msg_status(buf, sizeof buf, s, &r, &t));
            }
            if (now >= battery) {
                battery = now + 1000;
                publish(pub_battery, buf, tc_msg_battery(buf, sizeof buf, s, t.battery));
            }
            k_msleep(5);
        }
        LOG_WRN("Zenoh connection lost");
        zenbedded_transport_destroy();
        LOG_INF("looking for a Zenoh router");
    }
}

K_THREAD_STACK_DEFINE(ros_stack, 8192);
static struct k_thread ros_data;

void ros_link_start(void)
{
    k_thread_create(&ros_data, ros_stack, K_THREAD_STACK_SIZEOF(ros_stack), ros_thread, NULL, NULL, NULL, 8, 0, K_NO_WAIT);
    k_thread_name_set(&ros_data, "ros");
}
