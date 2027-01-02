#include "vision_node.h"
#include <stdio.h>
#include <string.h>
#include <time.h>
#include "ros_node.h"
#include "tarsus/tc_msgs.h"

struct tc_vision_config vision_config;
pthread_mutex_t vision_lock = PTHREAD_MUTEX_INITIALIZER;
void (*vision_on_change)(int what);
static struct tc_vision_config backup;
static struct tc_param_table table;
static int video = -1, depth = -1, gas = -1, light = -1;

void vision_node_init(void) { tc_vision_config_init(&table, &vision_config, &backup); }
struct tc_param_table *vision_params(void) { return &table; }

static size_t on_param(const uint8_t *req, size_t len, uint8_t *resp, size_t cap, void *arg)
{
    bool changed;
    pthread_mutex_lock(&vision_lock);
    const struct tc_vision_config old = vision_config;
    size_t n = tc_param_serve(&table, (enum tc_param_service)(uintptr_t)arg, req, len, resp, cap, &changed);
    const struct tc_vision_config *c = &vision_config;
    int what = 0;
    if (old.camera_on != c->camera_on || old.camera_size != c->camera_size || old.camera_quality != c->camera_quality || old.camera_flip != c->camera_flip) what |= VISION_CAMERA_CHANGED;
    if (old.depth_binning != c->depth_binning || old.depth_fps != c->depth_fps || old.depth_baud != c->depth_baud || old.depth_unit != c->depth_unit) what |= VISION_DEPTH_CHANGED;
    pthread_mutex_unlock(&vision_lock);
    if (changed && vision_on_change) vision_on_change(what);
    return n;
}

static bool declare(void)
{
    char name[48], type[64];
    video = ros_advertise("camera/image/compressed", "sensor_msgs::msg::dds_::CompressedImage_");
    depth = ros_advertise("depth/image_raw", "sensor_msgs::msg::dds_::Image_");
    gas = ros_advertise("gas", "tarsus_msgs::msg::dds_::Gas_");
    light = ros_advertise("camera/light", "std_msgs::msg::dds_::Float32_");
    bool ok = video >= 0 && depth >= 0 && gas >= 0 && light >= 0;
    for (int i = 0; ok && i < TC_PARAM_SERVICES; i++) {
        snprintf(name, sizeof name, "tarsus_vision/%s", tc_param_service_names[i]);
        snprintf(type, sizeof type, "rcl_interfaces::srv::dds_::%s_", tc_param_service_types[i]);
        ok = ros_serve(name, type, on_param, (void *)(uintptr_t)i);
    }
    return ok;
}

static bool try(const char *address, int domain)
{
    char locator[64] = "";
    if (address[0]) snprintf(locator, sizeof locator, "tcp/%s", address);
    if (!ros_open(locator, domain, "tarsus_vision")) return false;
    if (declare()) return true;
    ros_close();
    return false;
}

bool vision_node_connect(const char *const *others, int count, bool multicast)
{
    pthread_mutex_lock(&vision_lock);
    const struct tc_net_config net = vision_config.net;
    pthread_mutex_unlock(&vision_lock);
    if (net.router[0]) return try(net.router, net.domain);      /* given on purpose: do not go elsewhere */
    for (int i = 0; i < count; i++) if (try(others[i], net.domain)) return true;
    return multicast && try("", net.domain);
}

static struct tc_stamp stamp(void)
{
    struct timespec t;
    clock_gettime(CLOCK_REALTIME, &t);
    return (struct tc_stamp){(int32_t)t.tv_sec, (uint32_t)t.tv_nsec};
}

bool vision_send_jpeg(const uint8_t *jpeg, size_t size)
{
    uint8_t head[96];
    size_t n = tc_msg_compressed_image_head(head, sizeof head, stamp(), "camera_optical_frame", (uint32_t)size);
    return ros_publish(video, head, n, jpeg, size);
}

bool vision_send_depth(const uint8_t *pixels, uint32_t rows, uint32_t cols)
{
    uint8_t head[96];
    size_t n = tc_msg_depth_image_head(head, sizeof head, stamp(), "depth_optical_frame", rows, cols);
    return ros_publish(depth, head, n, pixels, rows * cols);
}

bool vision_send_gas(const struct tc_gas *g, float alarm)
{
    uint8_t m[96];
    return ros_publish(gas, m, tc_msg_gas(m, sizeof m, stamp(), g, alarm), NULL, 0);
}

bool vision_send_light(float level)
{
    uint8_t m[16];
    return ros_publish(light, m, tc_msg_float(m, sizeof m, level), NULL, 0);
}
