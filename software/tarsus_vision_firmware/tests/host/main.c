/* vision_host <ip:port | search>: sends 40 kB "pictures" at camera.fps and depth frames at depth.fps. Both carry a counter.
 * Also a made-up gas reading and light level. */
#include <stdio.h>
#include <string.h>
#include <unistd.h>
#include "ros_node.h"
#include "vision_node.h"

static volatile bool up, stop;
static uint8_t jpeg[40000], depth[10000];

static void changed(int what) { printf("changed %d\n", what); fflush(stdout); }

static int rate(bool camera)
{
    pthread_mutex_lock(&vision_lock);
    int on = camera ? vision_config.camera_on : vision_config.depth_on, fps = camera ? vision_config.camera_fps : vision_config.depth_fps;
    pthread_mutex_unlock(&vision_lock);
    return on ? fps : 0;
}

static void *depth_task(void *arg)
{
    for (uint8_t i = 0; ; i++) {
        int fps = rate(false);
        usleep(fps ? 1000000 / fps : 100000);
        memset(depth, i, sizeof depth);
        if (up && fps) vision_send_depth(depth, 100, 100);
    }
    return arg;
}

/* The gas sensor reads clean air, then gas */
static void *gas_task(void *arg)
{
    struct tc_gas g = {.state = TC_GAS_CLEAR, .volts = 0.7f, .ratio = 1, .ppm = 0};
    for (int i = 0; ; i++) {
        usleep(100000);
        if (i == 30) g = (struct tc_gas){.state = TC_GAS_ALARM, .volts = 2.2f, .ratio = 0.2f, .ppm = 1500};
        pthread_mutex_lock(&vision_lock);
        const float alarm = vision_config.gas.alarm;
        pthread_mutex_unlock(&vision_lock);
        if (up) { vision_send_gas(&g, alarm); vision_send_light(0.25f); }
    }
    return arg;
}

int main(int argc, char **argv)
{
    const char *const routers[] = {argc > 1 ? argv[1] : "127.0.0.1:7447"};
    const bool search = argc > 1 && !strcmp(argv[1], "search");
    pthread_t t;
    vision_node_init();
    vision_on_change = changed;
    pthread_create(&t, NULL, depth_task, NULL);
    pthread_create(&t, NULL, gas_task, NULL);
    for (uint32_t i = 0;;) {
        if (!up) {
            if (!vision_node_connect(routers, search ? 0 : 1, search)) { usleep(200000); continue; }
            puts("connected"); fflush(stdout);
            up = true;
        }
        int fps = rate(true);
        usleep(fps ? 1000000 / fps : 100000);
        for (size_t k = 0; k < sizeof jpeg; k++) jpeg[k] = (uint8_t)(k * 7 + i);
        jpeg[0] = 0xff; jpeg[1] = 0xd8;
        if (fps) vision_send_jpeg(jpeg, sizeof jpeg);
        i++;
        if (!ros_alive()) { puts("lost"); fflush(stdout); up = false; ros_close(); }
    }
}
