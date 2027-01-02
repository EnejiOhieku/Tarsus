/* The ROS 2 node /tarsus_vision: video, depth and parameters. No hardware here, so tests run it on a computer. */
#pragma once
#include <pthread.h>
#include "tarsus/tc_config.h"

extern struct tc_vision_config vision_config;       /* read and write only with the lock held */
extern pthread_mutex_t vision_lock;

enum { VISION_CAMERA_CHANGED = 1, VISION_DEPTH_CHANGED = 2 };
/* Called without the lock after a parameter changed: which parts need new settings, and that it should be saved. */
extern void (*vision_on_change)(int what);

void vision_node_init(void);
struct tc_param_table *vision_params(void);
/* Connects and declares everything. Tries net.router, then each address in others, then multicast if allowed. */
bool vision_node_connect(const char *const *others, int count, bool multicast);
/* Both return false if nothing was sent. The buffers can be reused at once. */
bool vision_send_jpeg(const uint8_t *jpeg, size_t size);
bool vision_send_depth(const uint8_t *pixels, uint32_t rows, uint32_t cols);
bool vision_send_gas(const struct tc_gas *g, float alarm);
bool vision_send_light(float level);         /* 0..1 */
