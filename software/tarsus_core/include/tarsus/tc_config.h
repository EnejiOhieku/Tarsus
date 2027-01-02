/* The parameters of the two nodes, with defaults and ranges. */
#pragma once
#include "tarsus/tc_gas.h"
#include "tarsus/tc_light.h"
#include "tarsus/tc_params.h"
#include "tarsus/tc_robot.h"

struct tc_net_config {
    char router[40];        /* "192.168.1.5:7447"; empty: find it */
    int32_t domain;         /* ROS_DOMAIN_ID */
    char sntp[40];          /* time server; empty: none */
};

struct tc_main_config {     /* node /tarsus */
    struct tc_robot_config robot;
    int32_t motion_rate, status_rate;       /* Hz */
    struct tc_net_config net;
};

struct tc_vision_config {   /* node /tarsus_vision */
    bool camera_on; int32_t camera_size, camera_quality, camera_fps;
    bool camera_flip;
    bool depth_on; int32_t depth_binning, depth_fps, depth_baud, depth_unit;
    int32_t top, bottom, left, right;       /* obstacle region, percent of the depth image */
    int32_t min_pixels;
    int32_t light_mode, light_percent;      /* enum tc_light_mode */
    struct tc_gas_config gas;
    struct tc_net_config net;
};
enum tc_camera_size { TC_CAM_QVGA, TC_CAM_VGA, TC_CAM_SVGA, TC_CAM_XGA };

/* Fill *config with defaults and make a table for it. config and backup must outlive the table. */
void tc_main_config_init(struct tc_param_table *t, struct tc_main_config *config, struct tc_main_config *backup);
void tc_vision_config_init(struct tc_param_table *t, struct tc_vision_config *config, struct tc_vision_config *backup);
