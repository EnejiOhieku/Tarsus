/* A simulated board for running the firmware as a Linux program. TARSUS_BATTERY and TARSUS_OBSTACLE (m) set its world.
 * For a robot that really walks, use software/tarsus_sim/robot.py. */
#include <stdlib.h>
#include <string.h>
#include <zephyr/kernel.h>
#include "board.h"
#include "robot.h"

static float env(const char *name, float otherwise) { const char *s = getenv(name); return s ? strtof(s, NULL) : otherwise; }

int board_init(void) { return 0; }
bool board_servos(bool on, const uint16_t us[TC_JOINTS]) { return true; }
bool board_imu(float a[3], float g[3]) { memset(g, 0, 12); a[0] = a[1] = 0; a[2] = 9.81f; return true; }
bool board_battery(float *v) { *v = env("TARSUS_BATTERY", 7.8f); return true; }
bool board_feet(float share[TC_LEGS]) { for (int i = 0; i < TC_LEGS; i++) share[i] = 0.6f; return true; }
void board_buzzer(bool on) {}
void board_led(bool on) {}
void board_watchdog_start(void) {}
void board_watchdog_feed(void) {}
void board_watchdog_pause(bool pause) { }
void board_network_start(void) {}
bool board_network_up(void) { return true; }
bool board_gateway(char *out, int size) { return false; }

static void vision(struct k_timer *t) { k_work_submit(k_timer_user_data_get(t)); }
static void fake_frame(struct k_work *w)
{
    float d = env("TARSUS_OBSTACLE", 1.5f);
    const struct tc_link_message hello = {.type = TC_LINK_HELLO, .u.hello = {TC_LINK_VERSION, false}},
        m = {.type = TC_LINK_OBSTACLE, .u.obstacle = {.seen = d > 0, .clear = d <= 0, .mm = (uint16_t)(d * 1000)}};
    robot_link_message(&hello);
    robot_link_message(&m);
}
static K_WORK_DEFINE(frame_work, fake_frame);
static K_TIMER_DEFINE(frame_timer, vision, NULL);

void vision_link_start(void)
{
    app.cal.servos_done = app.cal.imu_done = true;
    k_timer_user_data_set(&frame_timer, &frame_work);
    k_timer_start(&frame_timer, K_MSEC(66), K_MSEC(66));
}
