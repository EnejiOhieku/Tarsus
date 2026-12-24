/* Parameters and calibration in flash. Written only while disarmed: a flash write can stall the motion loop. */
#include <stdio.h>
#include <string.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include "board.h"
#include "robot.h"

LOG_MODULE_REGISTER(store);

static struct calibration loaded;       /* read here first, so a damaged entry cannot half-apply */

static void calibration_defaults(struct calibration *c)
{
    memset(c, 0, sizeof *c);
    for (int i = 0; i < TC_JOINTS; i++) c->servo[i] = (struct servo_cal){1500, 1, 1000};      /* assumed: about 90 deg per 1000 us */
    for (int i = 0; i < 3; i++) c->imu_mount[i][i] = 1;
}

static int on_entry(const char *key, size_t len, settings_read_cb read, void *arg)
{
    uint8_t buf[256];
    if (strcmp(key, "cal") == 0) {
        if (len == sizeof loaded && read(arg, &loaded, sizeof loaded) == sizeof loaded) app.cal = loaded;
        else LOG_WRN("calibration is from another firmware version: calibrate again");
        return 0;
    }
    if (strncmp(key, "p/", 2) == 0 && len <= sizeof buf) {
        ssize_t n = read(arg, buf, len);
        if (n <= 0 || !tc_param_import(&app.params, buf, n)) LOG_WRN("ignored saved parameter %s", key + 2);
    }
    return 0;
}

SETTINGS_STATIC_HANDLER_DEFINE(tarsus, "tarsus", NULL, on_entry, NULL, NULL);

void store_load(void)
{
    tc_main_config_init(&app.params, &app.config, &app.config_backup);
    calibration_defaults(&app.cal);
    int e = settings_subsys_init();
    /* Twice: a value may only be legal together with one that is read after it. */
    if (!e) e = settings_load_subtree("tarsus");
    if (!e) e = settings_load_subtree("tarsus");
    if (e) LOG_ERR("cannot read settings (%d): using defaults", e);
}

void store_save_if_needed(void)
{
    static uint8_t buf[256];
    static struct calibration cal;
    k_mutex_lock(&app.lock, K_FOREVER);
    const bool go = (app.params_dirty || app.cal_dirty) && tc_robot_may_save(&app.robot) && app.test_joint < 0;
    const bool params = app.params_dirty, cal_too = app.cal_dirty;
    if (go) { app.saving = true; app.params_dirty = app.cal_dirty = false; cal = app.cal; }
    k_mutex_unlock(&app.lock);
    if (!go) return;
    board_watchdog_pause(true);     /* erasing flash can stop everything for longer than the watchdog allows. The servos are off, and arming waits for saving */
    int e = 0;
    for (int i = 0; params && i < app.params.count; i++) {
        char key[64];
        snprintf(key, sizeof key, "tarsus/p/%s", app.params.param[i].name);
        k_mutex_lock(&app.lock, K_FOREVER);
        size_t n = tc_param_export(&app.params, i, buf, sizeof buf);
        k_mutex_unlock(&app.lock);
        e |= settings_save_one(key, buf, n);        /* unchanged values are not written again */
    }
    if (cal_too) e |= settings_save_one("tarsus/cal", &cal, sizeof cal);
    if (e) LOG_ERR("saving settings failed"); else LOG_INF("settings saved");
    k_mutex_lock(&app.lock, K_FOREVER);
    board_watchdog_pause(false);
    app.saving = false;
    k_mutex_unlock(&app.lock);
}
