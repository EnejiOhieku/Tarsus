/* Tarsus main MCU. Motion and safety live in ../tarsus_core; this firmware connects them to the board and to ROS 2. */
#include <zephyr/logging/log.h>
#include "board.h"
#include "robot.h"

LOG_MODULE_REGISTER(tarsus);

int main(void)
{
    k_mutex_init(&app.lock);
    int e = board_init();         /* first: leaves the servo outputs off */
    if (e) LOG_ERR("board setup failed (%d)", e);
    store_load();
    robot_start();
    vision_link_start();
    ros_link_start();
    if (!app.cal.servos_done) LOG_WRN("servos are not calibrated: arming is refused");
    if (!app.cal.imu_done) LOG_WRN("IMU direction is not calibrated: stabilisation stays off");
    while (true) {
        k_msleep(1000);
        store_save_if_needed();
    }
}
