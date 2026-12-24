/**
 * @file main.c
 * @brief Tarsus Firmware — Main locomotion controller entry point
 *
 * Target MCU : ESP32-S3-WROOM-1U (Main Locomotion Controller, U1)
 * Hardware   : 2× PCA9685 (I2C 0x40/0x41) → 18 servo channels, OE on GPIO14
 *              LSM6DSO IMU (I2C 0x6B, INT1 on GPIO18; 0x6A is the BQ25887)
 *              I2C bus: SDA GPIO8, SCL GPIO9
 *              Battery ADC (GPIO1 / ADC1_CH0 via R_DIV1/R_DIV2)
 *              Foot FSR402 ×6 on ADC1 (Wi-Fi blocks ADC2):
 *                L1 GPIO2/CH1, L2 GPIO3/CH2, L3 GPIO10/CH9,
 *                L4 GPIO7/CH6, L5 GPIO6/CH5, L6 GPIO5/CH4
 *                10k pull-up to 3V3, FSR to GND: no load ≈ full scale,
 *                load pulls the reading down
 *              WS2812B NeoPixel status LED (GPIO48), status LED GPIO17
 *              Inter-MCU UART to Vision ESP32-S3: TX GPIO15, RX GPIO16
 *                (net names are from the vision side, so they read reversed here)
 *              Frame Sync IRQ input from Vision MCU (GPIO4)
 *
 * Build (after west init & west update):
 *   west build -b esp32s3_devkitc/esp32s3/procpu software/tarsus_firmware
 *   west flash
 */

#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/shell/shell.h>
#include <zephyr/version.h>

LOG_MODULE_REGISTER(tarsus, CONFIG_LOG_DEFAULT_LEVEL);

/* ── Devicetree node aliases ─────────────────────────────────────────── */
/* These must be defined in a board overlay or app.overlay */
#define I2C_NODE        DT_ALIAS(tarsus_i2c)   /* I2C bus (GPIO8/9)    */
#define IMU_NODE        DT_ALIAS(tarsus_imu)   /* LSM6DSO              */

/* PCA9685 I2C addresses */
#define PCA9685_R_ADDR  0x40  /* Right legs 1-3 (U5, PWM_R_*) */
#define PCA9685_L_ADDR  0x41  /* Left  legs 4-6 (U6, PWM_L_*) */

/* ── Forward declarations ────────────────────────────────────────────── */
static int pca9685_init(const struct device *i2c_dev, uint8_t addr);
static int imu_init(void);
static void locomotion_loop(void);

/* ── main ────────────────────────────────────────────────────────────── */
int main(void)
{
    LOG_INF("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
    LOG_INF(" Tarsus Firmware — IK controller");
    LOG_INF(" Zephyr %s", KERNEL_VERSION_STRING);
    LOG_INF("━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

    /* TODO: Obtain I2C device from Devicetree
     *   const struct device *i2c = DEVICE_DT_GET(I2C_NODE);
     */

    /* TODO: Initialise servo drivers */
    /* pca9685_init(i2c, PCA9685_L_ADDR); */
    /* pca9685_init(i2c, PCA9685_R_ADDR); */

    /* TODO: Initialise IMU */
    /* imu_init(); */

    /* Main locomotion loop */
    locomotion_loop();

    return 0;
}

/* ── PCA9685 init ────────────────────────────────────────────────────── */
static int pca9685_init(const struct device *i2c_dev, uint8_t addr)
{
    /* TODO:
     *   - Write MODE1 register: restart, auto-increment
     *   - Set PWM frequency to 50 Hz (servo standard)
     *   - Write prescaler: round(25e6 / (4096 * 50)) - 1 = 121
     */
    LOG_INF("[pca9685] init addr=0x%02x — TODO", addr);
    return 0;
}

/* ── IMU init (LSM6DSO) ──────────────────────────────────────────────── */
static int imu_init(void)
{
    /* TODO:
     *   - Use the Zephyr LSM6DSO driver via Devicetree (I2C 0x6B)
     *   - Configure INT1 on GPIO18 (net MPU_INT)
     *   - Set 500 °/s gyro range, 4g accel range
     */
    LOG_INF("[imu]     LSM6DSO init — TODO");
    return 0;
}

/* ── Locomotion loop ─────────────────────────────────────────────────── */
static void locomotion_loop(void)
{
    LOG_INF("[loco]    Locomotion loop started");
    while (1) {
        /* TODO:
         *   1. Read IMU (orientation, angular velocity)
         *   2. Receive telemetry / commands from Vision MCU (UART)
         *      or from tarsus_ros via Zenoh-Pico
         *   3. Run IK solver → joint angles for 6 legs × 3 DOF
         *   4. Write servo PWM via PCA9685 (right 0x40 + left 0x41)
         *   5. Publish telemetry (battery, IMU, servo states)
         */
        k_sleep(K_MSEC(20)); /* 50 Hz control loop */
    }
}
