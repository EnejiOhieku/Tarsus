/* Tarsus main board Rev 1.0. Pins: docs/hardware.md and the board overlay. */
#include <math.h>
#include <string.h>
#include <zephyr/drivers/adc.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include "board.h"

LOG_MODULE_REGISTER(board);

#define USER DT_PATH(zephyr_user)
static const struct gpio_dt_spec servo_oe = GPIO_DT_SPEC_GET(USER, servo_oe_gpios), led = GPIO_DT_SPEC_GET(USER, led_gpios), buzzer = GPIO_DT_SPEC_GET(USER, buzzer_gpios);
#define CHANNEL(node, prop, i) ADC_DT_SPEC_GET_BY_IDX(node, i)
static const struct adc_dt_spec adc[] = {DT_FOREACH_PROP_ELEM_SEP(USER, io_channels, CHANNEL, (,))};
static const struct device *const i2c = DEVICE_DT_GET(DT_NODELABEL(i2c0)), *const imu = DEVICE_DT_GET(DT_NODELABEL(imu)), *const wdt = DEVICE_DT_GET(DT_NODELABEL(wdt0));

/* PCA9685: 0x40 right legs, channels in reverse order; 0x41 left legs. Table in docs/hardware.md */
#define MODE1 0x00
#define LED0 0x06
#define ALL_LED_OFF_H 0xfd
#define PRESCALE 0xfe
static const uint8_t driver[2] = {0x40, 0x41};
static bool drivers_ready;
static bool outputs_on;

static bool setup_drivers(void)
{
    for (int k = 0; k < 2; k++) {
        /* sleep, all outputs off, 50 Hz (25 MHz / 4096 / 50 - 1), then wake with register auto-increment */
        if (i2c_reg_write_byte(i2c, driver[k], MODE1, 0x10) || i2c_reg_write_byte(i2c, driver[k], ALL_LED_OFF_H, 0x10) ||
            i2c_reg_write_byte(i2c, driver[k], PRESCALE, 121) || i2c_reg_write_byte(i2c, driver[k], MODE1, 0x20)) return false;
    }
    k_msleep(1);
    return true;
}

/* As early as possible, before anything can fail. The board's pull-up holds the line until then. */
static int servos_off_at_boot(void) { return gpio_pin_configure_dt(&servo_oe, GPIO_OUTPUT_ACTIVE); }
SYS_INIT(servos_off_at_boot, POST_KERNEL, CONFIG_APPLICATION_INIT_PRIORITY);

int board_init(void)
{
    int e = gpio_pin_set_dt(&servo_oe, 1);
    e |= gpio_pin_configure_dt(&led, GPIO_OUTPUT_INACTIVE);
    e |= gpio_pin_configure_dt(&buzzer, GPIO_OUTPUT_INACTIVE);
    for (size_t i = 0; i < ARRAY_SIZE(adc); i++) e |= adc_channel_setup_dt(&adc[i]);
    if (!device_is_ready(i2c)) return -ENODEV;
    drivers_ready = setup_drivers();
    if (!drivers_ready) LOG_ERR("servo drivers do not answer");
    if (!device_is_ready(imu)) LOG_ERR("IMU does not answer");
    return e;
}

bool board_servos(bool on, const uint16_t us[TC_JOINTS])
{
    if (!on) {
        gpio_pin_set_dt(&servo_oe, 1);
        if (!outputs_on) return true;
        outputs_on = false;
    } else if (!outputs_on) {
        /* set up again: the drivers may have lost power or been reset since */
        drivers_ready = setup_drivers();
        if (!drivers_ready) return false;
    }
    for (int side = 0; side < 2; side++) {
        uint8_t frame[1 + 9 * 4] = {LED0};
        for (int j = 0; j < 9; j++) {
            const int channel = side == 0 ? 8 - j : j;
            const uint16_t pulse = on ? us[9 * side + j] : 0, ticks = (uint16_t)((uint32_t)pulse * 4096 / 20000);
            uint8_t *c = &frame[1 + 4 * channel];
            c[0] = 0; c[1] = 0;
            c[2] = (uint8_t)ticks; c[3] = pulse ? (uint8_t)(ticks >> 8) : 0x10;     /* 0x10: always off */
        }
        if (i2c_write(i2c, frame, sizeof frame, driver[side])) {
            if (on && !outputs_on) gpio_pin_set_dt(&servo_oe, 1);
            return false;
        }
    }
    if (on && !outputs_on) {        /* both drivers now hold valid pulses */
        outputs_on = true;
        gpio_pin_set_dt(&servo_oe, 0);
    }
    return true;
}

bool board_imu(float a[3], float g[3])
{
    struct sensor_value v[3];
    if (!device_is_ready(imu) || sensor_sample_fetch(imu)) return false;
    if (sensor_channel_get(imu, SENSOR_CHAN_ACCEL_XYZ, v)) return false;
    for (int i = 0; i < 3; i++) a[i] = sensor_value_to_float(&v[i]);
    if (sensor_channel_get(imu, SENSOR_CHAN_GYRO_XYZ, v)) return false;
    for (int i = 0; i < 3; i++) g[i] = sensor_value_to_float(&v[i]);
    return true;
}

static bool millivolts(int i, int32_t *mv)
{
    int16_t raw;
    struct adc_sequence s = {.buffer = &raw, .buffer_size = sizeof raw};
    if (adc_sequence_init_dt(&adc[i], &s) || adc_read_dt(&adc[i], &s)) return false;
    *mv = raw;
    return adc_raw_to_millivolts_dt(&adc[i], mv) == 0;
}

bool board_battery(float *volts)
{
    int32_t mv;
    if (!millivolts(0, &mv)) return false;
    *volts = mv * 1e-3f * (100 + 33) / 33;      /* R_DIV1 100k, R_DIV2 33k */
    return *volts > 3;                          /* less means no battery: running from USB or a bench supply */
}

bool board_feet(float share[TC_LEGS])
{
    int32_t mv;
    for (int i = 0; i < TC_LEGS; i++) {
        if (!millivolts(1 + i, &mv)) return false;
        share[i] = MIN(mv / 3300.0f, 1.0f);
    }
    return true;
}

void board_buzzer(bool on) { gpio_pin_set_dt(&buzzer, on); }
void board_led(bool on) { gpio_pin_set_dt(&led, on); }

static int wdt_channel = -1;
void board_watchdog_start(void)
{
    const struct wdt_timeout_cfg c = {.window = {0, 200}, .flags = WDT_FLAG_RESET_SOC};
    wdt_channel = wdt_install_timeout(wdt, &c);
    if (wdt_channel < 0 || wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG)) LOG_ERR("watchdog did not start");
}
void board_watchdog_pause(bool pause) { if (wdt_channel >= 0) { if (pause) wdt_disable(wdt); else wdt_setup(wdt, WDT_OPT_PAUSE_HALTED_BY_DBG); } }
void board_watchdog_feed(void) { if (wdt_channel >= 0) wdt_feed(wdt, wdt_channel); }
