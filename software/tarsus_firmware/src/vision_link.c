/* UART to the vision MCU. In: obstacle distance, gas and health. Out: how the body stands, for the obstacle stop. */
#include <zephyr/drivers/uart.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/ring_buffer.h>
#include "robot.h"

LOG_MODULE_REGISTER(vision_link);

#define POSTURE_MS 20

static const struct device *const uart = DEVICE_DT_GET(DT_NODELABEL(uart1));
RING_BUF_DECLARE(received, 512);
static K_SEM_DEFINE(ready, 0, 1);

static void on_uart(const struct device *dev, void *arg)
{
    uint8_t b[64];
    while (uart_irq_update(dev) && uart_irq_rx_ready(dev)) {
        int n = uart_fifo_read(dev, b, sizeof b);
        if (n <= 0) break;
        ring_buf_put(&received, b, n);
    }
    k_sem_give(&ready);
}

static void send(struct tc_link_message *m)         /* from the link thread only */
{
    static uint8_t seq;
    uint8_t out[TC_LINK_MAX_FRAME];
    m->seq = seq++;
    size_t n = tc_link_encode(m, out);
    for (size_t i = 0; i < n; i++) uart_poll_out(uart, out[i]);
}

static void hello(bool answer)
{
    struct tc_link_message m = {.type = TC_LINK_HELLO, .u.hello = {TC_LINK_VERSION, answer}};
    send(&m);
}

static void link_thread(void *a, void *b, void *c)
{
    struct tc_link_decoder d = {0};
    struct tc_link_message m;
    uint8_t byte;
    if (!device_is_ready(uart)) { LOG_ERR("no UART"); return; }
    uart_irq_callback_user_data_set(uart, on_uart, NULL);
    uart_irq_rx_enable(uart);
    int64_t posture = 0, heard = k_uptime_get();
    while (true) {
        const bool some = k_sem_take(&ready, K_MSEC(POSTURE_MS / 2)) == 0;
        const int64_t now = k_uptime_get();
        if (some) heard = now;
        else if (now - heard >= 1000 && !app.telemetry.vision_ok) { heard = now; hello(true); }     /* silence: ask who is there */
        if (now - posture >= POSTURE_MS && robot_posture(&m)) { posture = now; send(&m); }
        while (ring_buf_get(&received, &byte, 1)) {
            if (!tc_link_decode(&d, byte, &m)) continue;
            robot_link_message(&m);
            if (m.type == TC_LINK_HELLO && m.u.hello.answer) hello(false);
            else if (m.type != TC_LINK_HELLO && !app.link_version_ok) hello(true);
        }
    }
}

K_THREAD_STACK_DEFINE(link_stack, 2048);
static struct k_thread link_data;

void vision_link_start(void)
{
    k_thread_create(&link_data, link_stack, K_THREAD_STACK_SIZEOF(link_stack), link_thread, NULL, NULL, NULL, 2, 0, K_NO_WAIT);
    k_thread_name_set(&link_data, "vision");
}
