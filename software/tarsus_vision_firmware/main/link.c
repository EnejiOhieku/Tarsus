/* UART to the main MCU. This chip sends on GPIO43 and receives on GPIO44. */
#include "driver/uart.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tarsus/tc_link.h"
#include "vision.h"

#define PORT UART_NUM_0
#define TX 43
#define RX 44

static void send(struct tc_link_message *m)
{
    static atomic_uchar seq;
    uint8_t out[TC_LINK_MAX_FRAME];
    m->seq = atomic_fetch_add(&seq, 1);
    size_t n = tc_link_encode(m, out);
    uart_write_bytes(PORT, out, n);
}

static portMUX_TYPE lock = portMUX_INITIALIZER_UNLOCKED;
static struct tc_posture posture;
static TickType_t posture_time;

struct tc_posture link_posture(void)
{
    taskENTER_CRITICAL(&lock);
    struct tc_posture p = posture;
    p.known = p.known && xTaskGetTickCount() - posture_time < pdMS_TO_TICKS(TC_POSTURE_MS);
    taskEXIT_CRITICAL(&lock);
    return p;
}

void link_send_obstacle(struct tc_obstacle o)
{
    struct tc_link_message m = {.type = TC_LINK_OBSTACLE, .u.obstacle = {.seen = o.seen, .clear = o.clear, .mm = o.mm}};
    send(&m);
}

void link_send_gas(uint8_t state, float ppm)
{
    struct tc_link_message m = {.type = TC_LINK_GAS, .u.gas = {state, ppm > 0 ? (uint16_t)ppm : 0}};        /* NaN gives 0 */
    send(&m);
}

static void hello(bool answer)
{
    struct tc_link_message m = {.type = TC_LINK_HELLO, .u.hello = {TC_LINK_VERSION, answer}};
    send(&m);
}

static void link_task(void *arg)
{
    struct tc_link_decoder d = {0};
    struct tc_link_message m;
    uint8_t in[64];
    TickType_t last = 0;
    hello(true);
    while (true) {
        int n = uart_read_bytes(PORT, in, sizeof in, pdMS_TO_TICKS(100));
        for (int i = 0; i < n; i++) {
            if (!tc_link_decode(&d, in[i], &m)) continue;
            if (m.type == TC_LINK_POSTURE) {
                taskENTER_CRITICAL(&lock);
                posture = (struct tc_posture){true, m.u.posture.rx, m.u.posture.ry, m.u.posture.height};
                posture_time = xTaskGetTickCount();
                taskEXIT_CRITICAL(&lock);
            }
            if (m.type != TC_LINK_HELLO) continue;
            if (m.u.hello.version != TC_LINK_VERSION) ESP_LOGE("link", "main firmware speaks link version %u, this one %u", m.u.hello.version, TC_LINK_VERSION);
            if (m.u.hello.answer) hello(false);
        }
        if (xTaskGetTickCount() - last >= pdMS_TO_TICKS(1000)) {
            last = xTaskGetTickCount();
            struct tc_link_message s = {.type = TC_LINK_VISION_STATUS, .u.status = {camera_ok, depth_ok, network_ok, camera_fps, depth_fps}};
            send(&s);
        }
    }
}

void link_start(void)
{
    const uart_config_t c = {.baud_rate = TC_LINK_BAUD, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(PORT, 512, 512, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(PORT, &c));
    ESP_ERROR_CHECK(uart_set_pin(PORT, TX, RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    xTaskCreatePinnedToCore(link_task, "link", 3072, NULL, 9, NULL, SENSOR_CORE);
}
