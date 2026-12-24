/* MaixSense A010 on UART1, GPIO1 (receive) and GPIO2 (send). Each frame gives an obstacle distance at once; the raw
 * pixels then go to the network task, which drops frames it has no time for. */
#include <stdio.h>
#include <string.h>
#include "driver/uart.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "tarsus/tc_a010.h"
#include "vision.h"
#include "vision_node.h"

static const char *TAG = "depth";
#define PORT UART_NUM_1
#define TX 2
#define RX 1

struct slot { uint8_t *packet; uint16_t rows, cols; };
static struct slot newest;              /* packet NULL: already taken */
static uint8_t *spare;
static portMUX_TYPE swap = portMUX_INITIALIZER_UNLOCKED;
static TaskHandle_t sender;
static atomic_bool setup_needed = true;

void depth_settings_changed(void) { setup_needed = true; }

static bool answers_ok(int ms)
{
    /* "OK" arrives in between image bytes while the sensor streams */
    char last = 0, c;
    TickType_t end = xTaskGetTickCount() + pdMS_TO_TICKS(ms);
    while ((int32_t)(end - xTaskGetTickCount()) > 0) {
        if (uart_read_bytes(PORT, &c, 1, pdMS_TO_TICKS(20)) != 1) continue;
        if (last == 'O' && c == 'K') return true;
        last = c;
    }
    return false;
}

static bool command(const char *text)
{
    uart_flush_input(PORT);
    uart_write_bytes(PORT, text, strlen(text));
    uart_write_bytes(PORT, "\r", 1);
    return answers_ok(300);
}

/* The sensor may still run at the speed of an earlier session, so try each one. */
static bool find(int32_t wanted)
{
    const int32_t speeds[] = {wanted, 115200, 2000000, 921600, 3000000, 1000000, 460800, 230400};
    for (size_t i = 0; i < sizeof speeds / sizeof *speeds; i++) {
        uart_set_baudrate(PORT, speeds[i]);
        for (int k = 0; k < 2; k++) if (command("AT+ISP=0") || command("AT")) return true;
    }
    return false;
}

static bool set_up(void)
{
    char t[24];
    pthread_mutex_lock(&vision_lock);
    const struct tc_vision_config c = vision_config;
    pthread_mutex_unlock(&vision_lock);
    if (!find(c.depth_baud)) { ESP_LOGE(TAG, "sensor does not answer"); return false; }
    snprintf(t, sizeof t, "AT+BAUD=%d", tc_a010_baud_code(c.depth_baud));
    command(t);
    uart_wait_tx_done(PORT, pdMS_TO_TICKS(100));
    vTaskDelay(pdMS_TO_TICKS(50));
    uart_set_baudrate(PORT, c.depth_baud);
    if (!command("AT")) { ESP_LOGE(TAG, "sensor is silent at %ld baud", (long)c.depth_baud); return false; }
    bool ok = true;
    snprintf(t, sizeof t, "AT+BINN=%d", (int)c.depth_binning); ok &= command(t);
    snprintf(t, sizeof t, "AT+UNIT=%d", (int)c.depth_unit); ok &= command(t);
    snprintf(t, sizeof t, "AT+FPS=%d", (int)c.depth_fps); ok &= command(t);
    ok &= command("AT+DISP=4");         /* UART only */
    command("AT+ISP=1");                /* images start; the answer may drown in them */
    ESP_LOGI(TAG, "sensor set up at %ld baud%s", (long)c.depth_baud, ok ? "" : ", but it refused a setting");
    return true;
}

static void hand_over(struct tc_a010 *a, const struct tc_a010_frame *f)
{
    taskENTER_CRITICAL(&swap);
    uint8_t *free = newest.packet ? newest.packet : spare;      /* an unsent older frame is dropped */
    if (free) {
        if (free == spare) spare = NULL;
        newest = (struct slot){a->buf, f->rows, f->cols};
        a->buf = free;
    }
    taskEXIT_CRITICAL(&swap);
    if (free) xTaskNotifyGive(sender);
}

static void read_task(void *arg)
{
    struct tc_a010 a = {.buf = arg};
    static uint8_t in[1024];
    TickType_t last_frame = xTaskGetTickCount(), second = last_frame;
    int frames = 0;
    while (true) {
        const TickType_t now = xTaskGetTickCount();
        if (setup_needed || now - last_frame > pdMS_TO_TICKS(4000)) {
            setup_needed = false;
            depth_ok = false;           /* no obstacle messages: the main MCU blocks walking forward */
            set_up();
            a.len = 0;
            last_frame = xTaskGetTickCount();
        }
        if (now - second >= pdMS_TO_TICKS(1000)) { depth_fps = frames; frames = 0; second = now; }
        size_t ready = 0;
        uart_get_buffered_data_len(PORT, &ready);
        int n = uart_read_bytes(PORT, in, ready > sizeof in ? sizeof in : ready ? ready : 1, pdMS_TO_TICKS(50));
        for (int at = 0; at < n;) {
            size_t used;
            struct tc_a010_frame f;
            bool done = tc_a010_feed(&a, in + at, n - at, &used, &f);
            at += used;
            if (!done) continue;
            pthread_mutex_lock(&vision_lock);
            const struct tc_region r = {vision_config.top, vision_config.bottom, vision_config.left, vision_config.right, vision_config.min_pixels};
            const int unit = vision_config.depth_unit;
            const bool send = vision_config.depth_on;
            pthread_mutex_unlock(&vision_lock);
            uint16_t mm = 0;
            bool seen = tc_a010_nearest(&f, &r, unit, &mm);
            link_send_obstacle(seen, mm);
            if (send && network_ok) hand_over(&a, &f);
            last_frame = xTaskGetTickCount();
            depth_ok = true;
            frames++;
        }
    }
}

static void send_task(void *arg)
{
    while (true) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        taskENTER_CRITICAL(&swap);
        struct slot s = newest;
        newest.packet = NULL;
        taskEXIT_CRITICAL(&swap);
        if (!s.packet) continue;
        vision_send_depth(s.packet + TC_A010_HEAD, s.rows, s.cols);
        taskENTER_CRITICAL(&swap);
        spare = s.packet;
        taskEXIT_CRITICAL(&swap);
    }
}

void depth_start(void)
{
    const uart_config_t c = {.baud_rate = 115200, .data_bits = UART_DATA_8_BITS, .parity = UART_PARITY_DISABLE, .stop_bits = UART_STOP_BITS_1, .source_clk = UART_SCLK_DEFAULT};
    ESP_ERROR_CHECK(uart_driver_install(PORT, 16384, 0, 0, NULL, 0));        /* 80 ms at 2 Mbaud */
    ESP_ERROR_CHECK(uart_param_config(PORT, &c));
    ESP_ERROR_CHECK(uart_set_pin(PORT, TX, RX, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    /* three buffers: one being filled, one waiting, one being sent */
    uint8_t *first = heap_caps_malloc(TC_A010_PACKET, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    spare = heap_caps_malloc(TC_A010_PACKET, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    uint8_t *third = heap_caps_malloc(TC_A010_PACKET, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    if (!first || !spare || !third) { ESP_LOGE(TAG, "no memory"); return; }
    newest = (struct slot){third, 0, 0};        /* rows 0: nothing in it yet */
    xTaskCreatePinnedToCore(send_task, "depth_net", 6144, NULL, 6, &sender, NETWORK_CORE);
    xTaskCreatePinnedToCore(read_task, "depth", 4096, first, 10, NULL, SENSOR_CORE);
}
