/* Camera light on GPIO42, through a MOSFET. Dimmed at 40 kHz, far faster than a picture line, so pictures show no bands. */
#include "driver/ledc.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vision.h"
#include "vision_node.h"

#define PIN 42
#define TIMER LEDC_TIMER_1              /* timer 0 and channel 0 make the camera's clock */
#define CHANNEL LEDC_CHANNEL_1
#define STEP_MS 50

static void light_task(void *arg)
{
    const ledc_timer_config_t t = {.speed_mode = LEDC_LOW_SPEED_MODE, .duty_resolution = LEDC_TIMER_10_BIT, .timer_num = TIMER, .freq_hz = 40000, .clk_cfg = LEDC_AUTO_CLK};
    const ledc_channel_config_t c = {.gpio_num = PIN, .speed_mode = LEDC_LOW_SPEED_MODE, .channel = CHANNEL, .timer_sel = TIMER, .duty = 0};
    if (ledc_timer_config(&t) || ledc_channel_config(&c)) { ESP_LOGE("light", "does not start"); vTaskDelete(NULL); }
    float level = 0;
    for (int i = 0; ; i++) {
        vTaskDelay(pdMS_TO_TICKS(STEP_MS));
        pthread_mutex_lock(&vision_lock);
        const int mode = vision_config.light_mode, most = vision_config.light_percent;
        pthread_mutex_unlock(&vision_lock);
        struct tc_exposure e = camera_exposure();
        if (!camera_ok || !network_ok) { e.known = false; if (mode == TC_LIGHT_AUTO) level = 0; }        /* nobody looks: save the battery */
        level = tc_light_update(level, mode, most * 0.01f, &e, STEP_MS * 1e-3f);
        light_level = (unsigned char)(level * 100 + 0.5f);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CHANNEL, (uint32_t)(level * 1023 + 0.5f));
        ledc_update_duty(LEDC_LOW_SPEED_MODE, CHANNEL);
        if (i % 10 == 0 && network_ok) vision_send_light(level);
    }
}

void light_start(void) { xTaskCreatePinnedToCore(light_task, "light", 4096, NULL, 3, NULL, SENSOR_CORE); }
