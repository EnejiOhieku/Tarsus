/* MQ-4 gas sensor on GPIO8 (ADC1_CH7), behind a divider of 0.6. Its state goes to the main MCU, for the buzzer, and to ROS. */
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_adc/adc_oneshot.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vision.h"
#include "vision_node.h"

static const char *TAG = "gas";
#define CHANNEL ADC_CHANNEL_7
#define SAMPLES 32

static void gas_task(void *arg)
{
    adc_oneshot_unit_handle_t adc;
    adc_cali_handle_t cal;
    const adc_oneshot_unit_init_cfg_t unit = {.unit_id = ADC_UNIT_1};
    const adc_oneshot_chan_cfg_t chan = {.atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    const adc_cali_curve_fitting_config_t curve = {.unit_id = ADC_UNIT_1, .chan = CHANNEL, .atten = ADC_ATTEN_DB_12, .bitwidth = ADC_BITWIDTH_12};
    if (adc_oneshot_new_unit(&unit, &adc) || adc_oneshot_config_channel(adc, CHANNEL, &chan) || adc_cali_create_scheme_curve_fitting(&curve, &cal)) {
        ESP_LOGE(TAG, "the ADC does not start");
        vTaskDelete(NULL);
    }
    static struct tc_gas g;
    TickType_t at = xTaskGetTickCount();
    for (int i = 0; ; i++) {
        vTaskDelayUntil(&at, pdMS_TO_TICKS(100));
        int sum = 0, n = 0, raw, mv;
        for (int k = 0; k < SAMPLES; k++) if (!adc_oneshot_read(adc, CHANNEL, &raw) && !adc_cali_raw_to_voltage(cal, raw, &mv)) { sum += mv; n++; }
        if (!n) continue;
        pthread_mutex_lock(&vision_lock);
        const struct tc_gas_config c = vision_config.gas;
        pthread_mutex_unlock(&vision_lock);
        const uint8_t before = g.state;
        tc_gas_update(&g, &c, 0.1f, sum * 1e-3f / n / TC_GAS_SHARE);
        gas_state = g.state;
        if (i % 5 && g.state == before) continue;       /* twice a second, and at once when the state changes */
        link_send_gas(g.state, g.ppm);
        if (network_ok) vision_send_gas(&g, c.alarm);
    }
}

void gas_start(void) { xTaskCreatePinnedToCore(gas_task, "gas", 4096, NULL, 4, NULL, SENSOR_CORE); }
