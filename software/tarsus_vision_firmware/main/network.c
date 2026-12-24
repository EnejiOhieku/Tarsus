/* Wi-Fi, clock and the connection to the Zenoh router. */
#include <string.h>
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_netif_sntp.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "ros_node.h"
#include "vision.h"
#include "vision_node.h"

static const char *TAG = "network";
static atomic_bool have_ip;
static esp_ip4_addr_t gateway;

static void on_event(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) esp_wifi_connect();
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) { have_ip = false; vTaskDelay(pdMS_TO_TICKS(500)); esp_wifi_connect(); }
    if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) { gateway = ((ip_event_got_ip_t *)data)->ip_info.gw; have_ip = true; }
}

static void network_task(void *arg)
{
    char gw[32];
    bool clock_started = false;
    while (true) {
        if (!have_ip) { vTaskDelay(pdMS_TO_TICKS(200)); continue; }
        pthread_mutex_lock(&vision_lock);
        static char server[sizeof vision_config.net.sntp];
        memcpy(server, vision_config.net.sntp, sizeof server);
        pthread_mutex_unlock(&vision_lock);
        if (server[0] && !clock_started) {
            esp_sntp_config_t c = ESP_NETIF_SNTP_DEFAULT_CONFIG(server);
            clock_started = esp_netif_sntp_init(&c) == ESP_OK;
        }
        snprintf(gw, sizeof gw, IPSTR ":7447", IP2STR(&gateway));       /* a phone hotspot running Lair */
        const char *const others[] = {gw};
        if (!vision_node_connect(others, 1, true)) { vTaskDelay(pdMS_TO_TICKS(1000)); continue; }
        ESP_LOGI(TAG, "connected to the Zenoh router");
        network_ok = true;
        while (have_ip && ros_alive()) vTaskDelay(pdMS_TO_TICKS(200));
        network_ok = false;
        ESP_LOGW(TAG, "connection lost");
        ros_close();
    }
}

void network_start(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();
    const wifi_init_config_t c = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&c));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID, on_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP, on_event, NULL));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));      /* the network's name and password are kept by the driver, in flash */
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_ps(WIFI_PS_NONE);
    xTaskCreatePinnedToCore(network_task, "network", 8192, NULL, 5, NULL, NETWORK_CORE);
}
