/* Saved parameters, and the USB console for Wi-Fi. */
#include <stdio.h>
#include <string.h>
#include "esp_console.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "vision.h"
#include "vision_node.h"

static const char *TAG = "settings";
static nvs_handle_t store;

/* NVS keys hold 15 characters: use the parameter's place in a hash of its name */
static void key_of(const char *name, char key[12])
{
    uint32_t h = 2166136261u;
    while (*name) h = (h ^ (uint8_t)*name++) * 16777619u;
    snprintf(key, 12, "p%08lx", (unsigned long)h);
}

void settings_start(void)
{
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) { ESP_ERROR_CHECK(nvs_flash_erase()); e = nvs_flash_init(); }
    ESP_ERROR_CHECK(e);
    ESP_ERROR_CHECK(nvs_open("tarsus", NVS_READWRITE, &store));
    struct tc_param_table *t = vision_params();
    uint8_t buf[256];
    char key[12];
    for (int pass = 0; pass < 2; pass++) {      /* twice: a value may only be legal together with a later one */
        for (int i = 0; i < t->count; i++) {
            size_t n = sizeof buf;
            key_of(t->param[i].name, key);
            if (nvs_get_blob(store, key, buf, &n) == ESP_OK && !tc_param_import(t, buf, n) && pass) ESP_LOGW(TAG, "ignored saved %s", t->param[i].name);
        }
    }
}

void settings_save(void)
{
    struct tc_param_table *t = vision_params();
    static uint8_t buf[256], old[256];
    char key[12];
    for (int i = 0; i < t->count; i++) {
        pthread_mutex_lock(&vision_lock);
        size_t n = tc_param_export(t, i, buf, sizeof buf), m = sizeof old;
        pthread_mutex_unlock(&vision_lock);
        key_of(t->param[i].name, key);
        if (nvs_get_blob(store, key, old, &m) == ESP_OK && m == n && !memcmp(old, buf, n)) continue;
        if (nvs_set_blob(store, key, buf, n)) ESP_LOGE(TAG, "cannot save %s", t->param[i].name);
    }
    nvs_commit(store);
}

static int cmd_wifi(int argc, char **argv)
{
    wifi_config_t c = {0};
    if (argc < 2 || argc > 3 || strlen(argv[1]) > 32 || (argc == 3 && strlen(argv[2]) > 63)) { printf("wifi <name> [password]\n"); return 1; }
    memcpy(c.sta.ssid, argv[1], strlen(argv[1]));
    if (argc == 3) memcpy(c.sta.password, argv[2], strlen(argv[2]));
    c.sta.threshold.authmode = argc == 3 ? WIFI_AUTH_WPA2_PSK : WIFI_AUTH_OPEN;
    esp_err_t e = esp_wifi_set_config(WIFI_IF_STA, &c);     /* also stores it */
    if (!e) { esp_wifi_disconnect(); esp_wifi_connect(); }
    printf("%s\n", e ? esp_err_to_name(e) : "stored, connecting");
    return e != ESP_OK;
}

static int cmd_router(int argc, char **argv)
{
    if (argc != 2) { printf("router <address:port | auto>\n"); return 1; }
    const char *at = strcmp(argv[1], "auto") ? argv[1] : "";
    if ((at[0] && !strchr(at, ':')) || strlen(at) >= sizeof vision_config.net.router) { printf("give address:port, or auto\n"); return 1; }
    pthread_mutex_lock(&vision_lock);
    strcpy(vision_config.net.router, at);
    pthread_mutex_unlock(&vision_lock);
    settings_save();
    printf("stored, used at the next connection: reset, or restart the router\n");
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    static const char *const gas[] = {"no sensor", "warming up", "clear", "ALARM"};
    printf("gas %s\nlight %u %%\n", gas[gas_state & 3], light_level);
    printf("camera %s, %u fps\ndepth %s, %u fps\nZenoh router %s\n", camera_ok ? "ok" : "NOT RUNNING", camera_fps, depth_ok ? "ok" : "NOT RUNNING", depth_fps, network_ok ? "connected" : "not connected");
    const struct tc_posture p = link_posture();
    pthread_mutex_lock(&vision_lock);
    const bool ground = vision_config.obstacle.ground;
    pthread_mutex_unlock(&vision_lock);
    printf("obstacle stop: %s\n", !ground ? "anything near" : p.known ? "follows the ground" : "anything near, because the main MCU does not say how the robot stands");
    return 0;
}

void console_start(void)
{
    esp_console_repl_t *repl;
    esp_console_repl_config_t c = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    c.prompt = "vision>";
    c.max_history_len = 1;          /* a password should not stay in the history */
    const esp_console_dev_usb_serial_jtag_config_t dev = ESP_CONSOLE_DEV_USB_SERIAL_JTAG_CONFIG_DEFAULT();
    const esp_console_cmd_t wifi = {.command = "wifi", .help = "wifi <name> [password]: store the network to join", .func = cmd_wifi};
    const esp_console_cmd_t status = {.command = "status", .help = "what is running", .func = cmd_status};
    if (esp_console_new_repl_usb_serial_jtag(&dev, &c, &repl)) return;
    esp_console_cmd_register(&wifi);
    const esp_console_cmd_t router = {.command = "router", .help = "router <address:port | auto>: Zenoh router to join", .func = cmd_router};
    esp_console_cmd_register(&router);
    esp_console_cmd_register(&status);
    esp_console_start_repl(repl);
}
