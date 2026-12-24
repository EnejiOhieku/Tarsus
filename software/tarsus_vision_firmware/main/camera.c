/* OV2640 or OV3660. The sensor makes the JPEG; it goes from the camera's buffer to the network without being touched. */
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "vision.h"
#include "vision_node.h"

static const char *TAG = "camera";
static atomic_bool setup_needed = true;

void camera_settings_changed(void) { setup_needed = true; }

static bool set_up(const struct tc_vision_config *c)
{
    static const framesize_t size[] = {FRAMESIZE_QVGA, FRAMESIZE_VGA, FRAMESIZE_SVGA, FRAMESIZE_XGA};
    static bool running;
    if (running) { esp_camera_deinit(); running = false; }
    if (!c->camera_on) return false;
    const camera_config_t cfg = {       /* same pins as the Seeed XIAO ESP32S3 Sense */
        .pin_pwdn = -1, .pin_reset = -1, .pin_xclk = 10, .pin_sccb_sda = 40, .pin_sccb_scl = 39,
        .pin_d7 = 48, .pin_d6 = 11, .pin_d5 = 12, .pin_d4 = 14, .pin_d3 = 16, .pin_d2 = 18, .pin_d1 = 17, .pin_d0 = 15,
        .pin_vsync = 38, .pin_href = 47, .pin_pclk = 13,
        .xclk_freq_hz = 20000000, .ledc_timer = LEDC_TIMER_0, .ledc_channel = LEDC_CHANNEL_0,
        .pixel_format = PIXFORMAT_JPEG, .frame_size = size[c->camera_size], .jpeg_quality = c->camera_quality,
        .fb_count = 2, .fb_location = CAMERA_FB_IN_PSRAM, .grab_mode = CAMERA_GRAB_LATEST,
    };
    esp_err_t e = esp_camera_init(&cfg);
    if (e) { ESP_LOGE(TAG, "camera does not start: %s", esp_err_to_name(e)); return false; }
    running = true;
    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, c->camera_flip);
    s->set_hmirror(s, c->camera_flip);
    return true;
}

static void camera_task(void *arg)
{
    struct tc_vision_config c = {0};
    int64_t next = 0, second = 0, retry = 0;
    int frames = 0;
    while (true) {
        const int64_t now = esp_timer_get_time();
        if (setup_needed || (c.camera_on && !camera_ok && now > retry)) {
            setup_needed = false;
            retry = now + 5000000;
            pthread_mutex_lock(&vision_lock);
            c = vision_config;
            pthread_mutex_unlock(&vision_lock);
            camera_ok = set_up(&c);
        }
        if (now - second >= 1000000) { camera_fps = frames; frames = 0; second = now; }
        if (!camera_ok || !network_ok || now < next) { vTaskDelay(pdMS_TO_TICKS(camera_ok && network_ok ? 2 : 50)); continue; }
        pthread_mutex_lock(&vision_lock);
        const int fps = vision_config.camera_fps;
        pthread_mutex_unlock(&vision_lock);
        next = now + 1000000 / fps;
        camera_fb_t *f = esp_camera_fb_get();
        if (!f) { ESP_LOGW(TAG, "no picture"); camera_ok = false; continue; }
        /* A cut-off JPEG does not start with FF D8 */
        if (f->len > 4 && f->buf[0] == 0xff && f->buf[1] == 0xd8) frames += vision_send_jpeg(f->buf, f->len);
        esp_camera_fb_return(f);
    }
}

void camera_start(void) { xTaskCreatePinnedToCore(camera_task, "camera", 6144, NULL, 5, NULL, NETWORK_CORE); }
