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

static struct tc_exposure exposure;
static portMUX_TYPE guard = portMUX_INITIALIZER_UNLOCKED;

struct tc_exposure camera_exposure(void)
{
    taskENTER_CRITICAL(&guard);
    struct tc_exposure e = exposure;
    taskEXIT_CRITICAL(&guard);
    return e;
}

/* What the sensor's automatic exposure has settled on. Registers: OV2640 data sheet table 13 (bank 1), OV3660 section 4.6 */
static void read_exposure(void)
{
    sensor_t *s = esp_camera_sensor_get();
    struct tc_exposure e = {0};
    if (s && s->id.PID == OV2640_PID) {
        const int hi = s->get_reg(s, 0x145, 0x3f), mid = s->get_reg(s, 0x110, 0xff), lo = s->get_reg(s, 0x104, 0x03), g = s->get_reg(s, 0x100, 0xff);
        const int lines = s->status.framesize <= FRAMESIZE_CIF ? 336 : s->status.framesize <= FRAMESIZE_SVGA ? 672 : 1248;      /* one frame: the longest exposure */
        if (hi >= 0 && mid >= 0 && lo >= 0 && g >= 0) {
            e.time = (float)(hi << 10 | mid << 2 | lo) / lines;
            e.gain = (1 + (g & 15) / 16.0f) * (1 + (g >> 4 & 1)) * (1 + (g >> 5 & 1)) * (1 + (g >> 6 & 1)) * (1 + (g >> 7 & 1));
            e.known = true;
        }
    } else if (s && s->id.PID == OV3660_PID) {
        const int a = s->get_reg(s, 0x3500, 0x0f), b = s->get_reg(s, 0x3501, 0xff), c = s->get_reg(s, 0x3502, 0xf0), g1 = s->get_reg(s, 0x350a, 0x03), g0 = s->get_reg(s, 0x350b, 0xff),
            v1 = s->get_reg(s, 0x380e, 0xff), v0 = s->get_reg(s, 0x380f, 0xff);
        const int lines = v1 << 8 | v0;
        if (a >= 0 && b >= 0 && c >= 0 && g1 >= 0 && g0 >= 0 && v1 >= 0 && v0 >= 0 && lines > 0) {
            e.time = (float)(a << 12 | b << 4 | c >> 4) / lines;
            e.gain = (g1 << 8 | g0) / 16.0f;
            e.known = true;
        }
    }
    if (e.time > 1) e.time = 1;
    if (e.gain < 1) e.gain = 1;
    taskENTER_CRITICAL(&guard);
    exposure = e;
    taskEXIT_CRITICAL(&guard);
}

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
    int64_t next = 0, second = 0, retry = 0, looked = 0;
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
            taskENTER_CRITICAL(&guard);
            exposure.known = false;
            taskEXIT_CRITICAL(&guard);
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
        if (now - looked >= 200000) { looked = now; read_exposure(); }
    }
}

void camera_start(void) { xTaskCreatePinnedToCore(camera_task, "camera", 6144, NULL, 5, NULL, NETWORK_CORE); }
