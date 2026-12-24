/**
 * @file main.c
 * @brief Tarsus Vision Firmware — Entry point
 *
 * Target MCU : ESP32-S3-WROOM-1U-N8R2 (Vision Coprocessor, U8)
 * Hardware   : DVP camera (OV3660 / OV2640) + MaixSense A010 3D ToF
 * Comms      : Inter-MCU full-duplex UART (GPIO43/44) + Frame Sync IRQ (GPIO4)
 *
 * Build:
 *   idf.py set-target esp32s3
 *   idf.py build
 *   idf.py -p /dev/ttyUSB0 flash monitor
 */

#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_system.h"

static const char *TAG = "tarsus_vision";

/* ── Forward declarations ───────────────────────────────────────────── */
static void camera_init(void);
static void tof_uart_init(void);
static void inter_mcu_uart_init(void);
static void vision_task(void *arg);

/* ── app_main ────────────────────────────────────────────────────────── */
void app_main(void)
{
    ESP_LOGI(TAG, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");
    ESP_LOGI(TAG, " Tarsus Vision Firmware — booting");
    ESP_LOGI(TAG, " Target: ESP32-S3-N8R2 | IDF %s", esp_get_idf_version());
    ESP_LOGI(TAG, "━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━");

    /* Peripheral initialisation */
    camera_init();        /* DVP OV3660/OV2640: XIAO Sense pin map  */
    tof_uart_init();      /* MaixSense A010 ToF — UART1 GPIO1/2      */
    inter_mcu_uart_init();/* Inter-MCU link      — UART2 GPIO43/44   */

    /* Main vision loop */
    xTaskCreate(vision_task, "vision_task", 8192, NULL, 5, NULL);
}

/* ── Camera init (DVP) ───────────────────────────────────────────────── */
static void camera_init(void)
{
    /* TODO: Initialise esp32-camera component
     *   Pin map = Seeed XIAO ESP32S3 Sense (use CAMERA_MODEL_XIAO_ESP32S3):
     *   - XCLK GPIO10 @ 20 MHz, PCLK GPIO13, VSYNC GPIO38, HREF GPIO47
     *   - D0..D7 (Y2..Y9): GPIO15, 17, 18, 16, 14, 12, 11, 48
     *   - SCCB: SDA GPIO40, SCL GPIO39
     *   - PWDN/RESET: not driven (PWDN pulled low on board)
     */
    ESP_LOGI(TAG, "[camera] DVP init — TODO");
}

/* ── ToF UART init (MaixSense A010) ─────────────────────────────────── */
static void tof_uart_init(void)
{
    /* TODO: Configure UART1
     *   - RX: GPIO1  (A010 TX)
     *   - TX: GPIO2  (A010 RX)
     *   - Baud: 115200 (A010 default)
     *   - Protocol: binary depth frame packets
     */
    ESP_LOGI(TAG, "[tof]    UART1 init — TODO");
}

/* ── Inter-MCU UART init (Main locomotion controller) ───────────────── */
static void inter_mcu_uart_init(void)
{
    /* TODO: Configure UART2
     *   - TX: GPIO43  → Main MCU GPIO16 (its RX)
     *   - RX: GPIO44  ← Main MCU GPIO15 (its TX)
     *   - Baud: 921600
     *   - Frame Sync IRQ output: GPIO4 → Main MCU GPIO4
     */
    ESP_LOGI(TAG, "[uart]   Inter-MCU UART2 init — TODO");
}

/* ── Vision task ─────────────────────────────────────────────────────── */
static void vision_task(void *arg)
{
    ESP_LOGI(TAG, "[task]   Vision loop started");
    while (1) {
        /* TODO:
         *   1. Capture camera frame
         *   2. Read ToF depth map (UART1)
         *   3. Package frame + depth → send over inter-MCU UART
         *   4. Assert Frame Sync IRQ (GPIO4) to notify main MCU
         */
        vTaskDelay(pdMS_TO_TICKS(33)); /* ~30 fps */
    }
}
