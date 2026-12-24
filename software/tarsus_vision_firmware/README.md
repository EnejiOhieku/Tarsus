# tarsus_vision_firmware

ESP-IDF firmware for the vision MCU (`U8`), which will handle the camera, depth sensor and app connection.

**State: scaffold.** It logs a banner and runs an empty loop. The camera, depth sensor and link to the main MCU are stubs.

## Build and flash

Needs ESP-IDF 5.2 or newer ([install guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/)). This build has not been checked recently.

```bash
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor
```

Set `SW_USB_MODE_1` to the vision MCU first. Your port may differ. If you have an old `sdkconfig`, delete it so the defaults are applied again.

## Hardware notes

- All pins are in the [hardware reference](../../docs/hardware.md#vision-mcu-pins-u8).
- The camera uses the same pins as the Seeed XIAO ESP32S3 Sense (`CAMERA_MODEL_XIAO_ESP32S3`).
- The module is an N8R2 with 2 MB of **quad** PSRAM. Octal mode will not work.
- GPIO43 and 44 go to the main MCU, but they are also this chip's boot-log pins. Move the console to USB before using the link.

## To do

- [ ] Add the `esp32-camera` component and capture frames
- [ ] Read MaixSense A010 depth frames over UART
- [ ] Console on USB, then the link to the main MCU
- [ ] Video and app connection over Wi-Fi

The planned design is in the [software architecture spec](../../docs/superpowers/specs/2026-12-23-software-architecture-design.md) (draft).
