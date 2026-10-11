# tarsus_vision_firmware

ESP-IDF firmware for the **Tarsus Vision Coprocessor** (`U8` — ESP32-S3-WROOM-1U-N8R8).

## Hardware

| Peripheral | Interface | GPIOs |
|:---|:---|:---|
| OV3660/OV2640 DVP Camera | 8-bit DVP + SCCB I²C1 | Data: GPIO6-13,15-18 · SCCB: GPIO4/5 |
| Sipeed MaixSense A010 ToF | UART1 | RX GPIO1, TX GPIO2 |
| Inter-MCU link (Main ESP32-S3) | UART2 | TX GPIO43, RX GPIO44 |
| Frame Sync IRQ → Main MCU | GPIO output | GPIO21 |
| Camera illumination LED | PWM output | GPIO3 |

## Prerequisites

- ESP-IDF ≥ 5.2 ([install guide](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/get-started/))
- Target: `esp32s3`

## Build & Flash

```bash
cd software/tarsus_vision_firmware
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyUSB1 flash monitor   # J3 USB-C (Vision JTAG port)
```

## Project Layout

```
tarsus_vision_firmware/
├── CMakeLists.txt          ← IDF project root
├── sdkconfig.defaults      ← PSRAM, camera, UART presets
└── main/
    ├── CMakeLists.txt
    └── main.c              ← Camera, ToF, inter-MCU UART init + vision task
```
