# tarsus_vision_firmware

ESP-IDF firmware for the **Tarsus Vision Coprocessor** (`U8` — ESP32-S3-WROOM-1U-N8R8).

## Hardware

| Peripheral | Interface | GPIOs |
|:---|:---|:---|
| OV3660/OV2640 DVP Camera | 8-bit DVP + SCCB (XIAO ESP32S3 Sense map) | XCLK 10 · PCLK 13 · VSYNC 38 · HREF 47 · D0–D7 15/17/18/16/14/12/11/48 · SDA 40 · SCL 39 · PWDN tied low |
| Sipeed MaixSense A010 ToF | UART1 | RX GPIO1, TX GPIO2 |
| Inter-MCU link (Main ESP32-S3) | UART2 | TX GPIO43, RX GPIO44 |
| Frame Sync IRQ → Main MCU | GPIO output | GPIO4 (XIAO D3) |
| Reserved (XIAO user LED / mic / SD) | none | GPIO21, 41/42, 7/8/9 left unconnected |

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
