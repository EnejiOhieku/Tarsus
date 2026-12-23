# 🦀 Tarsus

[![License](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)
[![Electronics](https://img.shields.io/badge/KiCad-10.0.6-blue.svg)](electronics/)
[![Firmware](https://img.shields.io/badge/Zephyr-v4.1.0-blueviolet.svg)](software/tarsus_firmware/)
[![Vision](https://img.shields.io/badge/ESP--IDF-5.x-red.svg)](software/tarsus_vision_firmware/)
[![App](https://img.shields.io/badge/Kivy-2.3-brightgreen.svg)](software/tarsus_lair/)

**Tarsus** is an 18-DOF hexapod robot — a fully custom-designed system spanning electronics, embedded firmware, ROS 2 software, and a cross-platform control app.

<p align="center">
  <img src="mechanics/exports/renders/tarsus_home_iso.png" alt="Tarsus in its home stance" width="49%" />
  <img src="mechanics/exports/renders/tarsus_tripod_gait.png" alt="Tarsus in a tripod gait step" width="49%" />
</p>

More configurations are in the [mechanics README](mechanics/README.md).

---

## System Architecture

```mermaid
flowchart TD
    subgraph Electronics["🔌 Electronics"]
        PCB["tarsus_main_board\n(dual ESP32-S3, 18 servo channels,\nBQ25887 2S charger, 4-layer PCB)"]
    end

    subgraph Software["💻 Software"]
        VIS["tarsus_vision_firmware\n(ESP-IDF — Vision ESP32-S3)\nDVP camera + MaixSense A010 ToF"]
        FW["tarsus_firmware\n(Zephyr RTOS — Main ESP32-S3)\nIK control + telemetry"]
        ROS["tarsus_ros\n(ROS 2 packages)\nIK bridge, vision pipeline, nav"]
        APP["tarsus_lair\n(Kivy cross-platform app)\nControl + stream viewer"]
    end

    subgraph Mechanics["⚙️ Mechanics"]
        CAD["FreeCAD designs\nbody, legs, mounts"]
    end

    PCB -- "Inter-MCU UART" --> VIS
    PCB -- "Zephyr drivers" --> FW
    FW -- "Zenoh-Pico" --> ROS
    VIS -- "WiFi stream" --> APP
    ROS -- "ROS 2 topics" --> APP
```

---

## Repository Layout

```
Tarsus/
├── software/
│   ├── tarsus_vision_firmware/   ← ESP-IDF (Vision ESP32-S3: camera + ToF)
│   ├── tarsus_firmware/          ← Zephyr RTOS (Main ESP32-S3: IK + telemetry)
│   ├── tarsus_ros/               ← ROS 2 workspace (all Tarsus packages)
│   ├── tarsus_sim/               ← MuJoCo model and standing tests
│   └── tarsus_lair/              ← Kivy cross-platform control app
├── electronics/
│   └── tarsus_main_board/        ← KiCad 10 PCB project (Rev 3.0)
└── mechanics/
    ├── freecad/                  ← FreeCAD source files
    └── exports/                  ← STEP / STL exports
```

---

## Sub-project Quick Links

| Sub-project | Docs | Description |
|:---|:---|:---|
| `electronics/tarsus_main_board` | [README](electronics/tarsus_main_board/README.md) | 4-layer KiCad PCB — dual ESP32-S3, 18 servos, vision |
| `software/tarsus_vision_firmware` | [README](software/tarsus_vision_firmware/README.md) | ESP-IDF firmware for Vision ESP32-S3 |
| `software/tarsus_firmware` | [README](software/tarsus_firmware/README.md) | Zephyr RTOS IK controller for Main ESP32-S3 |
| `software/tarsus_ros` | [README](software/tarsus_ros/README.md) | ROS 2 packages: bringup, IK bridge, vision pipeline |
| `software/tarsus_sim` | [README](software/tarsus_sim/README.md) | MuJoCo model, servo load and standing tests |
| `software/tarsus_lair` | [README](software/tarsus_lair/README.md) | Kivy cross-platform robot control app |
| `mechanics/` | [README](mechanics/README.md) | FreeCAD chassis, leg, and mount designs |

---

## Hardware Overview

| Component | Part | Role |
|:---|:---|:---|
| Main MCU | ESP32-S3-WROOM-1U | Locomotion, IK, servo PWM |
| Vision MCU | ESP32-S3-WROOM-1U-N8R8 | Camera, ToF, video stream |
| Servo driver × 2 | PCA9685 (0x40 / 0x41) | 18 × PWM servo channels |
| IMU | LSM6DSO (I2C 0x6B) | 6-axis orientation |
| Foot contact × 6 | FSR402 | ADC1 on main ESP32-S3 (2×3 headers beside servo columns) |
| Charger | BQ25887 | 2S LiPo charge from USB-C (no PowerPath: charge with the power switch open) |
| Servo buck | TPS56C215 (12 A) | Single 5.5 V V_SERVO plane |
| ToF 5 V | TPS563200 | +5V_TOF buck (replaces AMS1117) |
| Power switch | JST-VH 2-pin (J_SW_EXT1) | External switch or wire-loop plug = ON |
| Camera | OV3660 / OV2640 | DVP 24-pin FPC |
| ToF | Sipeed MaixSense A010 | 3D depth sensing |

---

## License

MIT — see [LICENSE](LICENSE).
