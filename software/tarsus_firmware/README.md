# tarsus_firmware

Zephyr RTOS firmware for the **Tarsus Main Locomotion Controller** (`U1` — ESP32-S3-WROOM-1U).

## Responsibilities

- **IK solver** — 18-DOF hexapod inverse kinematics (6 legs × 3 joints)
- **Servo control** — 50 Hz PWM via dual PCA9685 (I2C 0x40 / 0x41)
- **IMU** — MPU-6050 orientation & angular velocity (I2C 0x68, INT GPIO10)
- **Telemetry** — Battery ADC (GPIO5), status NeoPixel (GPIO48)
- **Vision bridge** — Inter-MCU UART (GPIO43/44) + Frame Sync IRQ input (GPIO4)
- **Transport** — Zenoh-Pico for ROS 2 / `tarsus_ros` communication

## Hardware Map

| Signal | GPIO | Connected to |
|:---|:---|:---|
| I2C SCL | GPIO1 | PCA9685 L/R, MPU-6050 |
| I2C SDA | GPIO41 | PCA9685 L/R, MPU-6050 |
| Frame Sync IRQ | GPIO4 | Vision MCU GPIO21 |
| Battery ADC | GPIO5 | R_DIV1/R_DIV2 |
| CHG_STAT | GPIO6 | BQ25886 STAT |
| CHG_PG | GPIO7 | BQ25886 PG |
| MPU_INT | GPIO10 | MPU-6050 INT |
| USB D-/D+ | GPIO19/20 | J2 (Main USB-C) |
| Inter-MCU TX | GPIO43 | Vision MCU GPIO44 |
| Inter-MCU RX | GPIO44 | Vision MCU GPIO43 |
| NeoPixel | GPIO48 | WS2812B-2020 |

## Prerequisites

- [West](https://docs.zephyrproject.org/latest/develop/west/index.html) ≥ 1.2
- Zephyr v4.1.0 (pinned in `west.yml`)
- ESP32 Zephyr HAL (pulled via west)

## Getting Started

```bash
cd software/tarsus_firmware

# Initialise west workspace (first time only)
west init -l .
west update

# Build for ESP32-S3
west build -b esp32s3_devkitc/esp32s3/procpu .

# Flash via J2 USB-C (Main JTAG)
west flash

# Monitor
west espressif monitor
```

## Project Layout

```
tarsus_firmware/
├── CMakeLists.txt      ← Zephyr app entry
├── prj.conf            ← Kconfig: I2C, PWM, sensor, shell, ADC
├── west.yml            ← Manifest: Zephyr v4.1.0
├── boards/             ← Board-specific overlays (add esp32s3_tarsus.overlay here)
└── src/
    └── main.c          ← IK controller, servo init, IMU, telemetry loop
```
