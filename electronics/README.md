# Tarsus — Electronics

KiCad PCB design files for all Tarsus electronic hardware.

## Boards

| Board | Status | Description |
|:---|:---|:---|
| `tarsus_main_board` | ✅ Rev 3.0 | Main locomotion + vision controller (dual ESP32-S3) |

## tarsus_main_board

> 18-DOF Hexapod controller — dual ESP32-S3-WROOM-1U, BQ25886 2S fast charger, triple USB-C, DVP camera, MaixSense A010 ToF, dual 5A buck servos.

**Open project**: [`tarsus_main_board/tarsus_main_board.kicad_pro`](tarsus_main_board/tarsus_main_board.kicad_pro)

**Quick specs:**

| Parameter | Value |
|:---|:---|
| Dimensions | 110 × 90 mm, 4-layer |
| MCUs | ESP32-S3-WROOM-1U (locomotion) + ESP32-S3-N8R8 (vision) |
| Servo channels | 18 DOF via dual PCA9685 (I2C 0x40 / 0x41) |
| Power | BQ25886 2S charger, dual XL4015 5A buck |
| ERC / DRC | ✅ 0 errors, 0 violations |

See [`tarsus_main_board/README.md`](tarsus_main_board/README.md) for full details.
