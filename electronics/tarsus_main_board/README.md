# Tarsus Main Board (Rev 3.0)

[![KiCad](https://img.shields.io/badge/KiCad-10.0.6-blue.svg)](https://kicad.org)
[![ERC](https://img.shields.io/badge/ERC-0%20errors-brightgreen.svg)](reports/tarsus_main_board-erc.rpt)
[![DRC](https://img.shields.io/badge/DRC-0%20violations-brightgreen.svg)](reports/tarsus_main_board-drc.rpt)
[![Layers](https://img.shields.io/badge/Layers-4-orange.svg)]()

18-DOF Hexapod Robot Controller PCB — part of the **Tarsus** robot project.

## Key Features

- **Dual ESP32-S3**: Main locomotion controller (U1) + Vision coprocessor (U8, 8 MB PSRAM)
- **BQ25886**: 2S LiPo fast charger with PowerPath and USB BC1.2
- **Servo drive**: Dual XL4015 5A buck split-rails (V_SERVO_L / V_SERVO_R)
- **18 servo channels**: Via dual PCA9685 (I2C 0x40 / 0x41), uncrossed PWM routing
- **Vision**: DVP camera (OV3660/OV2640) + Sipeed MaixSense A010 3D ToF (isolated 5V rail)
- **Triple South-edge USB-C**: Charging · Main JTAG · Vision JTAG
- **4-layer stackup**: F.Cu · In1.Cu (GND) · In2.Cu (V_SERVO planes) · B.Cu

## Board Previews

<p align="center">
  <img src="fabrication/tarsus_main_board_3D.png" alt="3D View" width="85%" />
</p>
<p align="center">
  <img src="fabrication/tarsus_main_board_Top.png" alt="Top" width="48%" />
  <img src="fabrication/tarsus_main_board_Bottom.png" alt="Bottom" width="48%" />
</p>

## Open in KiCad

```bash
kicad electronics/tarsus_main_board/tarsus_main_board.kicad_pro
```

## Manufacturing Files

All files in [`fabrication/`](fabrication/):

| File | Description |
|:---|:---|
| `tarsus_main_board-gerbers.zip` | Gerber + drill files (JLCPCB / PCBWay ready) |
| `tarsus_main_board-bom-jlcpcb.csv` | JLCPCB BOM |
| `tarsus_main_board-cpl-jlcpcb.csv` | JLCPCB component placement |
| `tarsus_main_board.step` | 3D STEP model |
| `tarsus_main_board_Schematic.pdf` | Full schematic PDF |

## Verification

- **ERC**: 0 errors, 0 warnings → [`reports/tarsus_main_board-erc.rpt`](reports/tarsus_main_board-erc.rpt)
- **DRC**: 0 violations, 0 unconnected → [`reports/tarsus_main_board-drc.rpt`](reports/tarsus_main_board-drc.rpt)
