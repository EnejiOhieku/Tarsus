# Tarsus main board

Rev 1.0 controller for the 18-DOF Tarsus hexapod. KiCad 10, 4 layers, 86 × 68 mm. **Not ordered or tested yet.**

<p align="center">
  <img src="fabrication/tarsus_main_board_3D.png" alt="Main board, 3D view" width="80%" />
</p>
<p align="center">
  <img src="fabrication/tarsus_main_board_Top.png" alt="Main board, top" width="48%" />
  <img src="fabrication/tarsus_main_board_Bottom.png" alt="Main board, bottom" width="48%" />
</p>

## What is on it

| Function | Part |
|:---|:---|
| Main and vision MCUs | 2 × ESP32-S3-WROOM-1U-N8R2 |
| Servo outputs | 2 × PCA9685, 18 headers |
| Servo power | TPS56C215, 5.54 V, 12 A |
| Logic and depth sensor power | 2 × TPS563200, 3.3 V and 5 V |
| Charger | BQ25887, 2S, from USB-C |
| IMU | LSM6DSO |
| Foot sensors | 6 inputs on the main MCU's ADC1 |
| Vision | 24-pin camera connector, MaixSense A010 connector, dimmable camera light (about 0.55 W) |
| Gas | MQ-4 connector with its own 5 V supply, read by the vision MCU |
| Power switch | P-MOSFET AON6403, turned on by a small external switch |
| USB | One USB-C, switched between the two MCUs |
| Protection | 15 A battery fuse, 3 A balance lead fuse, TVS diode, USB ESD, 330 Ω in every servo signal |

Pins, connectors, servo channels and **safety rules** are in the [hardware reference](../../docs/hardware.md). First power-on is in [Board bring-up](../../docs/bring-up.md).

## Before you order

- [ ] Compare the XT30PW-M polarity marks with the board: pin 1 negative, pin 2 positive.
- [ ] Check the TMPC0605H-2R2MG-D inductor's land pattern and 5 mm height against its drawing.
- [ ] Choose **1 oz inner copper**. The servo supply runs on an inner layer, and the standard 0.5 oz is thinner than the design assumes.
- [ ] Read the open items in the [electrical risk review](reports/2026-12-23-electrical-risk-review.md): 11, 14 to 16, and part of 7.
- [ ] Review the [January 2027 power change](reports/2027-01-01-gas-light-servo-current.md): new fuse, MOSFET switch and the datasheets still to read.
- [ ] Use only the files in this folder. Gerbers from before 23 December 2026 have the battery input reversed.
- [ ] Check every part's rotation in the JLCPCB preview, especially QFN, SOT and electrolytic parts. `Q_SW1`, `Q_LIGHT1`, `U_GAS1`, `J_GAS1`, `J_LIGHT1` and `J_SW_EXT1` are new and have not been seen in the preview yet.

## Fabrication files

In [`fabrication/`](fabrication/):

| File | For |
|:---|:---|
| `tarsus_main_board-gerbers.zip` | Gerbers and drill files |
| `tarsus_main_board-bom-jlcpcb.csv` | JLCPCB parts list, 69 lines |
| `tarsus_main_board-cpl-jlcpcb.csv` | JLCPCB placement, 202 parts |
| `tarsus_main_board-bom.csv`, `-pos.csv` | Generic parts list and positions |
| `tarsus_main_board.step` | 3D model |
| `tarsus_main_board_Schematic.pdf` | Schematic |

**JLCPCB order** (5 PCBs, 2 assembled, all 202 parts): upload the Gerbers, parts list and placement above. JLCPCB places every part, so nothing is left to solder by hand.

`fab_jlcpcb.py` sets the part rotations. They were corrected against JLCPCB's preview in December 2026, before the January 2027 parts were added.

These parts were chosen for that order, and the schematic and board use them too:

| Part | Ordered part | Why |
|:---|:---|:---|
| `LED_RGB_MAIN1` | WS2812B-V6 (C52917433) | The old LED needs 3.5 V or more, the board supplies 3.3 V |
| `J_TOF1` | JST BM04B-SRSS-TB (C160390) | The previous part is out of stock |
| `SW_USB_MODE_1` | MSK13C02 (C2681567) | Stand-in for C&K PCM13SMTR. Pin 3 is common on both, according to Hanxia's MSK13C02 drawing. Test it with a multimeter |
| `C_VREG5_10A_1` | 4.7 µF 16 V (C19666) | Shares a part already on the board |
| `C_SERVO_BULK1` | 220 µF (C881921) | Same |
| `R_NEO1` | 300 Ω (C23025) | Same |
| `R_LED_5V5` | 1 kΩ (C21190) | Same |

`jlcpcb_saver/` holds the exact files uploaded in December 2026 (`*-merged-all-v6led.csv`), for the board **before** the January 2027 changes. Do not order from them. The other files there and in `jlcpcb_full/` are earlier quotes. They use the out-of-stock `J_TOF1` part, so do not order from them.

**JLCPCB settings:** 4 layers, 86 × 68 mm, 1.6 mm, 1 oz inner copper, standard assembly on the top side. Minimum track and space 0.15 mm, vias 0.6/0.3 mm.

## Changing the board

Rebuild everything, including the DRC and ERC reports:

```bash
bash electronics/tarsus_main_board/scripts/export_fab.sh
```

It needs `kicad-cli` and KiCad's Python. Set `KICAD_PY` if that Python is not in the default AppImage location. It takes several minutes.

**Layers:** `F.Cu` signals and parts, `In1.Cu` solid ground with no routing, `In2.Cu` servo supply and battery areas plus a few short signals, `B.Cu` signals.

Layout rules to keep:

- `VSERVO_BAND_KEEPOUT` (y 33.5 to 39.5 mm) keeps the servo supply continuous to both servo banks. Do not route through it.
- `tarsus_main_board.kicad_dru` allows one known courtyard overlap, at `C_BAT3`.
- `scripts/silk_cleanup.py` generates the silkscreen. Edit labels there, or they will be overwritten.

| Script | Does |
|:---|:---|
| `export_fab.sh` | Builds all fabrication files and reports |
| `fab_jlcpcb.py` | JLCPCB parts list and placement, called by the script above |
| `silk_cleanup.py` | Silkscreen labels |
| `gen_3d_models.py` | 3D models missing from KiCad's library |
| `pcb_query.py`, `pcb_plot.py` | Inspect copper in a region |
| `gridroute*.py`, `hand_items.py`, `rip.py`, `clean_dangling.py`, `via_cleanup.py`, `route_freerouting.py` | Routing helpers |

The other scripts generated early schematics and are kept for history. Running them can overwrite current work.

## Verification

| Check | Result |
|:---|:---|
| [DRC](reports/tarsus_main_board-drc.rpt) | 0 violations, 0 unconnected, 0 schematic mismatches |
| [ERC](reports/tarsus_main_board-erc.rpt) | 0 errors, 3 warnings |
| [Electrical risk review](reports/2026-12-23-electrical-risk-review.md) | All 5 must-fix faults fixed, some lower risks open |
