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

## Order it

**[How to order, step by step](ORDERING.md)**, with everything to check first. Use only the files in this folder: Gerbers from before 23 December 2026 have the battery input reversed.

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

JLCPCB places every part, so nothing is left to solder by hand. `fab_jlcpcb.py` sets the part rotations. They were corrected in JLCPCB's preview in December 2026, and on 1 January 2027 `check_order.py` compared all of them with JLCPCB's footprints. That found four new parts turned wrongly, now corrected.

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
| `check_order.py` | Parts, rotations and JLCPCB's stock today, before ordering |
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
