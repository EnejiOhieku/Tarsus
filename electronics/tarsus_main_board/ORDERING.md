# Ordering the main board

How to order Rev 1.0 from JLCPCB, step by step: 5 boards, 2 of them with all 202 parts soldered. **It has not been ordered yet**, and no board of this design has been tested.

Checked on 1 January 2027: all 69 part numbers were in stock, the placement file agreed with JLCPCB's own footprints, and the parts for 2 boards cost about 65 US dollars at single prices. Boards, assembly, shipping and tax come on top. JLCPCB shows the real price before you pay.

## 1. Decide first

A mistake here costs the whole order. Have a second person look at these.

- [ ] **The power changes of January 2027**, above all the 15 A fuse: [what to check](reports/2027-01-01-gas-light-servo-current.md#please-review).
- [ ] **Open items of the [electrical risk review](reports/2026-12-23-electrical-risk-review.md):** 11, 14 to 16, and part of 7.
- [ ] **The inductor.** Compare the land pattern and the 5 mm height of the TMPC0605H-2R2MG-D with its drawing, and with the space under the lid.
- [ ] **The battery plug.** The XT30 on your battery must have minus where the board says pin 1. JLCPCB's drawing of the part agrees with the board: 1 is minus, 2 is plus.

## 2. Check again on the day

Stock changes daily. This compares parts list, placement, board and stock, and orders nothing:

```bash
cd electronics/tarsus_main_board
"$KICAD_PY" scripts/check_order.py          # KiCad's Python, see README. --boards 5 if you assemble all
```

It must end with *Parts, placement and stock are all right*. If a part has run out, see [step 6](#6-if-a-part-is-missing).

## 3. Upload the board

On [jlcpcb.com](https://jlcpcb.com) choose **Order now** and upload `fabrication/tarsus_main_board-gerbers.zip`. Set:

| Setting | Value | Why |
|:---|:---|:---|
| Layers, size | 4, 86 × 68 mm | Read from the file. If it shows something else, stop |
| Quantity | 5 | The smallest number |
| Thickness | 1.6 mm | |
| Surface finish | ENIG | Flat pads for the small chips. Lead-free HASL also works |
| Outer copper | 1 oz | |
| **Inner copper** | **1 oz** | **JLCPCB's default is 0.5 oz.** The servo supply runs on an inner layer |
| Smallest via | 0.3 mm hole, 0.6 mm pad | No extra cost |
| Confirm production file | Yes | You see what they will make |
| Everything else | As it is | |

## 4. Add the assembly

Switch on **PCB Assembly**:

| Setting | Value | Why |
|:---|:---|:---|
| PCBA type | **Standard** | The ESP32 modules, the motion sensor and the status LED are not offered in Economic |
| Side | Top | There is nothing on the back |
| Quantity | 2 | |
| **Edge rails and fiducials** | **Added by JLCPCB** | Standard assembly needs them, and at least 70 × 70 mm. The board is 68 mm wide |
| Remove the edge rails after assembly | Yes | It must fit into the body. Costs extra. Or cut them off yourself, away from the parts |
| Confirm parts placement | Yes | They ask when something looks turned |

Then upload from `fabrication/`:

- **BOM:** `tarsus_main_board-bom-jlcpcb.csv`
- **CPL:** `tarsus_main_board-cpl-jlcpcb.csv`

All 69 lines must be found and ticked. The name in the list and JLCPCB's name differ for a few parts, and that is right:

| In the list | JLCPCB says | |
|:---|:---|:---|
| TPS563200_3V3_3A | TPS563201DDCR | The newer type with the same pins and the same divider values |
| 1uH_12A | BMRA000606301R0MA1 | |
| FB_100R_0.8A | GZ2012D101TF | |
| SW_SP3T | MSK13C02 | See the README |

## 5. Look at the preview

The preview shows every part on the board. Zoom in and compare the mark for pin 1 on the part with the mark on the board. Seen from above, with the USB port at the bottom:

| Part | Where | Pin 1 is |
|:---|:---|:---|
| `U1`, `U8` ESP32 | Top middle and top left | Top left, antenna sockets at the top |
| `U_BUCK_10A_1` servo converter | Middle | Bottom right |
| `U3` charger | Middle left | Top left |
| `U5` servo driver | Middle | **Bottom right** |
| `U6` servo driver | Left | **Top left** |
| `U7` motion sensor | Left of the middle | Top left |
| `Q_SW1` power switch | Right of the battery plug | Bottom right |
| `U_GAS1` gas sensor supply | Right edge | Bottom right |
| `U_ESD1` beside the USB port | Bottom | Bottom left |
| `U_USB_SW_1` | Left of the middle, low | Top left |
| `U_REG_3V3`, `U_REG_5V_TOF1`, `U_CAM_AV1`, `U_CAM_DV1` | Left edge, top right | Top left |
| `LED_RGB_MAIN1` | Right edge | Top left |
| `C_SERVO_BULK1` large capacitor | Top right | Plus at the left |
| `C_SERVO_BULK2` | Left edge | Plus at the top |
| `C_VBAT1` | Right | Plus at the bottom |
| `D_TVS1` | Right | Band at the left |
| `J_GAS1`, `J_LIGHT1`, `J_SW_EXT1` white plugs | Right | Their outline must match the one on the board |
| `J_BAT1`, `J4`, `J1` | Bottom | The openings look outward |

If a part is turned although the script was content, trust the picture, turn it there, and tell us: then the script is wrong.

## 6. If a part is missing

| Part | May be replaced by |
|:---|:---|
| Resistors, small capacitors | Any of the same value, size, and at least the same voltage and tolerance |
| `F1` LTC1206-2150TS | prosemi 1206FA-15A (C2838894), the same ratings. Nothing with other ratings |
| `J_TOF1`, `U1`, `U8` | Nothing. Few were left: 78 and 89. Wait, or buy them at LCSC and have them sent in |
| Servo converter, inductor, charger, `Q_SW1` | Nothing without reading datasheets and a review |

Enter the new number in the field `LCSC` of the schematic **and** the board, then run `scripts/export_fab.sh` and the check again. Do not change only the CSV: the next export would undo it.

## 7. While you wait

The board is only one of the [parts you need](../../docs/assembly.md#parts). Not on it, and to be bought elsewhere: antennas, camera, depth sensor, gas sensor, light, foot sensors, servos, battery, switch and their leads.

When it arrives, **do not connect the battery or a servo**. Follow the [bring-up guide](../../docs/bring-up.md) from its first line.
