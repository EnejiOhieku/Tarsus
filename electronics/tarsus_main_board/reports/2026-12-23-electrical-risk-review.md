# Tarsus main board: electrical risk review (2026-12-23)

**Status: items 1-6, 8-10 and 12 are fixed on branch `electronics/board-electrical-fixes`; item 7 is partly fixed.** The fixed board passes DRC (0), unconnected (0) and schematic parity (0), ERC has 0 errors, and the fabrication files were regenerated. Items 11 and 13-16 are still open. The tables further down describe the board as it was before the fixes.

## Fixes applied

| # | Change | Result |
|---|---|---|
| 1 | `J_BAT1` pad 1 is now `GND`, pad 2 is `VBAT_IN`. | Matches the `-` and `+` printed by the footprint. Still to check on a real connector. |
| 2 | EN divider `R_EN1` 43k / `R_EN2` 9.1k. | About 1.5 V at 8.4 V. On near 6.9 V, off near 6.1 V (calculated). |
| 3 | `VBAT_SW` poured on F, B and In2 from the switch to the buck, with 11 vias joining the layers on the way and 8 at the VIN pins. | At 9 A: 0.22 V and 2.0 W before, 0.04 V and 0.38 W after (0.5 oz inner copper). |
| 4 | `C_VBAT1` 220 uF 16 V polymer on `VBAT`. | Same hot-plug model: 16-19 V before, 8.4-9.5 V after. BAT limit is 12 V. |
| 5 | `F1` is 10 A and sits right after the XT30. `F2` 3 A is in the `J4` positive lead. | Both positive inputs from the pack are fused at the connector. The balance mid tap is not. |
| 6 | `C_BAT5`, `C_BAT6` and `C_BAT7` moved to the pins, PMID, SW and SNS poured. | Pin to capacitor pad: 1.9 mm (PMID) and 1.8 mm (SNS). |
| 7 | `C_TOF_IN1` moved to the ToF buck. | 20 mm before, 2.3 mm after. **Not fixed:** 5 V can still sag when the pack is low. |
| 8 | 1.2 mm 3.3 V trunks to U1 and FB1, 1.0 mm from FB1 to U8. | With 0.4 A and 0.7 A loads: U1 loses 24 mV (was 178). U8 loses 32 mV plus the ferrite (was 214). |
| 9 | `C_SERVO_BULK2` moved beside the left headers, `V_SERVO` strips on F and B, pinch removed. | At 10 A the left bank drops 50 mV or less (was up to 135). The right bank is nearly unchanged at up to 115 mV. |
| 10 | VREG5 4.7 uF beside the pin, MODE divider 200k / 10k (FCCM, 400 kHz), `L_SERVO_10A_1` 2.2 uH, soft start 47 nF, feed-forward 150 pF, about 460 uF output. | Within the 500 uF limit. See the inductor note below. |
| 12 | `CAM_XCLK` rerouted, 33 ohm `R_XCLK1` at U8. | No length within 0.6 mm of `CAM_PCLK` (was 16 mm). It is 13 mm longer and changes layer 6 times. |

### Still to confirm

- **Inductor:** TI lists 3.3 uH at 400 kHz, but a 3.3 uH part rated for 10 A does not fit. 2.2 uH keeps the output filter inside TI's range by calculation. The new part's land pattern was not checked against its own drawing, and it is about 5 mm tall (the old one was 3 mm).
- **Buck stability** needs a load-step test on the bench.
- **Fuses:** a shorted LiPo can exceed what these fuses are rated to interrupt (150 A for `F1`, 50 A for `F2`). They protect wiring and connectors, not against a dead short in every case.
- **Storage:** `C_VBAT1` leaks a little, so unplug the pack when storing the robot.
- **Inner copper:** order 1 oz.
- **Silkscreen:** `C_VBAT1` leaves no room for the right rear (RR) leg tag and some joint letters. RR is the bottom three rows of the right servo header.

## Must fix before ordering

| # | Fault | Evidence | Fix |
|---|---|---|---|
| 1 | **Battery input is reversed.** `J_BAT1` pad 1 is `VBAT`, pad 2 is `GND`, but pad 1 is the negative pole. | Footprint prints `-` beside pad 1 and `+` beside pad 2. KiCad's XT30U and XT60PW use the same order. The angled (negative) end of the 3D model is on the pad 1 side: `xt30_mating_face.png`. | Swap the two nets on `J_BAT1` and re-route. Check against the `+` moulded on a real XT30PW-M. |
| 2 | **Servo buck EN is over its limit.** `U_BUCK_10A_1` pin 15 is tied directly to `VBAT_SW` (6.0-8.4 V). | TPS56C215 datasheet 5.1: EN absolute maximum 6.5 V. | Divider from `VBAT_SW`: 43k top, 9.1k bottom. EN is then about 1.5 V at 8.4 V, and the buck gets a low-battery cutoff (on near 7.0 V, off near 6.2 V, calculated). |
| 3 | **Servo buck feed is too thin.** All battery current crosses an In2 neck at x 58.8-67.0, y 45.0-46.3, about 0.75 mm wide at the worst point. Two 0.3 mm vias near the buck then carry 4.5 A and 3.2 A. | Copper solve at 9 A, 0.5 oz inner: 0.22 V drop, 2.0 W lost in copper, about 800 A/mm2. Rough local rise is of the order of 100 C. See `vbat_sw_neck_in2.png`. | Pour `VBAT_SW` at least 5 mm wide on two layers, 10 or more vias at the buck VIN pins, 1 oz inner copper. 1 oz alone halves the loss, which is not enough. |
| 4 | **Plugging in the battery can overvoltage the charger.** `VBAT` has 22 uF ceramic and no TVS (`D_TVS1` is after the switch). | LC model with 0.1-0.4 uH leads and 30 mohm: 16-19 V peak. BQ25887 BAT absolute maximum is 12 V. | Add 100-220 uF, 16 V or higher, ESR about 0.1-0.15 ohm on `VBAT` at the connector. Same model then peaks at 8.3-9.6 V. |
| 5 | **The fuse does not protect the weakest parts.** `F1` is 22 A. `J_SW_EXT1` (JST VH) is rated 10 A with AWG16. Everything before `F1` is unfused, including `J4`. With J4 connected and the XT30 loose, servo current flows through a 3 A JST XH contact. | Netlist, JST ratings. | Fuse 10-15 A, placed directly after the XT30. Add a small fuse in the `J4` positive lead. Use a switch connector rated above the fuse. |

Faults 1 and 5 combine badly: with J4 connected as well, the reversed XT30 shorts the pack through the board with no fuse in the path.

## High

| # | Risk | Evidence | Fix |
|---|---|---|---|
| 6 | **Charger switching loops** can ring, radiate and overstress the SW pin (13 V maximum). | PMID capacitor `C_BAT5` is reached by about 16 mm of mostly 0.2 mm track. SNS capacitors are 4-5 mm away on 0.15 mm track. TI ranks these as layout priorities 1 and 2. | Move `C_BAT6`, `C_BAT7` and `C_BAT5` against the pins, use pours. |
| 7 | **ToF buck has no local input capacitor.** `C_TOF_IN1` is 20 mm from VIN. | Placement. Also, TI's 65 % duty limit gives a 7.8 V minimum input for 5 V out, so the 5 V rail may sag for much of the discharge. | Put 10 uF at pins 3 and 1. Confirm the ToF accepts a sagging rail, or use a buck-boost. |
| 8 | **3.3 V rail is thin: brownout and Wi-Fi reset risk.** There is no 3.3 V pour, only 0.15-0.3 mm track. | Solve with assumed peaks of 0.4 A (U1) and 0.7 A (vision): U1 loses 0.20 V. U8 loses 0.22 V plus the ferrite, leaving about 3.0 V, the ESP32-S3 minimum. | 3.3 V pour or 1 mm+ track, feed FB1 directly from the regulator, widen the 0.15 mm SW track. |
| 9 | **Servo rail neck and bulk.** The left bank is fed through a pinch at x 10-11, y 41.5-44.2. Both 470 uF capacitors sit on the right side. | Solve at 10 A: up to 0.14 V drop at the left bank, 1.1 W copper loss. | Move the In2 signal track that cuts the plane there, put one 470 uF beside the left headers. |
| 10 | **Servo buck support parts are off the datasheet.** VREG5 has 2.2 uF (4.7 uF required). MODE is grounded, which is not a listed setting. Inductor is 1 uH (3.3 uH at 400 kHz). Output is about 1000 uF (500 uF maximum). | TPS56C215 pin table, tables 6-3 and 7-2. | 4.7 uF on VREG5. MODE divider for FCCM at 400 kHz (corrected from 800 kHz: the 310 ns minimum off-time would need about 7.4 V in at 800 kHz, but only about 6.3 V at 400 kHz). Raise `C_SS_10A_1` to 47 nF to cut start-up inrush. Check stability on the bench. |

## Medium

| # | Risk | Fix |
|---|---|---|
| 11 | Camera supply capacitors are far from the connector: AVDD 29 mm, DVDD 39 mm. Expect image noise or sensor resets. | 100 nF + 1 uF at `J_CAM1` pins 4 and 10. |
| 12 | `CAM_XCLK` and `CAM_PCLK` run side by side within 0.5 mm for 16 mm on B.Cu. Crosstalk can cause torn frames. | Separate them or put a GND track between them, add 33 ohm in series at U8 XCLK. |
| 13 | 18 PWM lines have no series resistors. A miswired or failed servo puts 5.54 V on a PCA9685 pin (5.5 V maximum). | 220-470 ohm in each line. |
| 14 | Vision reset line is about 146 mm long with its capacitor 20 mm from U8. Noise or ESD can cause resets. | Capacitor at U8 pin 3, shorten the route. |
| 15 | The charger measures board temperature, not the pack. It defaults to a 3 A input limit, and firmware cannot lower that because the MCU is off while charging. | NTC on the pack. Pull PSEL high (500 mA) by default, or sense CC. |
| 16 | Buzzer has no flyback diode. NeoPixel is on 3.3 V (similar parts need 3.5 V or more) with its capacitor over 40 mm away. PCA9685 U5 has its nearest capacitor 10.6 mm away. | Add the diode, move the capacitors, use a 3.3 V rated LED. |

## Checked and acceptable (before the fixes)

- DRC 0, ERC 0 errors, 0 unconnected, 0 parity. Gerber copper from 2026-12-09 matches the current board, so **Gerbers from before 2026-12-23 contain every fault above**.
- Ground: In1 is a solid plane. At 10 A the shift between any two ground points checked is about 11 mV or less.
- Servo buck heat: about 1.5 W estimated at 10 A, roughly 45 C rise on TI's test board. Acceptable once fault 3 is fixed.
- USB is 12 Mbit/s full speed, so the analyzer's length-mismatch and layer-change errors do not matter here.
- USB mode switch wiring (terminal 3 is common), the CC resistors and the TPS563200 EN pins (19 V rating) are correct.
- The IMU is 11 mm from the charger inductor and 19 mm from the servo inductor. The I2C pull-ups are fine.
- `SERVO_OE` passes the servo switch node for 7 mm. Low risk while the MCU drives it.

## Method and limits

- Tools: kicad-cli 10.0.6 DRC/ERC, kicad and emc skill analyzers, and a custom DC resistance solve of the filled copper (0.05-0.2 mm grid, 0.5 oz inner, 20 um via plating). Grid changes moved the servo-rail results by up to about 20 %.
- The 9 A figure is near worst case. Eighteen MG90S at 0.7-0.9 A stall ask for 12-16 A, more than the buck can supply, so a multi-leg stall drops the servo rail. Typical walking current should be nearer 4-5 A.
- Datasheets read: TPS56C215, TPS563200, BQ25887. PCA9685, JST, fuse, inductor and NeoPixel figures came from search summaries.
- Estimates, not measurements: hot-plug peaks, temperature rise, crosstalk and 3.3 V load currents.
- Not done: SPICE (no simulator installed), component lifecycle audit, radiated EMC, and any test on real hardware.
