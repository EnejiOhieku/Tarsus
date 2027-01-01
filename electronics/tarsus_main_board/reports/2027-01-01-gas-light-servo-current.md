# Gas sensor, camera light, servo protection and more servo current (2027-01-01)

Changes to the Rev 1.0 board before its first order. Nothing here has been measured: voltages, currents and temperatures are **calculated** unless a line says otherwise. The board passes DRC (0), unconnected (0) and schematic parity (0), and ERC has 0 errors.

## What changed

| Part | Before | Now | Why |
|:---|:---|:---|:---|
| Gas sensor | None | `J_GAS1` for an MQ-4, 5 V supply `U_GAS1`, 25 kΩ load, read on vision MCU GPIO8 | Finds gas leaks |
| Camera light | None | `J_LIGHT1`, about 0.18 A, switched by `Q_LIGHT1` from vision MCU GPIO42 | Pictures in dark pipes, brightness set with the exposure |
| Servo signals | Direct from the PCA9685 | 330 Ω in each of the 18 lines | Closes item 13 of the [December review](2026-12-23-electrical-risk-review.md) |
| Power switch | All battery current through the rocker and a 10 A plug | P-MOSFET `Q_SW1` on the board, rocker carries under 1 mA | The rocker type is rated 3 to 6 A, which was the real limit |
| `F1` | 10 A | 15 A, same size and place class | Lets the converter deliver its 12 A |
| `C_PCA2` | 10 µF 0805 | 10 µF 0603 | Makes room for the resistors |

The servo converter, its inductor, the charger and the battery connector are unchanged.

## Servo current

| Stage | Limit |
|:---|:---|
| XT30 | 15 A (rating) |
| `F1` | 15 A for hours (rating). **About 10 A all the time**: its maker asks for less when warm, and the maker of an equal fuse for 70 % of the rating |
| `Q_SW1` AON6403 | 4.3 mΩ at most: about 0.5 W at 11 A, up to 28 °C warmer than the air |
| TPS56C215 | **12 A (rating)**. Its `MODE` resistors, 200 k and 10 k, select the 12 A limit |
| Inductor | 10 A for a 40 °C rise (rating), about 58 °C at 12 A all the time |

About 11 A from a 7.4 V battery gives 12 A at 5.54 V. **That is for bursts of minutes.** All the time, the fuse allows about 10 A from the battery, which gives about 11 A at 5.54 V. Losses in the copper at that load, 1 oz and 60 °C:

| Path | Voltage drop |
|:---|:---|
| Battery plug to fuse | 8 mV |
| Fuse to `Q_SW1` | 14 mV |
| `Q_SW1` to converter | 26 mV |
| Converter to servos | 50 mV on average, 79 mV at worst |

The old board could be wired for 10 A at the fuse, but the rocker would have been overloaded well before that. The usable figure rises from what the rocker allows (3 to 6 A from the battery) to the converter's 12 A at 5.54 V. Short peaks are what the robot needs: the simulated walk does not use 12 A continuously.

**18 stalled servos still ask for more than 12 A.** The firmware's limits and the converter's own current limit remain necessary.

## Please review

The fuse is a safety part, and the project's rules ask for a second person to check it.

The parts were compared with their makers' datasheets on the same day, by the same tool that chose them. That does not replace the second person.

- [ ] **`F1`, LUTE LTC1206-2150TS (C52988559).** The prosemi 1206FA-15A chosen first is out of stock; this one is from the same series as the 10 A fuse before and has the same ratings. Datasheet: breaks 150 A at 32 V and 300 A at 24 V, carries 15 A for at least 4 hours, and opens within 5 s only from **52 A**. So it protects against a short circuit, not against a servo that draws 20 to 50 A through a damaged wire. A 10 A fuse of this series opens from 35 A. Decide whether that is acceptable, or go back to 10 A (about 7 A all the time).
- [ ] **Battery.** One that cannot give more than 300 A into a short circuit, and wire that is fine at 15 A or more: 16 AWG or thicker.
- [ ] **`Q_SW1` AON6403.** Datasheet Rev 2.1: source on pins 1 to 3, gate on 4, drain on 5 to 8, gate limit ±20 V. The board connects the source to the battery and the drain to the load, so its diode blocks when it is off. Still to compare: the land pattern.
- [ ] **`U_GAS1` SPX3819 5 V.** Datasheet: 180 mV typical and 450 mV at most are lost at 150 mA, and about 0.46 to 0.54 V are there. In the worst case the sensor gets slightly less than 5 V. About 20 °C warmer than the air at 0.2 A.
- [ ] **MQ-4.** The Winsen product page gives a heater of 28 ± 3 Ω and at most 1 W, so up to 0.2 A at 5 V, which the supply can give. The load resistance is free to choose. Its full datasheet could not be opened.
- [x] **Rotation of every new part.** Four were wrong and are corrected, see `scripts/check_order.py`. Still look at the preview.
- [ ] **First power-on.** Measure the voltage across `Q_SW1`, its temperature and the fuse's temperature while the load rises in steps.

## How it was checked

- KiCad 10.0.9: DRC, ERC and schematic parity. One rule was added for `J1`: the locating pins of KiCad's own USB footprint are 0.185 mm from its ground pads, which this KiCad version reports and the earlier one did not. The part and its position are unchanged.
- Copper drops: each net's tracks, pours and vias solved as a resistor network on a 0.1 mm grid.
