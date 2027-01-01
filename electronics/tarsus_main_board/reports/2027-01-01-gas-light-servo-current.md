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
| `F1` | 15 A (rating). A fuse should carry less than its rating all the time |
| `Q_SW1` AON6403 | 4.3 mΩ at most: about 0.5 W at 11 A |
| TPS56C215 | **12 A (rating), now the lowest limit** |
| Inductor | 10 A for a 40 °C rise (rating), about 58 °C at 12 A all the time |

About 11 A from a 7.4 V battery gives 12 A at 5.54 V. Losses in the copper at that load, 1 oz and 60 °C:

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

- [ ] **`F1`, prosemi 1206FA-15A (C2838894).** The distributor lists 15 A, 32 V. Its datasheet has not been read: check the breaking current and how long it carries 20 A.
- [ ] **Battery wires.** Use wire and a battery that are fine at 15 A or more. The fuse now lets more current flow before it opens.
- [ ] **`Q_SW1`.** Check the AON6403 pin order and land pattern against its datasheet. Gate limit ±20 V (distributor data), the battery gives 8.4 V at most.
- [ ] **`U_GAS1` SPX3819 5 V.** It has about 0.5 V of headroom from `V_SERVO`. Check the dropout at 150 mA and the output capacitor in the datasheet.
- [ ] **MQ-4.** Check the heater current and the allowed load resistance in the Winsen datasheet.
- [ ] **JLCPCB preview.** The rotation of every new part.
- [ ] **First power-on.** Measure the voltage across `Q_SW1`, its temperature and the fuse's temperature while the load rises in steps.

## How it was checked

- KiCad 10.0.9: DRC, ERC and schematic parity. One rule was added for `J1`: the locating pins of KiCad's own USB footprint are 0.185 mm from its ground pads, which this KiCad version reports and the earlier one did not. The part and its position are unchanged.
- Copper drops: each net's tracks, pours and vias solved as a resistor network on a 0.1 mm grid.
