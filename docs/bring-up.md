# Board bring-up

First power-on of a new main board. Use a current-limited bench supply, not a battery. Leave servos, camera and depth sensor unplugged until their step. Pins and connectors are in the [hardware reference](hardware.md).

Stop at any step that fails. No board has been through this list yet, so treat the expected values as calculated.

## 0. Unpowered

- [ ] Pin 1 and orientation are right on every IC and both ESP32 modules.
- [ ] Polarity is right on the electrolytic capacitors, LEDs and `D_TVS1`.
- [ ] XT30: pin 1 is GND, pin 2 is battery positive. Compare with the marks on the connector.
- [ ] No solder bridges on the USB-C or camera connectors.
- [ ] None of these is shorted to GND: `VBAT`, `VBAT_SW`, `V_SERVO`, `+3V3`, `+3V3_VIS`, `+5V_TOF`, `+5V_GAS`, `CAM_AVDD`, `CAM_DVDD`, `VBUS`.

## 1. Power

- [ ] Set 7.4 V with a 100 mA limit on `J_BAT1`, switch open. Current is close to zero and `VBAT_SW` is 0 V. If not, `Q_SW1` is placed or soldered wrongly: stop.
- [ ] Close `J_SW_EXT1`. If the supply hits its limit only briefly at start-up, raise the limit slightly and retry.
- [ ] Measure the rails:

| Rail | Expect |
|:---|:---|
| `V_SERVO` | 5.54 V ± 0.1 |
| `+3V3`, `+3V3_VIS` | 3.3 V |
| `+5V_TOF` | about 5 V |
| `+5V_GAS` | 5.0 V |
| `CAM_AVDD` | 2.8 V |
| `CAM_DVDD` | 1.2 V |

- [ ] Nothing is hot.
- [ ] Lower the supply slowly from 8.4 V. `V_SERVO` should switch off near 6.1 V and return near 6.9 V. Note where it starts to sag.

## 2. USB

- [ ] With `SW_USB_MODE_1` on the main MCU, it appears on the computer.
- [ ] With the switch on the vision MCU, it appears too.
- [ ] Reset and boot buttons work on both.
- [ ] A test program drives the status LED (GPIO17), RGB LED (GPIO48) and buzzer (GPIO21).

## 3. I2C

- [ ] A scan on SDA GPIO8, SCL GPIO9 finds 0x40, 0x41, 0x6A and 0x6B.
- [ ] The IMU answers `WHO_AM_I` with 0x6C, and its interrupt reaches GPIO18.

## 4. Charger

- [ ] Switch **open**, 2S pack on the XT30 and balance plug, USB-C supply rated 5 V, 3 A. The charger assumes 3 A is available, so a weak port may drop out.
- [ ] The OK light shows good input and the CHG light shows charging.
- [ ] Pack voltage rises, cells stay balanced, and the charger stays at a safe temperature. Do not leave it unattended.

## 5. Servos

- [ ] Raise the limit to 2 A. Connect **one** MG90S to `J_L1_C1`.
- [ ] Drive `SERVO_OE` (GPIO14) low. Sweep driver 0x40, channel 8 from 1.0 to 2.0 ms at 50 Hz.
- [ ] Test all 18 headers one at a time against the [channel table](hardware.md#servo-channels).
- [ ] Load several servos. Watch `V_SERVO` on an oscilloscope and check converter temperature. Its stability is only calculated, so also do a load-step test.
- [ ] Raise the load in steps towards 12 A, and stay above 10 A from the battery for a minute at most. At each step measure the voltage across `Q_SW1` and feel for heat at `Q_SW1`, `F1`, the inductor and the battery plug.

## 6. Vision

- [ ] Check which way the camera cable's contacts face, then capture a frame.
- [ ] Check the depth sensor's plug size and wire order **before** connecting it, then read a frame.
- [ ] Send data both ways between the MCUs and pulse `VISION_SYNC`.
- [ ] Obstacle stop, before the robot walks: `status` on the vision console says *follows the ground*. Put the robot on its stand at walking height and look at `status` on the main console. Nothing ahead: *way clear*. A wall, a box of 5 cm and a thin post, each 25 cm ahead: *at* that distance. A ramp of 10°: nothing. Repeat in sunlight and with a dark and a shiny thing. Note what the sensor does closer than 20 cm.
- [ ] Camera light: connect the LED to `J_LIGHT1`, drive GPIO42 high and measure the LED current. Expect about 0.18 A. It is off while the vision MCU is in reset.

## 7. Sensors

- [ ] Each foot sensor reads near full scale with no load and drops when pressed.
- [ ] `VBAT_SENSE` reads about 2.08 V with 8.4 V on the battery input.
- [ ] Gas sensor: with nothing on `J_GAS1`, GPIO8 reads about 0 V. Connect the MQ-4, check that `+5V_GAS` stays at 5 V, and wait until the reading settles. Note that value as clean air. Then hold a **damp alcohol wipe** near the sensor: the reading rises. Do not test with open gas.

Record the measurements, then replace the calculated values in these docs.
