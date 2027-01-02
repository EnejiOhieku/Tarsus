# Hardware reference

Main board Rev 1.0. The [schematic](../electronics/tarsus_main_board/fabrication/tarsus_main_board_Schematic.pdf) is the source of truth; if this page disagrees with it, this page is wrong.

- [Safety rules](#safety-rules)
- [Power](#power)
- [Main MCU pins](#main-mcu-pins-u1)
- [Vision MCU pins](#vision-mcu-pins-u8)
- [Servo channels](#servo-channels)
- [I2C addresses](#i2c-addresses)
- [Connectors and controls](#connectors-and-controls)

## Safety rules

- **Charge only with the robot switched off** (`J_SW_EXT1` open). The charger has no power path, so a running robot would load the battery while it charges.
- **There is no reverse-polarity protection.** On the XT30, pin 1 is negative and pin 2 is positive. Check the marks moulded on the real connector.
- **Unplug the battery for storage.** A capacitor on the battery side drains it slowly.
- The fuses protect wiring and connectors. They may not safely break a dead short from a LiPo.

## Power

```mermaid
flowchart LR
    BAT["2S LiPo<br/>XT30"] --> F1["F1 15 A"] --> VBAT
    USB["USB-C"] --> CHG["BQ25887<br/>charger"] --> VBAT
    BAL["Balance plug J4"] --> F2["F2 3 A"] --> VBAT
    VBAT --> SW["P-MOSFET Q_SW1<br/>switched by J_SW_EXT1"] --> VSW["VBAT_SW"]
    VSW --> B1["TPS56C215"] --> VS["V_SERVO 5.54 V"]
    VSW --> B2["TPS563200"] --> V33["+3V3"]
    VSW --> B3["TPS563200"] --> V5["+5V_TOF"]
    V33 --> FB["Ferrite FB1"] --> V33V["+3V3_VIS"]
    V33V --> LDO["2 LDOs"] --> CAMV["Camera 2.8 V, 1.2 V"]
    VS --> LG["SPX3819"] --> VG["+5V_GAS"]
    VS --> LT["R_LIGHT1, R_LIGHT2<br/>Q_LIGHT1"] --> LED["Camera light"]
```

| Rail | Voltage | Feeds |
|:---|:---|:---|
| `VBAT` | up to 8.4 V | Charger, power switch |
| `VBAT_SW` | battery, after the switch | All three buck converters |
| `V_SERVO` | 5.54 V, 12 A converter | 18 servos, camera light, gas sensor supply |
| `+3V3` | 3.3 V, 3 A | Main MCU, servo drivers, IMU, status LED |
| `+3V3_VIS` | 3.3 V | Vision MCU, camera |
| `CAM_AVDD`, `CAM_DVDD` | 2.8 V, 1.2 V | Camera |
| `+5V_TOF` | about 5 V | Depth sensor |
| `+5V_GAS` | 5 V, from `V_SERVO` | Gas sensor |

The servo converter is calculated to switch off near 6.1 V battery and on again near 6.9 V. `+5V_TOF` can sag when the battery is low. If all servos stall together they ask for more than the converter can supply.

The rocker switch only turns on `Q_SW1`, so it and its two wires carry less than 1 mA. The servo current flows through the board: XT30 (15 A), `F1` (15 A), `Q_SW1`, converter (12 A). The converter is the limit for bursts. For longer, stay at 10 A from the battery, about 11 A for the servos: the fuse's maker asks for 70 % of its rating. More than 12 A needs a second converter. Calculated values and open checks are in the [change report](../electronics/tarsus_main_board/reports/2027-01-01-gas-light-servo-current.md).

## Main MCU pins (U1)

ESP32-S3-WROOM-1U-N8R2.

| GPIO | Net | Use |
|:---|:---|:---|
| 1 | `VBAT_SENSE` | Battery voltage, ADC1_CH0 (8.4 V reads about 2.08 V) |
| 2 | `FSR_L1` | Foot RF, ADC1_CH1 |
| 3 | `FSR_L2` | Foot RM, ADC1_CH2 |
| 4 | `VISION_SYNC` | From vision MCU GPIO4 |
| 5 | `FSR_L6` | Foot LR, ADC1_CH4 |
| 6 | `FSR_L5` | Foot LM, ADC1_CH5 |
| 7 | `FSR_L4` | Foot LF, ADC1_CH6 |
| 8 | `I2C_SDA` | I2C bus |
| 9 | `I2C_SCL` | I2C bus |
| 10 | `FSR_L3` | Foot RR, ADC1_CH9 |
| 14 | `SERVO_OE` | Servo outputs: low = on, high = off. Pulled high, so servos stay off at reset |
| 15 | `INTER_UART_RX` | Main MCU **sends** to vision MCU GPIO44 |
| 16 | `INTER_UART_TX` | Main MCU **receives** from vision MCU GPIO43 |
| 17 | | Status LED `D_STAT1` |
| 18 | `MPU_INT` | IMU interrupt INT1 |
| 19 | `MAIN_USB_D-` | USB |
| 20 | `MAIN_USB_D+` | USB |
| 21 | | Buzzer |
| 43 | `UART_TX` | Debug UART, `J_UART1` |
| 44 | `UART_RX` | Debug UART, `J_UART1` |
| 48 | | RGB status LED |

- **`INTER_UART_RX` and `INTER_UART_TX` are named from the vision MCU's side.** On the main MCU, set the UART to TX = GPIO15 and RX = GPIO16. The other way round, both chips drive the same wire.
- The foot sensors have pull-ups: **no load reads near full scale, and pressing lowers the reading.**
- All six use ADC1 because Wi-Fi blocks ADC2.
- GPIO3 is also a JTAG strap pin. Never burn the `STRAP_JTAG_SEL` eFuse.
- Leg numbers in net names: L1 to L3 are RF, RM, RR and L4 to L6 are LF, LM, LR. The `L` means leg, not left.

## Vision MCU pins (U8)

ESP32-S3-WROOM-1U-N8R2: 8 MB flash and 2 MB **quad** PSRAM. The camera pins match the Seeed XIAO ESP32S3 Sense, so its camera pin map works unchanged.

| GPIO | Net | Use |
|:---|:---|:---|
| 1 | `TOF_RXD` | Depth sensor, MCU receives |
| 2 | `TOF_TXD` | Depth sensor, MCU sends |
| 4 | `VISION_SYNC` | To main MCU GPIO4 |
| 8 | `GAS_SENSE` | Gas sensor, ADC1_CH7 |
| 10 | `CAM_XCLK` | Camera clock, through 33 Ω |
| 11 | `CAM_D6` | Camera data |
| 12 | `CAM_D5` | Camera data |
| 13 | `CAM_PCLK` | Camera pixel clock |
| 14 | `CAM_D4` | Camera data |
| 15 | `CAM_D0` | Camera data |
| 16 | `CAM_D3` | Camera data |
| 17 | `CAM_D1` | Camera data |
| 18 | `CAM_D2` | Camera data |
| 19 | `VIS_USB_D-` | USB |
| 20 | `VIS_USB_D+` | USB |
| 38 | `CAM_VSYNC` | Camera |
| 39 | `CAM_SCL` | Camera control bus |
| 40 | `CAM_SDA` | Camera control bus |
| 42 | `CAM_LIGHT` | Camera light: high = on, dim with PWM. Pulled low, so it stays off at reset |
| 43 | `INTER_UART_TX` | Vision MCU sends to main MCU GPIO16 |
| 44 | `INTER_UART_RX` | Vision MCU receives from main MCU GPIO15 |
| 47 | `CAM_HREF` | Camera |
| 48 | `CAM_D7` | Camera data |

**Gas sensor.** An MQ-4 (methane, natural gas) at the front of the robot. On `J_GAS1`, wire its A and one heater pin to 5 V, the other heater pin to GND and B to the signal. The board holds the 25 kΩ load (`R_GAS1` 10 kΩ + `R_GAS2` 15 kΩ). GPIO8 sees 0.6 of the sensor voltage, so 3.0 V at most. A reading near 0 V means that no sensor is connected. The heater takes about 150 mA all the time.

The MQ-4 needs minutes to warm up and is not calibrated. It shows where gas is and whether it gets stronger. **It is not a safety instrument: never use it to decide that a place is safe.** The robot is not explosion-proof, so do not run it where gas can reach an explosive level.

**Camera light.** One white LED, 3 V type, 1 W or less, on `J_LIGHT1`. `R_LIGHT1` and `R_LIGHT2` set about 0.18 A, which is about 0.55 W in the LED (calculated). No resistor is needed at the LED.

## Servo channels

Every servo header: pin 1 GND, pin 2 `V_SERVO`, pin 3 signal. Each signal passes a 330 Ω resistor, named after its header (`R_L1_C1` for `J_L1_C1`), which protects the driver from a shorted or wrongly plugged servo. Channels are PCA9685 outputs.

| Leg | Driver | Coxa | Femur | Tibia |
|:---|:---|:---|:---|:---|
| RF | U5, 0x40 | `J_L1_C1` ch 8 | `J_L1_F1` ch 7 | `J_L1_T1` ch 6 |
| RM | U5, 0x40 | `J_L2_C1` ch 5 | `J_L2_F1` ch 4 | `J_L2_T1` ch 3 |
| RR | U5, 0x40 | `J_L3_C1` ch 2 | `J_L3_F1` ch 1 | `J_L3_T1` ch 0 |
| LF | U6, 0x41 | `J_L4_C1` ch 0 | `J_L4_F1` ch 1 | `J_L4_T1` ch 2 |
| LM | U6, 0x41 | `J_L5_C1` ch 3 | `J_L5_F1` ch 4 | `J_L5_T1` ch 5 |
| LR | U6, 0x41 | `J_L6_C1` ch 6 | `J_L6_F1` ch 7 | `J_L6_T1` ch 8 |

The right side counts down and the left side counts up. Femur servos are MG92B; coxa and tibia servos are MG90S.

## I2C addresses

| Address | Part |
|:---|:---|
| 0x40 | PCA9685 `U5`, right legs |
| 0x41 | PCA9685 `U6`, left legs |
| 0x6A | BQ25887 charger `U3` |
| 0x6B | LSM6DSO IMU `U7` |

## Connectors and controls

| Ref | What | Pins, from 1 |
|:---|:---|:---|
| `J1` | USB-C: charging, and data for the MCU chosen by the USB switch | |
| `J_BAT1` | Battery, XT30 | GND, battery + |
| `J4` | Battery balance, JST-XH | GND, middle tap, battery + |
| `J_SW_EXT1` | Power switch, JST-PH. Closed = on, less than 1 mA | Gate of `Q_SW1`, GND |
| `J_CAM1` | Camera, 24-pin 0.5 mm FPC | See schematic |
| `J_TOF1` | Depth sensor, JST-SH | `+5V_TOF`, GND, `TOF_RXD`, `TOF_TXD` |
| `J_GAS1` | Gas sensor MQ-4, JST-PH | `+5V_GAS`, GND, signal |
| `J_LIGHT1` | Camera light, JST-PH | LED +, LED − |
| `J_FSR_R1` | Right feet | RF, GND, RM, GND, RR, GND |
| `J_FSR_L1` | Left feet | LF, GND, LM, GND, LR, GND |
| `J_I2C1` | I2C expansion | `+3V3`, GND, SCL, SDA |
| `J_UART1` | Debug UART | `+3V3`, GND, TX, RX |
| `SW_USB_MODE_1` | USB data to main MCU, vision MCU or off | |
| `SW1`, `SW2` | Main MCU reset, boot | |
| `SW_RST_VIS1`, `SW_VIS_BOOT1` | Vision MCU reset, boot | |

> [!WARNING]
> `J_LIGHT1` and `J_SW_EXT1` take the same 2-pin plug. Label the cables. Swapped, the LED can turn the robot on, and the switch overloads the light's resistors.

> [!WARNING]
> Measure the depth sensor's plug before connecting it. The board has a 1.0 mm JST-SH, but sources disagree on the sensor's connector pitch and wire order.
