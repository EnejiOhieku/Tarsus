# tarsus_firmware

Zephyr firmware for the main MCU (`U1`), which will move the robot.

**State: scaffold.** It builds, logs a banner and runs an empty 50 Hz loop. It does not drive servos or read sensors yet.

## Build and flash

See [Getting started: main firmware](../../docs/getting-started.md#main-firmware) for setup. Then, from this folder:

```bash
west build -b esp32s3_devkitc/esp32s3/procpu .
west flash
west espressif monitor
```

Set `SW_USB_MODE_1` to the main MCU before flashing the Tarsus board.

`west.yml` pins Zephyr 4.1.0. The last build check used 4.4.2, the version the draft architecture spec proposes.

The build prints a warning that `LSM6DSO` was set to `y` but got `n`. This is expected until a board overlay describes the IMU.

## Pins

All pins, I2C addresses and servo channels are in the [hardware reference](../../docs/hardware.md#main-mcu-pins-u1).

## To do

- [ ] Devicetree overlay for the Tarsus board (I2C on GPIO8 and 9, IMU, ADC channels)
- [ ] PCA9685 output with `SERVO_OE` held high until the legs are in a known pose
- [ ] Port [`gait.py`](../tarsus_sim/gait.py): leg kinematics and tripod gait
- [ ] IMU, foot sensors and battery voltage
- [ ] Link to the vision MCU
- [ ] Link to ROS 2

Modes, safety limits and message formats are proposed in the [software architecture spec](../../docs/superpowers/specs/2026-12-23-software-architecture-design.md) (draft).

## Files

| File | What it is |
|:---|:---|
| `src/main.c` | Entry point and stubs |
| `prj.conf` | Zephyr configuration |
| `west.yml` | Zephyr version |
