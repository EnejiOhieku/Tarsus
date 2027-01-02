# tarsus_firmware

Zephyr firmware for the main MCU (`U1`). It moves the robot, keeps it safe, and is the ROS 2 node `/tarsus`.

**State: complete in software, never run on hardware.** It builds for the ESP32-S3, and passes tests against real ROS 2 when built as a Linux program with simulated sensors.
Loop timing under Wi-Fi load, memory use at run time, and every pin are still to be proven on the board.

## What it does

- Walks with tripod, ripple, wave or custom gaits, from `/cmd_vel` or `/tarsus/body_command`.
- Keeps the body level with the IMU.
- Reports commanded joint angles, IMU, foot loads, battery and status.
- Beeps: once a second when the battery is low, four quick ones a second when the vision MCU reports gas. `gas.buzzer` turns the gas one off.
- Offers every setting as a ROS 2 parameter, and saves it.
- Does not walk forward when the vision MCU sees something in the way, or is silent. For that it tells the vision MCU its tilt and height. [How the stop decides](../tarsus_vision_firmware/README.md#obstacle-stop).
- Stops and sits by itself when commands stop, the battery is low or the connection drops. No message can command a single joint.

Interface, modes and safety limits: [software design](../../docs/superpowers/specs/2026-12-24-software-design.md).

## Build and flash

Setup is in [Getting started](../../docs/getting-started.md#main-firmware). `west patch apply` is required: it adds ROS services to Zenbedded, which has none yet.

```bash
west build -b esp32s3_devkitc/esp32s3/procpu software/tarsus_firmware
west flash
west espressif monitor
```

Set `SW_USB_MODE_1` to the main MCU first. The console is on USB.

> [!WARNING]
> For the first tests keep the robot on a stand with its legs free, and use a current-limited supply. Follow the [bring-up guide](../../docs/bring-up.md).

## First use

All of this is typed into the USB console. `tarsus status` shows what the robot sees.

1. **Wi-Fi.** `wifi cred add -s "<name>" -k 1 -p "<password>"`, then reset. It is stored on the robot and cannot be read back over the network.
2. **Servos.** Arming is refused until this is done. For each of the 18:
   - `tarsus servo move rf femur 0` powers only that servo and drives it to its zero pose. Zero is femur level, shin vertical, coxa straight out.
   - `tarsus servo set rf femur 1500 + 1000` sets the pulse at zero in µs, the direction, and the pulse change for 90°. The defaults are assumed values.
   - Check the direction with a small angle: positive femur raises the knee, positive tibia swings the foot outward.
   - `tarsus servo off`, and when all are right, `tarsus servo calibrated yes`.
3. **IMU.** Stabilisation stays off until this is done. With the robot flat and still, type `tarsus imu flat`. Lift the front by about 30°, hold it for 3 s and type `tarsus imu front_up`.

## Drive it

Start a router with `ros2 launch tarsus_bringup tarsus.launch.py`, or start the Lair app, which is a router too. With both, they link and it does not matter which one the robot picks. A plain `rmw_zenohd` works only if you give the robot its address, because it does not answer the robot's search. The robot tries the `net.router` parameter, then the Wi-Fi gateway, then multicast.
If it finds none, type `tarsus router <address:port>` in the console; `auto` clears it.

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 service call /tarsus/arm std_srvs/srv/Trigger
ros2 service call /tarsus/stand std_srvs/srv/Trigger
ros2 run tarsus_bringup teleop
ros2 param set /tarsus gait.type wave
ros2 service call /tarsus/stop std_srvs/srv/Trigger
ros2 service call /tarsus/emote tarsus_msgs/srv/Emote "{name: hula}"
```

- `tarsus_bringup teleop` sends commands all the time a key is held. `teleop_twist_keyboard` sends one per key press, and the robot stops after 0.3 s of silence, so it walks smoothly only with a fast keyboard repeat.
- After those 0.3 s the robot stands still with its servos on and walks on when commands come back. After 5 s without any it sits and switches the servos off. `safety.command_timeout` and `safety.lost_timeout` can only be made shorter.
- After `stop`, call `stand` before walking again. `sit` sits down; a second `sit` switches the servos off.
- Parameters are saved the next time the robot is switched off with `sit`, `sit`, or sits down by itself.

## Test without hardware

```bash
west build -b native_sim/native/64 software/tarsus_firmware -d build_native
TARSUS_FIRMWARE=build_native/zephyr/zephyr.exe pytest software/tarsus_firmware/tests     # in a sourced ROS 2 workspace
```

For a robot that visibly walks, use the [simulator](../tarsus_sim/README.md#the-simulated-robot).

## Files

| File | What it is |
|:---|:---|
| `../tarsus_core` | Kinematics, gait, stabilisation, safety, messages |
| `src/robot.c` | The motion (50 Hz) and sensor (200 Hz) threads |
| `src/ros_link.c` | ROS 2 topics, services, parameters, reconnection |
| `src/board_tarsus.c`, `src/wifi.c`, `src/vision_link.c` | The real board |
| `src/board_native.c` | A simulated board |
| `src/store.c`, `src/console.c` | Saved settings, USB commands |
| `boards/*.overlay` | Pins |
| `zephyr/patches` | Changes to Zenbedded and zenoh-pico |
