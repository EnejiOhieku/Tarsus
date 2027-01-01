# tarsus_vision_firmware

ESP-IDF firmware for the vision MCU (`U8`): the ROS 2 node `/tarsus_vision`. It sends video, depth and the gas reading, lights the camera's view, and warns the main MCU about obstacles and gas.

**State: complete in software, never run on hardware.** It builds for the ESP32-S3. Its network half passes tests against real ROS 2 as a Linux program with made-up pictures.
The camera, depth sensor, gas sensor, light, UART link and real frame rates are untested.

## What it does

| Stream | Path |
|:---|:---|
| `/camera/image/compressed` | JPEG from the camera, sent as it is. Default 640×480, at most 15 per second |
| `/depth/image_raw` | Raw 100×100 bytes from the MaixSense A010 over UART, sent as they are. `8UC1`, distance = value × `depth.unit_mm` |
| Obstacle distance | From every depth frame, over UART to the main MCU, which then refuses to walk forward |
| `/gas` | `tarsus_msgs/Gas` from the MQ-4, twice a second and at once when its state changes. Also over UART to the main MCU, which beeps |
| `/camera/light` | How bright the light is, 0 to 1 (`std_msgs/Float32`), twice a second |

- Only the newest picture is sent. On slow Wi-Fi the rate drops, the delay does not grow.
- The depth sensor and the obstacle check run on the other core from the network, so Wi-Fi cannot delay them.
- Settings are ROS 2 parameters, saved in flash: `ros2 param list /tarsus_vision`.

> [!NOTE]
> The A010's packet format comes from [Sipeed's ROS driver](https://github.com/sipeed/MaixSense_ROS). That pixel 0 means "no echo" and 255 "too far" is assumed. Check it on the sensor before you rely on the obstacle stop.

## Gas and light

| Parameter | Default | What it does |
|:---|:---|:---|
| `gas.alarm` | 1000 ppm | The alarm starts after 1 s above this, and ends after 3 s below 70 % of it |
| `gas.clean` | 0 | The sensor's resistance in clean air in kΩ. 0: the robot takes the cleanest air since it was switched on |
| `light.mode` | `auto` | `auto`, `on` or `off` |
| `light.brightness` | 100 % | The most it may use |

- The state is `NO_SENSOR`, `WARMING` (1 to 4 minutes after switching on), `CLEAR` or `ALARM`. Switch the robot on in clean air.
- **The ppm value is an estimate** from the curve in the data sheet, not a calibration. Use it to see where there is more gas and where there is less. It reacts to other gases too. Never use it to decide that a place is safe.
- On `auto` the light gets brighter when the camera would need a longer exposure or more gain than usual, and dims again in daylight. It is off while the camera or the network is off.

## Build and flash

```bash
git submodule update --init        # zenoh-pico
cd software/tarsus_vision_firmware
idf.py set-target esp32s3
idf.py build flash monitor
```

Set `SW_USB_MODE_1` to the vision MCU first. The console is on USB, because GPIO43 and 44 are the link to the main MCU.

In the console: `wifi "<name>" "<password>"` stores the network. `status` shows what is running.

The robot looks for the router at `net.router`, then at the Wi-Fi gateway (a phone hotspot running Lair), then by multicast. `router <address:port>` in the console sets `net.router`; `router auto` clears it.

## See it

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 topic hz /camera/image/compressed
ros2 run rqt_image_view rqt_image_view /camera/image/compressed
ros2 param set /tarsus_vision camera.quality 20
```

## Test without hardware

```bash
cmake -S tests/host -B build_native && cmake --build build_native -j
VISION_HOST=build_native/vision_host pytest tests        # in a sourced ROS 2 workspace
```

## Files

| File | What it is |
|:---|:---|
| `main/camera.c`, `main/depth.c`, `main/gas.c`, `main/light.c`, `main/link.c` | The hardware |
| `main/vision_node.c` | Topics and parameters |
| `main/ros_node.c` | A small ROS 2 node on zenoh-pico |
| `main/network.c`, `main/settings.c` | Wi-Fi, router, clock, saved settings, console |
| `components/zenoh_pico` | zenoh-pico 1.9.0 and its settings |
| `../tarsus_core` | Messages, parameters, sensor and link formats |
