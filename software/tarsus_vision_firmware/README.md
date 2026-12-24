# tarsus_vision_firmware

ESP-IDF firmware for the vision MCU (`U8`): the ROS 2 node `/tarsus_vision`. It sends video and depth, and warns the main MCU about obstacles.

**State: complete in software, never run on hardware.** It builds for the ESP32-S3. Its network half passes tests against real ROS 2 as a Linux program with made-up pictures.
The camera, depth sensor, UART link and real frame rates are untested.

## What it does

| Stream | Path |
|:---|:---|
| `/camera/image/compressed` | JPEG from the camera, sent as it is. Default 640×480, at most 15 per second |
| `/depth/image_raw` | Raw 100×100 bytes from the MaixSense A010 over UART, sent as they are. `8UC1`, distance = value × `depth.unit_mm` |
| Obstacle distance | From every depth frame, over UART to the main MCU, which then refuses to walk forward |

- Only the newest picture is sent. On slow Wi-Fi the rate drops, the delay does not grow.
- The depth sensor and the obstacle check run on the other core from the network, so Wi-Fi cannot delay them.
- Settings are ROS 2 parameters, saved in flash: `ros2 param list /tarsus_vision`.

> [!NOTE]
> The A010's packet format comes from [Sipeed's ROS driver](https://github.com/sipeed/MaixSense_ROS). That pixel 0 means "no echo" and 255 "too far" is assumed. Check it on the sensor before you rely on the obstacle stop.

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
| `main/camera.c`, `main/depth.c`, `main/link.c` | The hardware |
| `main/vision_node.c` | Topics and parameters |
| `main/ros_node.c` | A small ROS 2 node on zenoh-pico |
| `main/network.c`, `main/settings.c` | Wi-Fi, router, clock, saved settings, console |
| `components/zenoh_pico` | zenoh-pico 1.9.0 and its settings |
| `../tarsus_core` | Messages, parameters, sensor and link formats |
