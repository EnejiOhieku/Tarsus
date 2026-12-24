# Tarsus software architecture

Status: **superseded on 2026-12-24** by the [software design](2026-12-24-software-design.md). Kept as a record; do not build from it.

**Why:** the only full software plan is in the project proposal (18 December, sections 3.5 and 3.6). It leaves five things
open: who commands the legs, how data fits Zenbedded, how depth reaches ROS 2, how the app connects, and what "joint state" means.
This spec settles them. Where it disagrees with the proposal or the README, this spec is the newer decision.

## Decisions

| # | Decision | Reason |
|---|---|---|
| D1 | IK, gait and all safety logic run on the main MCU. | The robot must stop safely with no network. |
| D2 | One owner commands the robot at a time: the app or ROS 2. A stop from either is always obeyed. | Two sources must never blend. |
| D3 | ROS 2 link is Zenbedded **Tier 2**, one schema for joints and sensors. | Tier 1 can publish only `JointState` today. |
| D4 | The app connects to the vision MCU by WebSocket, which relays over the UART. **Confirmed.** | The phone works without a laptop or a Zenoh router. |
| D5 | Depth and video leave the vision MCU over Wi-Fi. The UART carries only small messages. | A full depth stream does not fit the UART. |
| D6 | Joint state is the **commanded** angle, and is documented as such. | The servos have no position feedback. |
| D7 | ROS 2 Lyrical, Zephyr v4.4.2, ESP-IDF 5.x. | Zenbedded tests Lyrical and Zephyr v4.4.2; Jazzy is not validated. |

## System

```mermaid
flowchart LR
    APP["Tarsus Lair<br/>phone or desktop"]
    subgraph Robot["Robot"]
        VIS["Vision MCU<br/>ESP-IDF"]
        MAIN["Main MCU<br/>Zephyr + Zenbedded"]
        HW["Servos, IMU, feet,<br/>battery, gas pod"]
    end
    subgraph Laptop["Laptop (optional)"]
        RT["Zenoh router"]
        RC["ros2_control"]
        VB["tarsus_vision_bridge"]
        TOOLS["RViz, rosbag, teleop"]
    end
    APP <-->|"WebSocket: commands, telemetry"| VIS
    VIS -->|"MJPEG video"| APP
    VIS <-->|"UART: commands, telemetry, obstacle"| MAIN
    MAIN <-->|"I2C, ADC"| HW
    MAIN <-->|"Zenoh, Tier 2"| RT
    RT <--> RC
    VIS -->|"depth, video"| VB
    RC <--> TOOLS
    VB --> TOOLS
```

Both MCUs join the same WPA2 network as Wi-Fi stations; a phone hotspot is enough in the field. Anyone on that network can
drive the robot, so do not use an open or shared network.

| Component | Path | Owns |
|---|---|---|
| Main firmware | `software/tarsus_firmware` | Motion, safety, power monitoring, ROS 2 link |
| Vision firmware | `software/tarsus_vision_firmware` | Camera, depth, obstacle distance, app gateway |
| ROS 2 workspace | `software/tarsus_ros` | Host controllers, depth bridge, logging |
| App | `software/tarsus_lair` | Operator interface |
| Simulation | `software/tarsus_sim` | Reference for IK and gait |
| Interface files (new) | `software/interfaces` | Zenbedded schema and UART message definitions, one copy each |

## Command authority

### Modes

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> STANDING: arm
    STANDING --> WALK: body command
    WALK --> STANDING: zero velocity
    STANDING --> JOINT: joint stream (ROS 2 only)
    JOINT --> STANDING: stream ends
    STANDING --> SITTING: sit, owner lost, low battery
    WALK --> SITTING: owner lost, low battery
    JOINT --> SITTING: owner lost, low battery
    SITTING --> DISARMED: seated
    DISARMED --> FAULT: fault
    STANDING --> FAULT: fault
    WALK --> FAULT: fault
    JOINT --> FAULT: fault
    FAULT --> DISARMED: cleared by operator
```

- **DISARMED:** servo outputs off (`SERVO_OE` high). A 10k pull-up holds this state through reset.
- **Arm:** the robot must be on its belly. Servo positions are unknown, so legs are enabled one at a time at the seated pose, then the
  robot stands. Expect a small jump per leg.
- **WALK → SITTING** always finishes the stop first, so all six feet are down before sitting.
- **FAULT** latches. Servos hold the last safe pose if the I2C bus works; otherwise outputs go off.

### Ownership rules

1. A source becomes owner by asking for control while nobody owns the robot.
2. The app can take over from ROS 2. ROS 2 cannot take over from the app.
3. The owner must send a **sequence number that changes**. If it is unchanged for 300 ms, the owner is lost.
4. `STOP` from any source, or the app's stop button, ends motion whoever owns the robot.
5. Ownership never returns by itself after a loss. The operator must ask again.

Rule 3 checks the number, not packet arrival, on purpose. The Zenbedded host plugin republishes its last command every cycle, so
packets keep arriving after a joystick node dies. The sender may only advance the number while its own input is fresh.

### Link-loss timing

The proposal requires "stops and sits within 1 s". Running `gait.py` with the stop starting at 40 different points in the gait gave:

| Walking speed | Worst stop, normal ramp 0.25 m/s² | Worst stop, link-loss ramp 0.5 m/s² |
|---|---|---|
| 0.05 m/s | 0.58 s | 0.48 s |
| 0.08 m/s | 0.70 s | 0.54 s |
| 0.12 m/s | 0.86 s | 0.62 s |

With the 300 ms timeout and the faster ramp, the robot stops within **0.92 s**. Sitting takes about another second.
The test criterion becomes: **stopped within 1 s, seated within 2 s.** The 0.5 m/s² ramp still needs a tilt check in MuJoCo.

## Main MCU firmware

| Module | Rate | Job |
|---|---|---|
| `kinematics` | called | Leg IK, joint limits, `femur + tibia >= -60 deg`. Pure C, no Zephyr |
| `gait` | called | Tripod first, then wave and ripple. Pure C, no Zephyr |
| `motion` | 50 Hz | Highest-priority application thread: mode, gait, IK, servo write |
| `imu` | 200 Hz | LSM6DSO read and orientation filter |
| `feet` | 200 Hz | Six ADC1 channels, contact with hysteresis |
| `authority` | in `motion` | Owner, sequence timeout, mode changes |
| `vision_link` | event | UART framing to the vision MCU |
| `ros_link` | 100 Hz | Zenbedded client, state and command mapping |
| `slow` | 1 Hz | Gas pod, charger status, LED. Battery is sampled at 10 Hz |

- Only `motion` writes to the servos. Every other module publishes its latest value, and `motion` reads it without blocking.
- Kinematics and gait port `gait.py`. Its Python output is the test reference.
- `Unreachable` never reaches the servos: commands are clamped first, and a failed IK holds the last valid pose and counts an error.
- Servo output, IMU, charger and gas pod share one I2C bus. At 400 kHz, updating all 18 servos takes about 1.7 ms of each 20 ms cycle.
- Servo trim and direction are stored in flash per channel and set from the Zephyr shell.
- Zenbedded's planned executor is not finished, so this design uses plain Zephyr threads and does not wait for it.

### Safety limits

| Condition | Action |
|---|---|
| Owner lost for 300 ms | Fast stop, sit, disarm |
| Battery below 7.0 V for 2 s | Warn: buzzer, LED, telemetry |
| Battery below 6.6 V for 2 s | Stop, sit, disarm |
| Obstacle closer than 0.30 m | Block forward velocity; other directions still work |
| No obstacle message for 500 ms | Block forward velocity unless the operator overrides it |
| Tilt above 30 deg for 200 ms | Fault |
| Three failed I2C servo writes in a row | Fault, outputs off |
| Main loop stalls for 200 ms | Hardware watchdog reset, which turns servos off |

- 6.6 V sits above the servo converter's calculated cut-off of about 6.1 V, so the robot can still sit under its own power.
- The robot cannot switch itself off. After a low-battery sit the electronics keep draining the pack until someone opens the power switch.
- The depth sensor cannot see closer than 0.2 m. An obstacle that disappears below that range stays latched until the robot backs away.
- Voltage and tilt values are starting points to confirm on the bench.

## ROS 2 link (Zenbedded Tier 2)

Checked against Zenbedded `origin/master` at `5f12f89` (2026-12-16). Pin that commit or a later release, not a branch.

One schema file, `software/interfaces/tarsus_schema.yaml`, generates both sides.

**State, main MCU to ROS 2, 166 bytes at 100 Hz**

| Component | Fields | Type | Bytes |
|---|---|---|---|
| 18 joints, `joint_coxa_rf` … `joint_tibia_lr` | `position` (commanded) | float32 | 72 |
| `imu` | orientation x y z w, angular velocity x y z, linear acceleration x y z | float32 | 40 |
| `foot_rf` … `foot_lr` | `load` (raw, 0 to 1) | float32 | 24 |
| `battery` | `voltage` | float32 | 4 |
| `gas` | `left`, `right` (relative) | float32 | 8 |
| `obstacle` | `distance` | float32 | 4 |
| `status` | `mode`, `owner` | uint8 | 2 |
| `status` | `faults`, `state_seq`, `command_seq_echo` | int32 | 12 |

**Command, ROS 2 to main MCU, 102 bytes at 100 Hz**

| Component | Fields | Type | Bytes |
|---|---|---|---|
| `control` | `mode`, `gait` | uint8 | 2 |
| `control` | `seq` | int32 | 4 |
| `base` | `vx`, `vy`, `wz`, `height`, `roll`, `pitch` | float32 | 24 |
| 18 joints | `position` | float32 | 72 |

- **`mode` 0 means "no request".** The host plugin sends zeros when it activates. Without this rule, starting ROS 2 would command
  every joint to zero.
- `mode` 1 is stop, 2 is sit, 3 is stand, 4 is body velocity, 5 is joint stream.
- `command_seq_echo` lets the host measure round-trip time. `state_seq` shows lost or stale data, because the plugin keeps returning
  the last state after the link dies. An unmerged Zenbedded branch (`tier2-dotted-field-names`) adds a state timeout; use it once merged.
- Set `CONFIG_ZENBEDDED_TIER2_MAX_RX_BUFFER_SIZE=128`; the default of 64 is smaller than the command. The 256-byte state and command
  buffers are large enough.
- The orientation has no magnetometer, so yaw drifts.

### Host controllers

| Controller | Claims | Input |
|---|---|---|
| `joint_state_broadcaster` | nothing | Joint positions for RViz |
| `tarsus_state_broadcaster` (new) | nothing | Publishes IMU, feet, battery, gas, obstacle and status |
| `tarsus_body_controller` (new) | `control/*`, `base/*` | `cmd_vel` and body pose |
| `tarsus_joint_controller` (new) | `control/*`, 18 joints | Joint trajectory stream for gait experiments |

Both command controllers claim `control/*`, so `ros2_control` itself refuses to run them together. The stock
`forward_command_controller` cannot replace the joint controller, because it does not send the mode or sequence number.

### Frames

`base_link`, `gait.py` and the schema use the CAD frame: **+Y forward, +X right**. ROS `cmd_vel` uses +X forward, +Y left.
`tarsus_body_controller` is the only place that converts: `vx = -cmd.y`, `vy = cmd.x`, `wz` unchanged, and
roll and pitch swap in the same way.
The URDF gets an extra frame, `base_forward`, for tools that expect the ROS convention.

## Vision MCU firmware

| Task | Output |
|---|---|
| Camera | MJPEG over HTTP, target 10 fps or more at 640 × 480, at most two viewers |
| Depth reader | Frames from the MaixSense A010 |
| Obstacle | Nearest distance in the robot's path, sent on every depth frame |
| Depth stream | Binary WebSocket to `tarsus_vision_bridge` |
| App gateway | WebSocket for commands and telemetry |

**Depth rates.** One 100 × 100 frame is 10,000 bytes, and the sensor's limit is 19 fps.

| UART speed | 100 × 100 | 50 × 50 |
|---|---|---|
| 115,200 (current scaffold) | 1.1 fps | 4.6 fps |
| 921,600 | 9.2 fps | sensor limit |
| 2,000,000 | sensor limit | sensor limit |

Start at 921,600 baud with 50 × 50 at 15 fps, enough for obstacle stop. Move to 2 Mbaud for full resolution once the cable is proven.
These are line-rate limits; real rates will be slightly lower.

- `tarsus_vision_bridge` turns depth into `PointCloud2` and MJPEG into `CompressedImage`, so rosbag records both.
- A video or depth client must never delay the obstacle or app tasks. Drop frames instead of queueing them.
- If the vision MCU resets, the main MCU sees missing messages: an app owner is lost, and forward motion is blocked.

## Link between the MCUs

UART at 921,600 baud. Main GPIO15 (TX) connects to vision GPIO44 (RX), and main GPIO16 (RX) to vision GPIO43 (TX).
The schematic net names are from the vision side.

Frame: `type (1) | seq (1) | length (1) | payload | CRC-16`, COBS-encoded with a zero byte between frames. Payloads are packed
little-endian structs from one shared header, `software/interfaces/tarsus_link.h`. A version number is exchanged at start-up, and a
mismatch blocks arming from the app.

| Message | Direction | Rate |
|---|---|---|
| `APP_COMMAND` | vision to main | 20 Hz while the app is owner |
| `OBSTACLE` | vision to main | every depth frame |
| `VISION_STATUS` | vision to main | 1 Hz |
| `TELEMETRY` | main to vision | 10 Hz |
| `HELLO` (version) | both | at start-up and on request |

- GPIO43/44 are the vision chip's boot-log pins, so the main MCU will see text at every vision reset. The CRC rejects it. The vision
  console must move to USB.
- `VISION_SYNC` (GPIO4) stays reserved. The UART is fast enough for now.

## App

- One WebSocket for JSON commands and telemetry, plus one MJPEG connection for video.
- Commands name directions in words (`forward`, `right`, `turn`), so the app never deals with frames.
- Commands go out at 20 Hz while the joystick is held, zero velocity when released. Losing focus or closing the app sends a stop.
- One app client can hold control. Others can watch.
- The app shows who owns the robot and why it last stopped.

## Testing

| Level | What it proves |
|---|---|
| Host unit tests | C kinematics and gait match `gait.py` within 0.01 deg on recorded cases |
| Zephyr `native_sim` | Ownership, timeouts, battery and fault rules, with simulated time |
| Link tests | UART decoder survives corrupted, truncated and boot-log input |
| Schema test | Generated struct sizes are 166 and 102 bytes on both sides |
| MuJoCo | Stop ramp, wave and ripple gaits, tilt limits |
| Dev board with one leg | Servo timing, I2C errors, loop jitter while Wi-Fi is busy |
| Robot | Proposal Table 3, with the changed link-loss criterion |

## Build order

1. **Motion core:** port kinematics and gait to C with host tests. Needs no hardware or network.
2. **Safety core:** modes, ownership and timeouts on `native_sim`.
3. **Dev board:** servo output, calibration, IMU, feet, one leg.
4. **ROS 2 link:** schema, Zenbedded client, host controllers, RViz.
5. **Vision:** camera, depth, obstacle, UART link.
6. **App:** gateway, joystick, telemetry, video.
7. **Later:** wave and ripple gaits, body levelling, foot-contact adaptation, gas pod.

Steps 4 and 5 can run in parallel after step 2.

### Fix in the existing scaffolds first

- [ ] `tarsus_vision_firmware/sdkconfig.defaults`: quad PSRAM, not octal. The board has the N8R2 module (2 MB).
- [ ] `tarsus_vision_firmware`: main-MCU UART pins in comments, N8R8 references, console to USB, depth no longer over the UART.
- [ ] `tarsus_firmware/README.md`: IMU, I2C, battery and UART pins are from an older board.
- [ ] `tarsus_firmware/src/main.c`: remaining MPU-6050 and GPIO10 comments, and swapped PCA9685 addresses in the loop comment.
- [ ] `tarsus_firmware/west.yml`: Zephyr v4.4.2 and Zenbedded instead of the commented-out Zenoh-Pico entry.
- [ ] Root `README.md`: the architecture diagram shows the old bridge.

## Changes from the proposal

| Proposal | This spec |
|---|---|
| Zenbedded Tier 1 first, Tier 2 if needed | Tier 2 from the start |
| App grouped with the ROS 2 station, over Zenbedded | App connects through the vision MCU |
| Stops and sits within 1 s | Stopped within 1 s, seated within 2 s |
| `forward_command_controller` for joint experiments | Custom joint controller with mode and sequence |
| Depth 100 × 100 at 20 fps | 50 × 50 at 15 fps first; sensor maximum is 19 fps |
| Joint limits +/-45, +/-60, -90 to +30 deg | v1 CAD limits +/-30, +/-90, -60 to +90 deg |
| Executor for slow work | Plain Zephyr threads until Zenbedded's executor exists |

## Not confirmed

- **Wi-Fi and motion on one core:** Zephyr runs this firmware on a single ESP32-S3 core. Measure servo-loop jitter under Wi-Fi load early.
- **Step-over of 3 cm:** the simulated gait lifts 18 mm. IK accepts a 35 mm lift at 0.05 m/s, but servo load and stability at that height are untested.
- **Servo update at 100 Hz:** smoother in simulation, but it is unknown whether the MG90S and MG92B accept it.
- **PSRAM size:** 2 MB must hold the camera buffers and Wi-Fi streams. Check before raising video resolution.
- **5 V depth-sensor rail:** it can sag on a low battery, so depth may degrade before the battery warning.
- **Gas position tag:** there is no odometry. Position can only be estimated from commanded velocity, and it drifts.

## Out of scope

Autonomous navigation (Nav2), mapping, over-the-air updates, encrypted control, and board changes.
