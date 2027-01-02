# Tarsus software design

Status: **approved by the owner, 2026-12-24.** The simulator section was added the same day at the owner's request.
It replaces the [2026-12-23 draft](2026-12-23-software-architecture-design.md). Nothing here has run on hardware.

## Intent

Drive Tarsus from any ROS 2 laptop, or from a phone alone, while the robot balances and stops safely by itself.
Later, a neural network must be able to drive it through the same interface, without ever commanding a joint.

**Goals**
- Main firmware: kinematics, gaits, IMU stabilisation, safety and telemetry on the main MCU, connected to ROS 2 with Zenbedded.
- Vision firmware: camera JPEG and raw 100 × 100 depth, passed through to ROS 2 with as little work as possible.
- Tarsus Lair: operator app that is itself a Zenoh node and works without a laptop.
- Nearly everything configurable at run time, including the gait.
- A simulated robot that looks the same as the real one from the network: motion, video, depth, IMU and foot contacts.

**Not goals:** training or running the neural network, navigation, mapping, over-the-air updates, encrypted control, iOS, the gas pod, foot-contact adaptation, board changes.

**Failure even if it works:** any network path that can command a joint; motion that continues after its commander is gone; vision load that delays the obstacle stop; a simulated number reported as measured.

## Approaches considered

**How ROS 2 reaches the main MCU**

| Approach | Trade-off |
|:---|:---|
| **Direct ROS topics and services, Zenbedded Tier 1 (chosen)** | Teleop and `ros2 param` work with no custom host code. Needs a Zenbedded patch |
| `ros2_control`, Zenbedded Tier 2 (the draft) | Zenbedded's standard route, joint control from the host. Needs custom host controllers, and exposes joints |

**How the app connects**

| Approach | Trade-off |
|:---|:---|
| **Zenoh router inside the app (chosen)** | Phone-only use works, and a laptop can join through it |
| Router as a subprocess | Same result, but Android restricts launching separate programs |
| Peer only | Simplest, but the robot and a laptop cannot reach each other through the app |
| WebSocket through the vision MCU (the draft) | No router, but a second protocol and more work for the vision MCU |

## Decisions

| # | Decision |
|:---|:---|
| D1 | Kinematics, gait, stabilisation and safety run on the main MCU. The robot stops with no network. |
| D2 | Outside commands are body-level only. No message, service or parameter sets a joint angle. |
| D3 | The main MCU appears as the ROS 2 node `/tarsus`, the vision MCU as `/tarsus_vision`. |
| D4 | The app and both MCUs use the ROS 2 (`rmw_zenoh`) key format, so there is one protocol. |
| D5 | Video and depth never cross the link between the MCUs. |
| D6 | Reported joint angles are **commanded** angles; the servos give no feedback. |
| D7 | ROS 2 Lyrical, Zephyr v4.4.2, ESP-IDF 5.x. |

## System

```mermaid
flowchart LR
    subgraph Robot
        MAIN["Main MCU, Zephyr<br/>node /tarsus"]
        VIS["Vision MCU, ESP-IDF<br/>node /tarsus_vision"]
        TOF["A010 depth"] -->|UART| VIS
        CAM["Camera"] --> VIS
        VIS -->|"UART: obstacle, health"| MAIN
    end
    R["Zenoh router<br/>in Lair or on the laptop"]
    MAIN <-->|Wi-Fi| R
    VIS -->|Wi-Fi| R
    R <--> LAIR["Tarsus Lair"]
    R <--> ROS["ROS 2 laptop: teleop,<br/>RViz, later a policy"]
```

**Finding the router.** Each MCU tries, in order: the configured address, the Wi-Fi gateway on port 7447 (this is the phone when it is the
hotspot), then multicast scouting. It retries for ever and reopens the session after a loss; Zenbedded does not reconnect by itself.
Lair looks for a router first and starts its own only if it finds none.

If the phone hosts the router and drops out, the robot stops and sits, and a laptop loses its link too. Anyone on the Wi-Fi network can
drive the robot, so never use an open or shared one.

## ROS interface

Main MCU, node `/tarsus`:

| Name | Type | Direction | Rate |
|:---|:---|:---|:---|
| `/cmd_vel` | `geometry_msgs/Twist` | in | sender's |
| `/tarsus/body_command` | `tarsus_msgs/BodyCommand` | in | sender's, 50 Hz suggested |
| `/tarsus/app/body_command` | `tarsus_msgs/BodyCommand` | in, Lair only | 20 Hz |
| `/joint_states` | `sensor_msgs/JointState` | out | 50 Hz |
| `/imu` | `sensor_msgs/Imu` | out | 50 Hz |
| `/foot_loads` | `tarsus_msgs/FootLoads` | out | 50 Hz |
| `/battery` | `sensor_msgs/BatteryState` | out | 1 Hz |
| `/tarsus/status` | `tarsus_msgs/RobotStatus` | out | 10 Hz and on change |
| `/tarsus/arm`, `/stand`, `/sit`, `/stop`, `/clear_fault` | `std_srvs/Trigger` | service | |
| `/tarsus/app/arm`, `/stand`, `/sit`, `/clear_fault` | `std_srvs/Trigger` | service, Lair only | |

Vision MCU, node `/tarsus_vision`:

| Name | Type | Rate |
|:---|:---|:---|
| `/camera/image/compressed` | `sensor_msgs/CompressedImage`, `jpeg` | target 10 fps or more at 640 × 480 |
| `/depth/image_raw` | `sensor_msgs/Image`, `8UC1`, 100 × 100 | 15 fps |

Both nodes serve the standard ROS 2 parameter services. ROS services over Zenoh are queryables, so this is the queryable support asked for,
and `ros2 param list`, `get`, `set` and `describe` work unchanged.

**`BodyCommand`**

| Field | Meaning |
|:---|:---|
| `vx`, `vy`, `wz` | m/s forward, m/s left, rad/s anticlockwise |
| `height`, `roll`, `pitch` | Body pose, m and rad |
| `gait` | `DEFAULT`, `TRIPOD`, `RIPPLE`, `WAVE`, `CUSTOM` |
| `step_height`, `period`, `duty` | m, s, and the share of the cycle a foot is on the ground |
| `phase[6]` | Each leg's offset, 0 to 1, order `rf rm rr lf lm lr`. Used by `CUSTOM` only |

A pose or step field set to NaN uses the parameter's value. Any other non-finite value rejects the whole message. `/cmd_vel` acts as a
`BodyCommand` with everything except velocity left at the parameters.

**`FootLoads`:** `load[6]`, relative, 0 (none) to 1. The firmware inverts the reading, because pressing lowers the voltage. Not in newtons.

**`RobotStatus`:** mode, owner, fault bits, last stop reason, active gait, whether a command was limited or rejected, stabilisation on or off,
obstacle distance, vision link state, clock-synchronised flag, count of failed servo writes.

**Frames.** The firmware's core uses the CAD frame (+Y forward, +X right). ROS messages use +X forward, +Y left. Only the ROS layer
converts: `cad_vx = -ros_vy`, `cad_vy = ros_vx`, `wz` unchanged. IMU data is published in a new URDF frame, `base_forward`.

**Time.** Stamps come from a configurable SNTP server. Without one they count from boot, and the status flag says so.

## Modes and command authority

```mermaid
stateDiagram-v2
    [*] --> DISARMED
    DISARMED --> SEATED: arm
    SEATED --> RISING: stand
    RISING --> STANDING: up
    STANDING --> WALKING: velocity
    WALKING --> STANDING: zero velocity
    STANDING --> SITTING: sit, stop timeout, low battery
    WALKING --> SITTING: sit, commands lost, low battery
    SITTING --> SEATED: sit asked for
    SITTING --> DISARMED: lost, low battery
    SEATED --> DISARMED: sit again, idle
    DISARMED --> FAULT: fault
    SEATED --> FAULT: fault
    STANDING --> FAULT: fault
    WALKING --> FAULT: fault
    SITTING --> FAULT: fault
    FAULT --> DISARMED: clear_fault
```

- **DISARMED:** `SERVO_OE` high, servos off. A pull-up holds this through reset.
- **arm:** the robot must be on its belly. Servo positions are unknown, so legs are enabled one at a time at the seated pose. Expect a small jump per leg.
- Sitting always finishes the stop first, with all six feet down.
- **FAULT** latches. If the I2C bus works, servos hold the last valid pose; otherwise outputs go off.

**Rules**
1. Whoever arms the robot owns it: `ROS` or `APP`. Commands from the other are ignored.
2. The app can take over from ROS with its own `arm`, which first brings the robot to a stop. ROS cannot take over from the app.
3. `/tarsus/stop` always works, whoever calls it. It stops the robot standing. Velocity commands are then ignored until the owner calls `stand` again, so a teleop node that is still sending cannot restart it.
4. **Walking and no valid command for 300 ms:** stop, sit, disarm.
5. **Standing or seated with no command for 30 s:** sit and disarm. This gives a person time to start teleop after `stand`.
6. Ownership never returns by itself. The operator must arm again. Calling `sit` on a seated robot switches it off and releases control.
7. The ROS side is one source. If teleop and a policy both publish, the user must choose between them, for example with `twist_mux`.

`teleop_twist_keyboard` publishes once per key press, so rule 4 stops the robot between presses. `tarsus_bringup` has a `teleop` that sends all the time a key is held.

**Stop timing.** The stop takes 300 ms to detect, then the speed ramp at 0.5 m/s², then the step fade. In `gait.py` the fade is half a cycle,
which is 0.6 s for a 1.2 s cycle and misses the target. **The fade is therefore capped at 0.4 s.** At 0.12 m/s that is
0.30 + 0.24 + 0.40 = 0.94 s, calculated. Test: stopped within 1 s, seated within 2 s.

## Gait engine

Every gait is the same data: `period`, `duty` and six phase offsets. Named gaits are presets, so adding one adds no motion code.

| Preset | Duty | Phase, `rf rm rr lf lm lr` | Period | Max forward | Feet down |
|:---|:---|:---|:---|:---|:---|
| Tripod | 0.55 | 0, 1/2, 0, 1/2, 0, 1/2 | 0.8 s | 0.170 m/s | 3 |
| Ripple | 0.70 | 0, 3/6, 5/6, 2/6, 4/6, 1/6 | 0.8 s | 0.146 m/s | 4 |
| Wave | 0.84 | 0, 5/6, 4/6, 1/6, 2/6, 3/6 | 1.2 s | 0.086 m/s | 5 |

Maximum speeds are **calculated** from leg reach and joint limits at the default 66 mm body height and 18 mm step. They ignore servo speed and
load. The default speed limits stay lower. A lower body reduces them: at 50 mm the tripod reaches 0.073 m/s, and a 30 mm step does not fit.

What the MCU does to every command, in order:

1. **Reject** non-finite values. The previous valid command stays, but does not refresh the 300 ms timer.
2. **Clamp** each field to its limit.
3. **Check support** for a changed gait. Over a full cycle, at least three feet must be planned on the ground and the body centre must stay at least
   20 mm inside them. A failing gait is refused, the last good one stays, and the status says so.
4. **Scale** velocity down, keeping its direction, until every foot path is reachable.
5. **Smooth.** Velocities and pose are ramped. A leg's timing changes only while that foot is in the air. No command change may move a foot target
   faster than the configured limit.
6. **Joint limits** from `docs/architecture.md`, including femur + tibia >= -60°. A failed solution holds the last valid pose and counts an error.

This makes a bad policy much safer. It cannot guarantee that the robot never tips: the support check assumes level ground and planned contact.

## Stabilisation

- An orientation filter at 200 Hz gives roll and pitch. There is no magnetometer, so yaw drifts and is not used.
- A PI controller tilts the body frame relative to the feet so that measured roll and pitch match the commanded values.
- The correction is limited to ±8° at 15°/s, and reduced further if a leg would run out of reach. The integral stops growing at the limit.
- It runs in STANDING and WALKING and can be switched off. If the IMU stops responding it switches off with a fault bit; walking is then refused.

Target, to be shown in simulation: on a 5° slope the body settles within 1° of level, with no growing oscillation in any preset gait.

## Safety limits

| Condition | Action |
|:---|:---|
| Battery below 7.0 V for 2 s | Warn: buzzer, LED, status |
| Battery below 6.6 V for 2 s | Stop, sit, disarm |
| Obstacle closer than 0.30 m | Block forward motion; other directions work |
| No obstacle message for 500 ms | Block forward motion, unless `safety.require_vision` is false |
| Tilt above 30° for 200 ms | Fault |
| Three failed servo writes in a row | Fault, outputs off |
| Motion loop stalled for 200 ms | Hardware watchdog reset, which turns servos off |

- Each limit has a built-in bound. Parameters can make it stricter, never looser. `safety.require_vision` is the one exception, needed to use the robot without the head.
- The depth sensor cannot see closer than 0.2 m, so an obstacle that vanishes at close range stays blocked until the robot backs away.
- The robot cannot switch itself off. After a low-battery sit, someone must open the power switch.
- Voltage and tilt values are starting points to confirm on the bench.

## Parameters

| Node | Groups |
|:---|:---|
| `/tarsus` | `gait.*` (type, period, duty, step height, custom phases), `body.*` (height, reach), `limits.*` (speeds, ramps), `stabilise.*` (enabled, gains, limits), `safety.*`, `telemetry.*` (rates), `net.*` (router, domain, SNTP) |
| `/tarsus_vision` | `camera.*` (size, quality, fps, enabled), `depth.*` (binning, fps, baud, unit, enabled), `obstacle.*` (region, minimum pixels), `net.*` |

- One table per firmware defines each name, type, default and range. The parameter services and storage are both built from it.
- A value outside its range is refused with a reason, not clamped.
- Changes apply at once and are saved to flash. **The main MCU writes flash only while DISARMED**, because a flash write can stall the motion loop.
- `net.*` applies at the next connection.
- Wi-Fi name and password, and servo trim and direction, are set over USB only. The password can never be read back.

## Shared core

`software/tarsus_core` is a portable C library with no operating system calls. Both firmwares and the simulator compile the same files:
kinematics, gait, stabilisation, modes and safety, parameter tables, ROS message encoding, the link between the MCUs, and the depth-frame parser.

## Main firmware

`software/tarsus_firmware`

| Module | Runs | Job |
|---|---|---|
| `tarsus_core` | called | Everything that decides how the robot moves, tested on a computer |
| `motion` | 50 Hz, highest application priority | The only writer of servo outputs |
| `imu`, `feet` | 200 Hz | Read and filter |
| `power` | 10 Hz | Battery voltage; buzzer and LED |
| `vision_link` | event | UART from the vision MCU |
| `params` | event | Parameter table and flash |
| `ros_link` | 50 Hz and event | CDR messages, topics, services, reconnection |

- `ros_link` can block or die without affecting `motion`. They share only the latest value, never a lock held across a network call.
- Servo output, IMU and charger share one 400 kHz I2C bus. Writing 18 servos takes about 1.7 ms of each 20 ms cycle, calculated.
- Use `zenbedded_transport` directly. `zenbedded_rcl` handles only joint messages, so it is switched off.

**Zenbedded patch.** Checked at `5f12f89` with its `zenoh-pico` branch at `6d398c1`; pin both commits. The transport sends any ROS type listed in its hash table, but
that table has only `JointState`, `JointCommand` and `Imu`, and there is no queryable call. The patch adds the missing type hashes, a service-server
call built on a Zenoh queryable, and a way to detect a lost session. It is kept in the repository and applied with `west patch`. The hashes
must be generated from a ROS 2 Lyrical installation, not typed by hand. Offering it upstream is the owner's choice.

## Vision firmware

`software/tarsus_vision_firmware`, using `esp32-camera` and `zenoh-pico` directly, because Zenbedded supports only Zephyr.

- **Camera:** the sensor makes the JPEG. The firmware adds the ROS header and sends the camera buffer, with no decoding or re-encoding.
- **Depth:** the A010 runs at 100 × 100, 15 fps and 2 Mbaud. Frames are checked, then sent as the raw 8-bit pixels.
- **Obstacle:** nearest distance inside a set region, needing several agreeing pixels. Sent by UART for every depth frame.
- **Dropping:** each stream keeps only its newest frame. A slow network loses frames; it never delays depth reading or the obstacle message, which run on the other core.

| A010 UART speed | Highest 100 × 100 rate, calculated |
|:---|:---|
| 115,200 | 1.1 fps |
| 921,600 | 9.2 fps |
| 2,000,000 | 20 fps |
| 3,000,000 | 30 fps, above the sensor's 19 fps |

Raw depth needs its scale to become metres. The firmware sets the sensor to linear mode, 9 mm per step (range about 2.3 m), and exposes it as `depth.unit_mm`.
A small host node, `tarsus_depth`, turns it into a metric depth image and point cloud for RViz, so the robot does not have to.

## Link between the MCUs

UART at 921,600 baud. Main MCU: TX GPIO15, RX GPIO16. Vision MCU: TX GPIO43, RX GPIO44. Net names are from the vision side.

Frame: `type (1) | seq (1) | length (1) | payload | CRC-16`, COBS-encoded, zero byte between frames. The code is `tc_link` in `tarsus_core`.

| Message | Direction | Rate |
|:---|:---|:---|
| `HELLO` with version | both | at start and on request |
| `OBSTACLE` | vision to main | every depth frame |
| `VISION_STATUS` | vision to main | 1 Hz |

A version mismatch counts as no vision. GPIO43 also carries the vision chip's boot log; the CRC rejects it, and the console moves to USB. `VISION_SYNC` stays unused.

## Tarsus Lair

Kivy, for desktop and Android, in `software/tarsus_lair`.

- **Drive:** joystick, turn, arm, stand, sit, gait choice, and a stop button visible on every screen.
- **See:** video, depth, battery, tilt, foot loads, mode, owner, and why the robot last stopped.
- **Settings:** built from each node's parameter list, so new firmware parameters appear without an app update.
- Commands go at 20 Hz while the app is the owner, with zero velocity when the joystick is released. Closing the app or losing focus calls `stop`.
- Networking sits behind one small interface: the `eclipse-zenoh` Python package, on Android too, where it is compiled from source.
- On Android the router needs a foreground service and a multicast lock.

Tested on a computer: one Python process in router mode passed a 50 kB message between two clients and answered a query. **Not tested on a phone.**
The 1.9.0 Kotlin Android package contains the native libraries for phones; the 1.10.2 package does not, so check where they moved before upgrading.

## Simulated robot

`software/tarsus_sim/robot.py` runs the MuJoCo model with `tarsus_core` as its controller, and appears on the network as `/tarsus` and `/tarsus_vision`.
Teleop, Lair, RViz and a policy connect to it exactly as to the robot, with the same topics, services and parameters.

| Signal | How it is simulated |
|:---|:---|
| Motion | Commanded angles drive the servo model at 50 Hz |
| Video | Rendered from the camera's position, sent as JPEG |
| Depth | Rendered from the A010's position, reduced to 100 x 100 8-bit pixels in the sensor's packet format, then read by the firmware's own parser |
| IMU | Accelerometer and gyro with noise and bias, into the firmware's own filter |
| Foot contacts | Contact force turned into a voltage and back through the firmware's own conversion |
| Battery | A simple discharge model, or a value set by hand to test low-battery behaviour |

Noise levels, the force curve and the battery model are **assumed**, not measured. Network delay and Wi-Fi loss are not modelled.

## ROS 2 workspace

| Package | Change |
|:---|:---|
| `tarsus_msgs` (new) | `BodyCommand`, `FootLoads`, `RobotStatus` |
| `tarsus_depth` (new) | Raw depth to metric image and point cloud |
| `tarsus_description` | `base_forward` frame, changed in the xacro and regenerated |
| `tarsus_bringup` | Launch file with optional router, depth node and RViz |

A policy subscribes to `/imu`, `/joint_states`, `/foot_loads` and `/tarsus/status`, and publishes `/tarsus/body_command`. Internally every source
becomes the same command structure, so a policy could later run on the robot too.

## Testing

| Level | Shows |
|:---|:---|
| C tests on a computer | Kinematics and tripod match `gait.py` within 0.01°; support check, scaling and smoothness hold for random commands |
| C tests on a computer | Ownership, timeouts, battery and fault rules, with simulated time |
| Fuzz tests | UART and ROS decoders survive truncated and corrupted input |
| Firmware C core in MuJoCo | All presets walk; slope levelling; stop timing; random valid policies do not break joint limits |
| Zephyr `native_sim` with ROS 2 Lyrical | `teleop`, services, `ros2 param` and `ros2 topic` work with the real host tools |
| Python tests | App messages match ROS 2 encoding; app works as router and as client |
| Builds | Both firmwares for ESP32-S3; ROS workspace |
| Hardware, by the owner | Everything in "Not confirmed" |

## Build order

1. **Motion core:** kinematics, gaits, command pipeline, stabilisation, checked in MuJoCo.
2. **Safety core:** modes, ownership, timeouts.
3. **Main firmware:** drivers, parameters, Zenbedded patch, ROS link on `native_sim`.
4. **Vision firmware:** camera, depth, obstacle, UART link.
5. **Simulated robot:** the core in MuJoCo with camera, depth, IMU, foot contacts and the ROS interface.
6. **Lair:** network layer, controls, telemetry, video, settings, Android.

Each step leaves working, tested software. Fix the outdated scaffold comments and READMEs in the step that touches them.

## Settled while writing, for the owner to check

- The 30 s idle time, and the separate `SEATED` mode after `arm`.
- `/stop` leaves the robot standing; use `sit` to sit.
- The 0.4 s cap on step fade, the 20 mm support margin, and the ±8° stabilisation limit.
- Without vision, forward walking is blocked by default.
- After `stop`, walking needs a new `stand`.
- Flash saving only while disarmed; Wi-Fi details and servo trim over USB only.
- Gas pod and iOS are left out.

Left to the builder: filter type, thread stack sizes, exact parameter defaults inside these limits, app layout.

## Not confirmed

- **Wi-Fi and motion on one core:** Zephyr runs the main firmware on a single ESP32-S3 core. Measure loop jitter under network load early.
- **Main MCU memory:** topics, services and Wi-Fi together must fit. Check at the first full build.
- **Vision memory:** 2 MB PSRAM must hold camera buffers and network buffers. 640 × 480 at 10 fps with depth is a target, not a result.
- **2 Mbaud on the A010 cable**, the sensor's connector, and its 5 V rail at low battery.
- **IMU mounting direction** on the board. Check it before enabling stabilisation.
- **Centre of mass:** the support check assumes it is at the body centre.
- **Hotspots may block multicast.** That is why the gateway address is tried first.
- **Stop ramp, wave and ripple stability, stabilisation gains:** need simulation, then hardware.

## Changed while building

- **Android uses the same Python Zenoh package** as the desktop, compiled by python-for-android, instead of the Kotlin library. One code path. It builds, without Zenoh's shared memory, but has not run on a phone.
- **A second `sit` while seated switches the servos off** and gives up control.
- **Own legs:** in simulation the front legs reach the depth image when the robot turns, at most 99 mm away and never in the middle fifth. Pixels closer than 120 mm therefore count as an obstacle only in the middle.
- **ROS's stock router does not answer the search for a router.** The launch file turns that on.
- **`router` command on both USB consoles**, for networks where searching does not work.
- **Lair is always a router** and links to the other routers on the network, instead of looking for one first. It keeps working when a laptop comes or goes.
- **Mapping was added:** `tarsus_slam`, with slam_toolbox. The robot's own software is unchanged.
- **Emotes were added** from the simulator's `emotes.py`: `/tarsus/emote` and `/tarsus/app/emote`, type `tarsus_msgs/Emote`, and `RobotStatus.emote`. They are fixed whole-body moves chosen by name, so the rule that nobody outside commands single joints still holds.
- **A walking network was added:** `tarsus_rl` trains it, `tarsus_walk` runs it on the computer, not on the robot. It uses `/tarsus/body_command` like any other program, so the robot's software is unchanged.
- **Lair was opened on a phone.** Its router service must be started from the app's main thread. A Posture page shows and sets yaw, pitch and roll.
- **A lean the legs cannot reach is reduced**, as `command_limited` says. Before, the whole pose was ignored, which showed when a phone's tilt was sent to the robot at its usual height.
- **Lair can run the walking network itself**, with weights from the project, a file or a link. It still sends only `BodyCommand`.
- **Going by itself was added:** `guide.py`, `places.py`, `sight.py` and `agent.py` in Lair, and the ROS package `tarsus_guide` that runs the same files. Vision, map and planning are local; an optional language model only chooses between whole tasks. The robot's own software is unchanged, and it still gets only body-level commands.
- **A gap in the commands no longer ends the walk at once.** Rule 4 above said: 300 ms without a command, then stop, sit, disarm. On a phone's Wi-Fi such gaps are common, and each one switched the servos off. Now the robot stops after 300 ms as before, but stands with its servos on, keeps its owner and walks on when commands come back. After 5 s (`safety.lost_timeout`) it sits and disarms.
- **Old pictures are dropped instead of queued** in Lair, commands and status go before pictures, and Lair keeps sending for 6 s after it last heard the robot. A task waits up to 20 s for the link to come back.
- **The assistant became an agent for long jobs:** a plan, 33 tools, the depth sensor's measurements, and programs in a small language of its own (`script.py`) that can only call whole-body abilities. It asks, takes corrections, repeats after a failure and goes on after a restart. It still cannot move a joint, switch the servos on or change settings.
- **Lair has a second layout for computers**, with the assistant beside every page. On a phone the page now makes room for the keyboard.
- **Gas sensor and camera light were added** (board and CAD too). The vision MCU reads the MQ-4 (`/gas`, type `tarsus_msgs/Gas`) and dims the light from the camera's own exposure (`/camera/light`). `tc_link` is now version 2 with a gas message, so both firmwares must be updated together. The main MCU only beeps: gas never makes the robot walk or stop by itself.
- **The robot inspects a place by itself** (`inspect` in `guide.py`): it visits what it can reach within 4 m, photographs, follows gas and writes the report. The assistant can coordinate an inspection instead; nothing depends on it.
- **What lies at the border of the depth picture no longer tells the robot where it is** (`INNER` in `places.py`): things come into view there and the floor can seem to rise, and that border goes along with the robot, so the map once stayed 40 cm behind.
- **The simulated feet no longer creep** (`noslip_iterations` in `build_model.py`). On uneven ground a resting robot turned up to 1.7 degrees a minute and took that for its gyro's error. Walking is unchanged. Training on a graphics card runs without it.
- **The gyro's error in heading is learned whenever the robot rests**, in `tc_attitude_update`. Before, the heading drifted by about 10 degrees in three minutes in the simulation.
- **A command may ask for steps of 50 mm** (`TC_STEP_MOST`), not 35, to get free. Every foot path is still checked against the joint limits. A step too high for the body height is made lower, as `command_limited` says; before, the robot stood still.
- **The robot notices when it is stuck, and gets itself free** (`free.py` in Lair, also in `tarsus_guide`): while it walks by itself on its own, while a person steers only when asked. New: the service `/guide/free` and the topic `/guide/stuck`. It sends `BodyCommand` with high steps, and no joint. The wave gait was planned for this, but made it worse in the simulation, so it uses ripple and tripod.
- **The obstacle stop looks at height and tilt** ([its design](2027-01-02-obstacle-stop-design.md)): it follows the ground ahead and stops for what sticks out of it by more than 40 mm. `tc_link` is version 3, with a message from the main MCU about how the robot stands. After a stop the robot also walks on once the ground ahead has been in sight and clear for half a second; the safety limits above only knew backing away.
- **The app's map follows the ground too** (`above()` in `places.py`, also in `tarsus_guide`), so that tasks use slopes and low steps. It looks at the edge of a slope from near before it walks on, and no longer draws floor across ditches. In every task it now backs up only over floor it has seen, and after a false *stuck* it walks only onto floor it sees at that moment until its map is right again.
