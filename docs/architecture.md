# Architecture

Tarsus has two microcontrollers on one board. The **main MCU** moves the robot. The **vision MCU** handles the camera and its light, the depth sensor and the gas sensor. A laptop running ROS 2 and a phone app are optional clients.

```mermaid
flowchart LR
    subgraph Robot
        MAIN["Main MCU (U1)<br/>Zephyr"]
        VIS["Vision MCU (U8)<br/>ESP-IDF"]
        PWM["2x PCA9685"] --> SERVO["18 servos"]
        MAIN -->|I2C| PWM
        MAIN <-->|I2C| IMU["IMU, charger"]
        FEET["6 foot sensors"] -->|ADC| MAIN
        VIS <-->|"UART + sync line"| MAIN
        CAM["Camera"] --> VIS
        TOF["Depth sensor"] -->|UART| VIS
        GAS["Gas sensor"] -->|ADC| VIS
        VIS -->|PWM| LIGHT["Camera light"]
    end
    RT["Zenoh routers<br/>in the app, on the laptop, or both linked"]
    MAIN <-.->|"Wi-Fi"| RT
    VIS -.->|"Wi-Fi"| RT
    RT <-.-> ROS["ROS 2 laptop"]
    RT <-.-> APP["Tarsus Lair app"]
```

Solid lines are wired on the board. Dotted lines are Wi-Fi.

## What exists today

| Function | State |
|:---|:---|
| Kinematics, three gaits, balance, safety | [`tarsus_core`](../software/tarsus_core/README.md), tested in simulation |
| Robot model for ROS 2 and MuJoCo | Working, generated from the CAD |
| Servo output, IMU, foot sensors, camera and light, depth sensor, gas sensor, link between MCUs | Drivers written and built, **never run on hardware** |
| ROS 2 link | Both firmwares tested against ROS 2 as Linux programs |
| App | Drives the simulated robot from a computer, lets it go by itself, follow gas and inspect. From a phone it has steered the simulated robot, with a connection that broke; the repair has not been tried on a phone yet |
| Simulated robot | Runs `tarsus_core` in MuJoCo, looks like the robot on the network. Gas, light and sounds are assumed |

## Software design

The [software design](superpowers/specs/2026-12-24-software-design.md) covers robot modes, who may command the robot, safety limits and messages. Its main ideas:

- Kinematics, gait, stabilisation and safety run on the main MCU, so the robot can stop without a network.
- Teleop, the app and a later neural network send body-level commands. None can command a joint.
- One owner commands the robot at a time, the app or ROS 2. A stop from either is always obeyed.
- Both MCUs and the app are Zenoh nodes using ROS 2 messages. The app is always a router, so a laptop is optional. It links to any other router on the network, such as a laptop's, and they share the robot.
- Joint positions reported to ROS 2 are commanded angles, because the servos give no feedback.

## Conventions

These hold in the CAD, simulation and ROS model. New code should follow them.

- **Body frame:** +Y forward, +X right, +Z up. This differs from the usual ROS convention of +X forward. ROS messages use the frame `base_forward`, which has +X forward. Only `tc_msgs.c` converts.
- **Leg order:** `rf rm rr lf lm lr` (right front, middle, rear, then left).
- **Joint order in a leg:** `coxa femur tibia`. ROS joints are named `joint_<segment>_<leg>`, for example `joint_femur_rf`.
- **Zero pose:** femur level, shin vertical. Positive femur raises the knee. Positive tibia swings the foot outward.
- **Leg lengths:** 30, 55 and 80 mm (coxa, femur, tibia).

### Joint limits on the robot

| Joint | Range |
|:---|:---|
| Coxa | -30° to +30° (neighbouring legs collide beyond this) |
| Femur | -90° to +90° |
| Tibia | -60° to +90° |
| Femur + tibia | at least -60°, or the foot can hit the coxa |

The MuJoCo model does not enforce the last rule. `tarsus_core` and `gait.py` do.
