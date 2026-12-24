# Architecture

Tarsus has two microcontrollers on one board. The **main MCU** moves the robot. The **vision MCU** handles the camera and depth sensor. A laptop running ROS 2 and a phone app are optional clients.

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
    end
    RT["Zenoh router<br/>in the app or on the laptop"]
    MAIN <-.->|"planned: Wi-Fi"| RT
    VIS -.->|"planned: Wi-Fi"| RT
    RT <-.-> ROS["ROS 2 laptop"]
    RT <-.-> APP["Tarsus Lair app"]
```

Solid lines are wired on the board. Dotted lines are planned.

## What exists today

| Function | State |
|:---|:---|
| Leg kinematics and tripod gait | Working in simulation: [`gait.py`](../software/tarsus_sim/gait.py) |
| Robot model for ROS 2 and MuJoCo | Working, generated from the CAD |
| Servo output, IMU, foot sensors | Wired on the board, no driver code yet |
| Camera, depth sensor, link between MCUs | Wired on the board, stubs only |
| ROS 2 link, app link | Not started |

## Planned software design

The [software design](superpowers/specs/2026-12-24-software-design.md) covers robot modes, who may command the robot, safety limits, messages and build order. Check its status before building on it. Its main ideas:

- Kinematics, gait, stabilisation and safety run on the main MCU, so the robot can stop without a network.
- Teleop, the app and a later neural network send body-level commands. None can command a joint.
- One owner commands the robot at a time, the app or ROS 2. A stop from either is always obeyed.
- Both MCUs and the app are Zenoh nodes using ROS 2 messages. The app can run the router, so a laptop is optional.
- Joint positions reported to ROS 2 are commanded angles, because the servos give no feedback.

## Conventions

These hold in the CAD, simulation and ROS model. New code should follow them.

- **Body frame:** +Y forward, +X right, +Z up. This differs from the usual ROS convention of +X forward.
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

The MuJoCo model does not enforce the last rule. `gait.py` does.
