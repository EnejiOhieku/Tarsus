# Tarsus

[![License: MIT](https://img.shields.io/badge/License-MIT-green.svg)](LICENSE)

Tarsus is an 18-DOF hexapod robot designed from scratch: 3D-printed body, custom controller board, firmware, ROS 2 packages, simulation and a control app. It is a final-year mechatronics project at Lagos State University of Science and Technology, aimed at gas pipeline inspection.

<p align="center">
  <img src="cad/exports/renders/spider_iso.png" alt="CAD render of the Tarsus v1 robot" width="49%" />
  <img src="electronics/tarsus_main_board/fabrication/tarsus_main_board_3D.png" alt="3D render of the Tarsus main board" width="49%" />
</p>

> [!IMPORTANT]
> **Nothing has been built yet.** The current design is v1. Performance figures in this repository are calculated or simulated, not measured on hardware.

## Status

| Part | State | Next step |
|:---|:---|:---|
| [CAD](cad/README.md) | v1 design complete, 18 joints, exports ready | Measure an MG92B servo, then print one test leg |
| [Main board](electronics/tarsus_main_board/README.md) | Rev 1.0 routed. DRC 0, ERC 0 errors | [Checks before ordering](electronics/tarsus_main_board/README.md#before-you-order) |
| [Simulation](software/tarsus_sim/README.md) | Stands, walks and turns in MuJoCo (open loop, flat floor) | Replace assumed masses with measured ones |
| [Main firmware](software/tarsus_firmware/README.md) | Scaffold: builds, does not move servos | Port the gait and leg kinematics from the simulation |
| [Vision firmware](software/tarsus_vision_firmware/README.md) | Scaffold: camera, depth and link are stubs | Camera capture |
| [ROS 2 workspace](software/tarsus_ros/README.md) | Robot model and launch files | Link to the main firmware |
| [Control app](software/tarsus_lair/README.md) | Screen layout only | Connect to the robot |

## Try it without hardware

The simulation needs only Python:

```bash
pip install mujoco numpy
python3 software/tarsus_sim/walk.py --view     # watch it walk
python3 software/tarsus_sim/teleop.py          # drive it with the keyboard
```

See [Getting started](docs/getting-started.md) for every other tool.

## Documentation

| Read this | For |
|:---|:---|
| [Getting started](docs/getting-started.md) | Installing tools, building and running each part |
| [Architecture](docs/architecture.md) | How the parts fit together, and what exists today |
| [Hardware reference](docs/hardware.md) | Pins, buses, power rails, connectors, servo channels |
| [Assembly](docs/assembly.md) | Printing and putting the robot together |
| [Board bring-up](docs/bring-up.md) | First power-on, step by step |
| [Development](docs/development.md) | Sources of truth, regenerating files, checks |
| [AGENTS.md](AGENTS.md) | Rules for AI coding tools |

## Repository layout

```
cad/            current mechanical design (v1), SolidCraft
electronics/    tarsus_main_board, KiCad 10
software/
  tarsus_firmware/          main MCU, Zephyr
  tarsus_vision_firmware/   vision MCU, ESP-IDF
  tarsus_ros/               ROS 2 workspace
  tarsus_sim/               MuJoCo model, leg kinematics, gait
  tarsus_lair/              Kivy control app
docs/           guides, plus dated specs and plans
mechanics/      earlier prototype design, kept for reference only
```

## License

MIT, see [LICENSE](LICENSE).
