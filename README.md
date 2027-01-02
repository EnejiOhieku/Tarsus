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
| [Main board](electronics/tarsus_main_board/README.md) | Rev 1.0 routed. DRC 0, ERC 0 errors | [Checks before ordering](electronics/tarsus_main_board/ORDERING.md) |
| [Simulation](software/tarsus_sim/README.md) | A simulated robot with video, depth, IMU, foot contacts, gas, light and sound, driven over ROS 2 or from the app | Replace assumed masses with measured ones |
| [Main firmware](software/tarsus_firmware/README.md) | Complete in software: gaits, balance, safety, ROS 2. Never run on hardware | [Board bring-up](docs/bring-up.md) |
| [Vision firmware](software/tarsus_vision_firmware/README.md) | Complete in software: video, depth, obstacle distance, gas, camera light. Never run on hardware | Check the depth sensor's data format |
| [ROS 2 workspace](software/tarsus_ros/README.md) | Robot model, messages, depth in metres, teleop | Try with the real robot |
| [Rough ground](software/tarsus_rl/README.md) | A network trained in simulation chooses speed, posture and gait from the point cloud, IMU and foot contacts. Runs over ROS or in the app | Try it on the real robot |
| [Control app](software/tarsus_lair/README.md) | Drives the simulated robot from a computer, and lets it go by itself: explore, find things, follow people, follow gas to a leak, inspect a place and write the report, or do what you tell it in words. It notices when it is stuck, and gets itself free. From a phone it has steered the simulated robot, with a connection that broke; the repair has not been tried on a phone yet | Drive the simulated robot from a phone without interruptions |

## Try it without hardware

The simulation needs only Python:

```bash
pip install mujoco numpy
python3 software/tarsus_sim/walk.py --view     # watch it walk
python3 software/tarsus_sim/teleop.py          # drive it with the keyboard
```

To drive a complete simulated robot from the app, with its camera, depth and gas sensors:

```bash
pip install -r software/tarsus_sim/requirements.txt -r software/tarsus_lair/requirements.txt     # also needs gcc
python3 software/tarsus_lair/main.py &
python3 software/tarsus_sim/robot.py --world pipeline
```

**New here? Follow the [tutorial](docs/tutorial.md):** from an empty computer to a robot that finds a gas leak and writes the report, step by step.
See [Getting started](docs/getting-started.md) for every other tool.

## Documentation

| Read this | For |
|:---|:---|
| [Tutorial](docs/tutorial.md) | Using the simulated robot, the app and ROS 2, step by step |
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
  tarsus_core/              kinematics, gait, safety and messages in C, shared by the firmwares and the simulation
  tarsus_firmware/          main MCU, Zephyr
  tarsus_vision_firmware/   vision MCU, ESP-IDF
  tarsus_ros/               ROS 2 workspace
  tarsus_sim/               MuJoCo model and simulated robot
  tarsus_rl/                training to walk on rough ground
  tarsus_lair/              Kivy control app
docs/           guides, plus dated specs and plans
mechanics/      earlier prototype design, kept for reference only
```

## License

MIT, see [LICENSE](LICENSE).
