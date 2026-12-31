# Software

| Folder | What it is | State |
|:---|:---|:---|
| [`tarsus_core`](tarsus_core/README.md) | Kinematics, gait, balance, safety, messages, in C. Used by both firmwares and the simulation | Tested |
| [`tarsus_sim`](tarsus_sim/README.md) | MuJoCo model, and a simulated robot on the network | Working |
| [`tarsus_ros`](tarsus_ros/README.md) | ROS 2 model, messages, depth, teleop, launch file | Works with the simulated robot |
| [`tarsus_rl`](tarsus_rl/README.md) | Trains a network to walk on rough ground | Works in simulation |
| [`tarsus_firmware`](tarsus_firmware/README.md) | Main MCU, Zephyr | Complete in software, never run on hardware |
| [`tarsus_vision_firmware`](tarsus_vision_firmware/README.md) | Vision MCU, ESP-IDF | Complete in software, never run on hardware |
| [`tarsus_lair`](tarsus_lair/README.md) | Control app, Kivy | Works on a computer with the simulated robot, goes by itself with camera and depth, is its own router, has steered from a phone with a connection that broke, whose repair is not yet tried on one |

How they connect: [Architecture](../docs/architecture.md). How to install and run them: [Getting started](../docs/getting-started.md).
