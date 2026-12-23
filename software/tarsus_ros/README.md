# tarsus_ros

ROS 2 workspace containing all packages for the **Tarsus** hexapod robot.

## Package Overview

| Package | Status | Description |
|:---|:---|:---|
| `tarsus_bringup` | ✅ Scaffolded | Top-level launch files |
| `tarsus_ik_bridge` | 🔲 Planned | Zenoh ↔ ROS 2 bridge for locomotion |
| `tarsus_vision` | 🔲 Planned | Camera + ToF depth → PointCloud2 pipeline |
| `tarsus_telemetry` | 🔲 Planned | Battery, IMU, servo state publisher |
| `tarsus_description` | ✅ Spider v3 | URDF generated from the CAD; see [`tarsus_sim`](../tarsus_sim/README.md) for how to regenerate it |

## Prerequisites

- ROS 2 Jazzy (or Humble)
- `colcon`, `ament_cmake`

## Build

```bash
cd software/tarsus_ros

# Install deps
rosdep install --from-paths src --ignore-src -r -y

# Build all packages
colcon build --symlink-install

# Source
source install/setup.bash
```

## Launch

```bash
ros2 launch tarsus_bringup tarsus.launch.py
```

## Workspace Layout

```
tarsus_ros/
└── src/
    └── tarsus_bringup/
        ├── package.xml
        ├── CMakeLists.txt
        └── launch/
            └── tarsus.launch.py
```
