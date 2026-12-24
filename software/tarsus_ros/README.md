# tarsus_ros

ROS 2 workspace for Tarsus.

| Package | State | What it does |
|:---|:---|:---|
| `tarsus_description` | Working | Robot model generated from the CAD, and an RViz launch file |
| `tarsus_bringup` | Basic | Starts `robot_state_publisher` |

Packages that talk to the robot are planned in the [software architecture spec](../../docs/superpowers/specs/2026-12-23-software-architecture-design.md) (draft).

## Build and run

Source your ROS 2 installation first. From this folder:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch tarsus_description view_robot.launch.py    # RViz with joint sliders
ros2 launch tarsus_bringup tarsus.launch.py            # model only, no window
```

The build was checked on ROS 2 Lyrical.

## Things to know

- **+Y is forward**, as in the CAD. ROS tools usually expect +X forward.
- Joints are named `joint_<segment>_<leg>`, for example `joint_coxa_rf`.
- `tarsus.urdf`, `cad_properties.xacro` and `meshes/visual` are generated. Edit `tarsus.urdf.xacro` or the CAD, then follow [After a CAD change](../../docs/development.md#after-a-cad-change).
- `meshes/collision` and a few files in `meshes/visual` come from the earlier prototype design. The current model does not use them.
