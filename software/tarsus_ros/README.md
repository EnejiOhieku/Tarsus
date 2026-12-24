# tarsus_ros

ROS 2 workspace for Tarsus.

| Package | State | What it does |
|:---|:---|:---|
| `tarsus_description` | Working | Robot model generated from the CAD, and an RViz launch file |
| `tarsus_msgs` | Working | `BodyCommand`, `FootLoads`, `RobotStatus` |
| `tarsus_depth` | Working | Raw depth to metres and a point cloud |
| `tarsus_bringup` | Working | Launch file with router, model, depth and RViz; `teleop` for the keyboard |

All of it was tested with the [simulated robot](../tarsus_sim/README.md#the-simulated-robot), never with the real one. RViz was not opened.

## Build and run

Source your ROS 2 installation first. From this folder:

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch tarsus_description view_robot.launch.py    # RViz with joint sliders
```

With the robot, real or simulated. Set the first line in every terminal:

```bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
ros2 launch tarsus_bringup tarsus.launch.py            # router:=false if Lair is the router, rviz:=false for no window
ros2 run tarsus_bringup teleop
```

A learned policy subscribes to `/imu`, `/joint_states`, `/foot_loads` and `/tarsus/status`, and publishes `tarsus_msgs/BodyCommand` on `/tarsus/body_command`. It chooses speed, posture and gait; the robot works out the joints and keeps its own limits.

The build was checked on ROS 2 Lyrical.

## Things to know

- **+Y is forward** in `base_link`, as in the CAD. `base_forward` is the same point with +X forward, and all commands and telemetry use it.
- Joints are named `joint_<segment>_<leg>`, for example `joint_coxa_rf`.
- `tarsus.urdf`, `cad_properties.xacro` and `meshes/visual` are generated. Edit `tarsus.urdf.xacro` or the CAD, then follow [After a CAD change](../../docs/development.md#after-a-cad-change).
- `meshes/collision` and a few files in `meshes/visual` come from the earlier prototype design. The current model does not use them.
