# tarsus_core

The part of Tarsus that decides, encodes and parses, in portable C11: no operating system calls, no memory allocation.
Both firmwares and the simulator compile these same files.

| File | Job |
|:---|:---|
| `tc_kinematics` | Leg geometry, inverse kinematics, joint limits |
| `tc_gait` | Walking: gaits as data, foot planning, support check, speed limiting |
| `tc_stabilise` | Tilt from the IMU, and body levelling |
| `tc_robot` | Modes, who may command the robot, safety limits, the 50 Hz step |
| `tc_config` | Every parameter: name, default, range |
| `tc_params` | The ROS 2 parameter services, on top of that table |
| `tc_cdr`, `tc_msgs` | ROS 2 messages, and the only conversion between the CAD and ROS frames |
| `tc_link` | UART messages between the two MCUs |
| `tc_a010` | Depth sensor packets |
| `tc_obstacle` | Is something in the way? From a depth picture, the robot's tilt and its height |
| `tc_gas` | MQ-4 voltage to ppm, warm-up, clean-air value and alarm |
| `tc_light` | How bright the camera light is, from the camera's own exposure |
| `tc_ros_types.h` | ROS type hashes, **generated** by `tools/gen_ros_types.py` |

## Test

```bash
pip install cffi pytest
pytest software/tarsus_core/tests
```

In a sourced ROS 2 Lyrical workspace that contains `tarsus_msgs`, this also checks every message against ROS 2's own serializer:

```bash
pytest software/tarsus_core/tests/ros
```

Set `TARSUS_SANITIZE=1` and preload `libasan.so` to run the tests with memory checks.
`tarsus_core.py` builds the library and loads it into Python.

## Add a parameter

Add a field to the struct in `tc_config.h` or `tc_robot.h`, a default, and one line in the table in `tc_config.c`.
ROS 2, storage and the Lair settings page pick it up from there. For `safety.*`, the default must be the loosest value allowed.
