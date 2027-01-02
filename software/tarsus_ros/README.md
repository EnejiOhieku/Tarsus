# tarsus_ros

ROS 2 workspace for Tarsus.

| Package | State | What it does |
|:---|:---|:---|
| `tarsus_description` | Working | Robot model generated from the CAD, and an RViz launch file |
| `tarsus_msgs` | Working | `BodyCommand`, `FootLoads`, `Gas`, `RobotStatus`, `Emote` |
| `tarsus_depth` | Working | Raw depth to metres and a point cloud |
| `tarsus_slam` | Works in simulation | Odometry, a level scan from the depth image, and settings for slam_toolbox |
| `tarsus_walk` | Works in simulation | A trained network that picks speed, posture and gait for the ground ahead |
| `tarsus_guide` | Works in simulation | Goes to goals, explores, finds things and follows people by itself, or told in words |
| `tarsus_bringup` | Working | Launch files with router, model, depth, RViz and mapping; `teleop` for the keyboard |

All of it was tested with the [simulated robot](../tarsus_sim/README.md#the-simulated-robot), never with the real one.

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
ros2 launch tarsus_bringup tarsus.launch.py            # rviz:=false for no window. Lair may run too: the two routers link
ros2 run tarsus_bringup teleop
```

## Emotes

`hello`, `bow`, `wiggle`, `pushups`, `threat`, `ripple`, `hula`, `twist`, `stomp`, and the 34 s `dance`. Number keys in `teleop`, Body > Emotes in the app, or:

```bash
ros2 service call /tarsus/emote tarsus_msgs/srv/Emote "{name: hula}"      # an empty name ends it
```

- The robot must be standing, and the one who asks must be in control. It first gets level at its normal height.
- Walking, stop, sitting, an empty battery or a lost IMU ends an emote within about half a second, by way of the normal stance. A low battery refuses new ones.
- `RobotStatus.emote` names the one playing.
- Tested in simulation only: tilt up to 13°, busiest servo at about half of stall torque, nothing but feet on the floor. Try them on a real robot one at a time, with room around it and a hand near the power switch.

## Map a room

```bash
ros2 launch tarsus_bringup slam.launch.py              # everything above, plus SLAM and a map in RViz
ros2 run tarsus_bringup teleop                         # second terminal: stand up, then drive slowly
ros2 run nav2_map_server map_saver_cli -f my_room      # when the map looks good
```

No robot? `python3 ../tarsus_sim/robot.py --world room` has walls and boxes to map.

| Topic or transform | What it is |
|:---|:---|
| `/odom`, `odom` to `base_footprint` | Where the robot thinks it is: its commanded speed and the gyro. It cannot see its feet slip |
| `/scan` | One level line of distances, from the depth image, with the robot's tilt and its own legs taken out |
| `/map`, `map` to `odom` | slam_toolbox's map, and its correction of the odometry |

- It sees 70° and 2 m, so stay near walls and furniture. In a large empty space only odometry is left.
- Things lower than 4 cm or higher than 20 cm are not mapped: `min_height` and `max_height` of `tarsus_scan`.
- Start standing still for a few seconds, so that it can measure the gyro's drift.
- SLAM only watches. It never moves the robot.

**Tested in simulation only:** in five drives around a 2.6 × 2.8 m room, every wall cell in the map was within 8 cm of a real wall, and SLAM's position was at most about 6 cm off. The simulated feet hardly slip and the sensor noise is assumed, so expect worse from the real robot.

## Walk on rough ground

```bash
ros2 launch tarsus_bringup tarsus.launch.py walk:=true
ros2 run tarsus_bringup teleop --ros-args -r cmd_vel:=walk/cmd_vel     # second terminal: stand up, then drive
```

No robot? `python3 ../tarsus_sim/robot.py --world steps` has ground to try it on.

You send the speed you want to `/walk/cmd_vel` instead of `/cmd_vel`. A network looks at the point cloud, the IMU and the foot loads, and sends `/tarsus/body_command` with the speed, height, tilt and gait it thinks best. It also holds the heading.

- When you stop sending, so does it, and the robot stops by itself as usual. The robot's own limits and its obstacle stop stay on.
- It works for ROS control. While Lair is in control, this one has no say, but Lair can run the same network itself: see AI > Walking there.
- **Tested in simulation only.** How it was trained, and how well it does: [tarsus_rl](../tarsus_rl/README.md).

## Control it from your own code

A learned policy subscribes to `/imu`, `/joint_states`, `/foot_loads` and `/tarsus/status`, and publishes `tarsus_msgs/BodyCommand` on `/tarsus/body_command`. It chooses speed, posture and gait; the robot works out the joints and keeps its own limits.

The build was checked on ROS 2 Lyrical.

## Things to know

- **+Y is forward** in `base_link`, as in the CAD. `base_forward` is the same point with +X forward, and all commands and telemetry use it.
- Joints are named `joint_<segment>_<leg>`, for example `joint_coxa_rf`.
- `tarsus.urdf`, `cad_properties.xacro` and `meshes/visual` are generated. Edit `tarsus.urdf.xacro` or the CAD, then follow [After a CAD change](../../docs/development.md#after-a-cad-change).
- `meshes/collision` and a few files in `meshes/visual` come from the earlier prototype design. The current model does not use them.

## Go by itself

`tarsus_guide` runs the same code as the Go page of the [app](../tarsus_lair/README.md#go-by-itself), which also explains its limits. Use one of the two at a time.

```bash
pip install onnxruntime pillow
ros2 launch tarsus_bringup guide.launch.py              # network:=true lets the trained network walk
ros2 topic pub --once /guide/ask std_msgs/msg/String "data: find ball"
```

- Arm and stand the robot first. Then set a goal in RViz, or send `/guide/ask` one of: `explore`, `follow`, `find ball`, `go 1.2 0.5`, `home`, `around`, `leak` (follow the gas), `inspect`, `free`, `light auto`, `report`, `new map`, `stop`.
- Any other sentence goes to the assistant, if `TOKENHARBOR_API_KEY` is set. For another provider, add `address:=` and `model:=`; its key goes in the same variable. Answers, its plan and its questions arrive on `/guide/answer`. Send another sentence while it works to correct or answer it, and `continue` to take up a job that was stopped. It has the same [tools and programs](../tarsus_lair/README.md#the-assistant) as in the app, except photos and videos.
- **Stuck?** In its own tasks it [gets free by itself](../tarsus_lair/README.md#when-it-gets-stuck). If somebody else steers, it only says why on `/guide/stuck` (empty: all is well). Ask for it with `ros2 service call /guide/free std_srvs/srv/Trigger`: the answer means that it has begun, and how it ended comes on `/guide/answer`. Meanwhile it publishes `/tarsus/body_command`, so do not send commands of your own.
- It publishes `/guide/map`, `/guide/path` and `/guide/things`, in the frame `guide_map`. It makes this map itself, apart from slam_toolbox.
- **Tested in simulation only.**
