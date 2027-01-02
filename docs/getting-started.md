# Getting started

Only want to use the simulated robot and the app? Follow the [tutorial](tutorial.md) instead.

Install only what you need. Run commands from the repository root unless a step says otherwise.

```bash
git clone https://github.com/EnejiOhieku/Tarsus.git
cd Tarsus
```

| To work on | You need |
|:---|:---|
| Simulation | Python 3, `mujoco`, `numpy`. For the simulated robot also gcc and `software/tarsus_sim/requirements.txt` |
| CAD | SolidCraft **0.25.1**, no other version |
| Main board | KiCad 10 |
| Main firmware | Zephyr with `west`, and the Zephyr SDK |
| Vision firmware | ESP-IDF 5.4 or newer |
| ROS 2 | ROS 2 Lyrical with `rmw_zenoh_cpp`, `colcon`, `xacro`, `rviz2`, `joint_state_publisher_gui` |
| App | Python 3 and `software/tarsus_lair/requirements.txt` |

## Simulation

```bash
pip install mujoco numpy
python3 software/tarsus_sim/stand.py          # standing and load checks
python3 software/tarsus_sim/walk.py           # kinematics and walking checks
python3 software/tarsus_sim/walk.py --view    # watch it walk
```

The first two end with `All checks passed`.

For a robot you can drive, follow the [tutorial](tutorial.md).

## Main firmware

`west` puts its workspace in the folder **above** the project, so Zephyr is downloaded into `software/`. Git ignores it. The download is several gigabytes.

```bash
cd software/tarsus_firmware
unset ZEPHYR_BASE        # otherwise west uses a workspace you already have
west init -l .
west update
west patch apply         # ROS services for Zenbedded; the build fails without it
west blobs fetch hal_espressif      # Wi-Fi
west packages pip --install
west build -b esp32s3_devkitc/esp32s3/procpu .
west flash               # board connected, USB switch set to the main MCU
```

If you already have a Zephyr workspace, skip `init` and `update` and run `west build` from it with the path to `software/tarsus_firmware`.

## Vision firmware

```bash
git submodule update --init              # zenoh-pico
cd software/tarsus_vision_firmware
idf.py set-target esp32s3
idf.py build
idf.py -p /dev/ttyACM0 flash monitor     # USB switch set to the vision MCU; your port may differ
```

If you built it before, delete the old `sdkconfig` first so changes to `sdkconfig.defaults` take effect.

## ROS 2

```bash
source /opt/ros/<distro>/setup.bash
cd software/tarsus_ros
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch tarsus_description view_robot.launch.py    # RViz with joint sliders

export RMW_IMPLEMENTATION=rmw_zenoh_cpp                # in every terminal that talks to the robot
ros2 launch tarsus_bringup tarsus.launch.py            # router, model, depth, RViz
ros2 launch tarsus_bringup slam.launch.py              # the same, and maps the room while you drive
ros2 run tarsus_bringup teleop                         # drive
ros2 launch tarsus_bringup tarsus.launch.py walk:=true # instead of the first: a network helps over rough ground, see tarsus_ros/README.md
```

The messages must match the robot's exactly, so use ROS 2 **Lyrical**. Other releases may give some standard messages another type hash.

## Main board

```bash
kicad electronics/tarsus_main_board/tarsus_main_board.kicad_pro
```

## CAD

```bash
solidcraft cad/spider_assembly.sc
```

Do not save these files from another SolidCraft version. No CAD tool? Open the STEP and STL files in [`cad/exports`](../cad/exports).

## Control app

```bash
cd software/tarsus_lair
pip install -r requirements.txt
python3 main.py
```

## What was tested

| Part | Checked | Not checked |
|:---|:---|:---|
| Simulation | Both check scripts, and the simulated robot with ROS 2 and the app, MuJoCo 4.2.0 | A computer with a screen and sound: the window was only opened on a virtual one |
| Main firmware | Builds with Zephyr 4.4.2; tested with ROS 2 Lyrical as a Linux program | Flashing, and everything on the board |
| ROS 2 | Workspace builds on ROS 2 Lyrical; launch files, depth, teleop, RViz and mapping work with the simulated robot | Mapping with real sensors; Jazzy and Humble |
| Vision firmware | Builds with ESP-IDF 5.5.7; network half tested with ROS 2 as a Linux program | Fetching `esp32-camera` from Espressif's registry (its GitHub copy was used), flashing, and everything on the board |
| App | Runs on Linux and drives the simulated robot; a clean install from the two requirement files with Python 3.13 | Driving from a phone without interruptions, Windows and macOS |
