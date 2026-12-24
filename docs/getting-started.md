# Getting started

Install only what you need. Run commands from the repository root unless a step says otherwise.

```bash
git clone https://github.com/EnejiOhieku/Tarsus.git
cd Tarsus
```

| To work on | You need |
|:---|:---|
| Simulation | Python 3, `mujoco`, `numpy` (`pillow` to save pictures) |
| CAD | SolidCraft **0.25.1**, no other version |
| Main board | KiCad 10 |
| Main firmware | Zephyr with `west`, and the Zephyr SDK |
| Vision firmware | ESP-IDF 5.2 or newer |
| ROS 2 | ROS 2 with `colcon`, `xacro`, `rviz2`, `joint_state_publisher_gui` |
| App | Python 3, Kivy, KivyMD |

## Simulation

```bash
pip install mujoco numpy
python3 software/tarsus_sim/stand.py          # standing and load checks
python3 software/tarsus_sim/walk.py           # kinematics and walking checks
python3 software/tarsus_sim/walk.py --view    # watch it walk
```

The first two end with `All checks passed`.

## Main firmware

`west` puts its workspace in the folder **above** the project, so Zephyr is downloaded into `software/`. Git ignores it. The download is several gigabytes.

```bash
cd software/tarsus_firmware
unset ZEPHYR_BASE        # otherwise west uses a workspace you already have
west init -l .
west update
west packages pip --install
west build -b esp32s3_devkitc/esp32s3/procpu .
west flash               # board connected, USB switch set to the main MCU
```

If you already have a Zephyr workspace, skip `init` and `update` and run `west build` from it with the path to `software/tarsus_firmware`.

## Vision firmware

```bash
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
```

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
| Simulation | Both check scripts pass with MuJoCo 3.13.0 | |
| Main firmware | Builds with Zephyr 4.4.2 | The pinned Zephyr 4.1.0, and flashing |
| ROS 2 | Workspace builds from clean on ROS 2 Lyrical | Opening RViz; Jazzy and Humble |
| Vision firmware, app | | Building or running them |
