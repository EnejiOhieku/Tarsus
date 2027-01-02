# tarsus_sim

MuJoCo model of Tarsus v1, its walking gait, and a simulated robot you can drive over ROS 2 or from the app. Needs Python with `mujoco` and `numpy` (`pillow` for `--render`). ROS is only needed to regenerate the URDF.

All results here are simulated. Run the commands from this folder.

```bash
python3 stand.py                 # all checks, plus servo load as a share of stall torque
python3 stand.py --view          # watch it stand up (--tripod lifts three legs)
python3 stand.py --render renders

python3 teleop.py                # drive it live with the keyboard and sliders
python3 teleop.py --check        # test the controller without a window

python3 walk.py                  # IK, walking, turning and speed checks
python3 walk.py --view           # watch a tour, or give a command: --vy 0.08 --vx 0 --wz 0
python3 walk.py --gif renders/walk.gif
```

## The simulated robot

`robot.py` puts a whole Tarsus on the network. ROS 2 tools, Lair and your own nodes connect to it exactly as to the real one: same topics, services and parameters.
It runs the firmware's own C code (`../tarsus_core`) for walking, balance, safety and the obstacle stop.

```bash
pip install -r requirements.txt                        # and gcc. Needs MuJoCo 4: version 3 cannot load the model
ros2 launch tarsus_bringup tarsus.launch.py            # a router and RViz; or start Lair, which is a router too
python3 robot.py                # with four boxes to walk up to. --world room (walls to map), --world flat, --slope 5
python3 robot.py --world parlour --view    # a place to play in, see below
python3 robot.py --world steps  # rough ground: hills, rough, stones, steps, slope, ditches, rubble, pipes (across the way), tube (inside one) or bank (a short steep slope). --level 0.5 is easier, --seed 2 another piece
python3 robot.py --view         # with a window. --truth prints where it really is
python3 robot.py --volts 6.9    # as if the battery were nearly empty
python3 robot.py --world warehouse --dark  # at night, to see the camera light
python3 robot.py --leak 0.5 1.5 # gas comes out 0.5 m to the right and 1.5 m ahead. pipeline and pipe have a leak of their own
python3 robot.py --world flat --person    # a figure walks around slowly, to be followed
python3 film.py                # a video: finds the ball, with camera and map beside it. --ball -0.95 2.35 hides it
```

| `--world` | What is there |
|:---|:---|
| `parlour` | A green sofa to walk under, rug, coffee table, television, clock, toys, a cat, and a kitchen through the doorway |
| `pipeline` | A gas station: big pipes, three numbered valves, a gauge that can be read, a leak (oil to see, gas to smell), a tank, a pump, low pipes to climb, gravel, a fence with a gap |
| `pipe` | Inside a gas pipe of 107 cm: weld seams, metre marks, rust, a crack, dirt, a puddle, a bend, and gas from a side pipe. It is dark, so the robot lights its way. The usual 18 mm steps slip here: use the network, or a step height of 30 mm |
| `construction` | Soil heaps, a trench with planks over it, bricks, steel bars, scaffolding, an excavator, a mixer, a site office, cones, signs |
| `warehouse` | Racks A1 to B3 with numbered boxes, pallets, a ramp, a forklift, drums, a charging place |
| `garden` | Uneven grass, stepping stones, a hose, logs, pots, a pond, a tree, a shed, vegetables with labels, a hedgehog |

`robot.py` prints things to ask the app's assistant for in the place you chose, and the app lists them under **Ideas**. Some for a start:

| Place | Say to the robot |
|:---|:---|
| `parlour` | Find the red ball, take a photo of it and come back.<br>What time is it on the clock beside the television?<br>Walk under the coffee table, stop there, and tell me how much room is above you. |
| `pipeline` | Read the pressure gauge at the front right.<br>Inspect the valves V1, V2 and V3: go near each one, take a photo and describe its hand wheel.<br>One flange leaks. Find it, photograph the puddle and tell me where it is. |
| `pipe` | Walk two metres into the pipe and report every weld seam you cross.<br>There is a crack in the wall. Find it, tell me at which metre it is, and take a photo.<br>Measure the inner width of the pipe every half metre. |
| `construction` | Find the trench ahead, measure how wide it is, and cross it on the planks.<br>Count the traffic cones you can find and save the place of each.<br>Read all the signs you can find and tell me what they say. |
| `warehouse` | Walk down the aisle between the yellow lines and count the boxes on the lowest shelves.<br>Go to shelf B2 and read me the numbers on its boxes.<br>Go up the ramp, stop at the top and tell me how steep it was. |
| `garden` | Follow the stepping stones to the end and count them.<br>A hedgehog sits somewhere near the stones. Find it and take a photo, but do not touch it.<br>Which vegetables grow in the bed on the left? Read the labels. |

All of them: [`ideas.py`](../tarsus_lair/ideas.py). They are suggestions. Not every one has been tried, and how well they go depends on the language model.

Cones, balls, bricks, boxes and pots can be pushed over. `--seed 2` changes the details. `construction` needs the fastest computer: about half of one core for physics, more with video.

The `--view` window can be moved and resized. `Tab` opens a panel on the left that sets what is drawn, such as contacts, shadows and the camera. `Shift+Tab` opens the joint panel on the right. Both are closed at the start. Drag to orbit, scroll to zoom.

Then drive it like the robot, see the [firmware README](../tarsus_firmware/README.md#drive-it).

| Signal | How it is made |
|:---|:---|
| Video | Rendered from the camera's place, as JPEG |
| Depth | Rendered from the A010's place, 70° × 60°, packed as the sensor does, read by the firmware's parser |
| IMU, foot loads, battery | From the physics, with **assumed** noise, sensor curve and discharge |
| Gas | A cloud that thins out with distance, drifts with the wind and comes in puffs, then an MQ-4 that notices it within seconds and forgets it slowly. All **assumed**, see `gas.py`. Walls do not stop it |
| Camera light | A lamp in the picture, dimmed by the robot's own code. How the camera brightens a dark picture is **assumed** |
| Sound | Buzzer, servos and steps on your speakers, made up. `--no-sound` turns them off. Uses `sounddevice` if it is installed, else `pw-cat`, `pacat` or `aplay` |

- The gas sensor counts as warmed up at the start. `--cold` shows the warm-up, which takes a minute or more.
- Not simulated: Wi-Fi delay and loss, lens distortion, servo calibration, saved settings. The A010 is taken as upright, with distance measured along its view direction.
- Without a graphics card video drops to a few frames per second. `--no-video` helps.
- In a script, use `core.py` directly. It needs no network and runs faster than real time.

| Check | Shows |
|:---|:---|
| `pytest test_core_walk.py -n auto` | Every gait within 10 % of the commanded speed, level within 1° on a 5° slope, stops for boxes and when commands or vision stop, and every emote stays balanced |
| `pytest test_ros_robot.py test_ros_tools.py` | Real ROS 2, the launch file and teleop drive it. Set `SIM_PYTHON` if MuJoCo is in another Python |
| `pytest test_worlds.py -n auto` | Every place loads, nothing in it falls over by itself, the robot can walk there, and what the suggested tasks name can be seen |
| `pytest test_senses.py -n auto` | Gas is strongest at the leak and raises the alarm there, the light comes on in the dark, and buzzer, servos and steps can be heard |
| `pytest test_ros_walk.py` | The trained network walks over rough ground and steps through real ROS 2, from rendered depth |
| `pytest test_ros_guide.py` | The guide node finds the ball in the parlour by camera and depth, and goes to a goal, through real ROS 2. Needs onnxruntime |

## Files

| File | What it is |
|---|---|
| `robot.py`, `core.py` | the simulated robot, with and without a network |
| `gas.py`, `sounds.py` | the gas cloud and its sensor, and the sounds |
| `worlds.py`, `looks.py` | the places, and their surfaces, signs and dials, all drawn by the program |
| `tarsus.xml` | the model, **generated**, do not edit |
| `build_model.py` | URDF to `tarsus.xml`: adds floor, servos, foot and IMU sensors, `stand` pose |
| `gait.py` | leg IK and tripod gait, plain math with no libraries. The firmware's version is `../tarsus_core`, and its tests compare the two |
| `walk.py` | drives the gait at the 50 Hz servo rate and checks it |
| `teleop.py` | live control: walking, speed, body height and yaw, pitch, roll |
| `emotes.py` | the emotes and dance that `teleop.py` plays, and the reference for those in the robot |
| `stand.py` | geometry checks against the CAD, standing, tripod and stand-up tests |

## Driving it live

`python3 teleop.py` opens a window with sliders for speed, height, yaw, pitch and roll. Hold a key to act, let go to stop.

| Key | Does |
|---|---|
| `W` `S` / `A` `D` / `Q` `E` | walk forward, back / sidestep left, right / turn left, right |
| `-` `=` | walking speed, 0.02 to 0.20 m/s (also sets the turning speed) |
| `R` `F` | body up, down, 45 to 95 mm |
| `Z` `X` / `Up` `Down` / `Left` `Right` | yaw left, right / pitch nose up, down / roll |
| `1` to `9`, `0` | emotes: wave hello, bow, wiggle, push-ups, spider threat, leg ripple, hula, twist, stomp, and the full dance |
| `Space` / `Backspace` | level the body at the default height and stop an emote / restart |
| `C` / `H` / `Esc` | camera: chase, free, robot / hide the panel / quit |

Mouse: drag a slider to set it, right-click it to reset it, drag elsewhere to orbit, scroll to zoom.

- Yaw, pitch and roll move the body over its feet, up to 20° each. Walking directions do not change when the body yaws.
- Commands the legs cannot reach are reduced and the window says so. The pose wins over speed. A blue mark on the slider shows where the body is commanded to be.
- The gait cycle shortens from 0.8 to 0.5 s above 0.12 m/s. Servos are then near stall part of the time, see [Gait](#gait).
- Emotes start from the level stance. Walking, `Space` or the same key again fades them out, another key switches. You can also click them in the list.
- Emotes are open loop and tested in simulation only, where the busiest servo stays below half of stall torque. To add one, write a function in `emotes.py`, list it in `EMOTES` and run `teleop.py --check`.
- The robot, real or simulated, plays the same emotes: see [Emotes](../tarsus_ros/README.md#emotes). For a new one there too, copy the function to `../tarsus_core/src/tc_emote.c`. The tests compare every joint of both.
- Speed and servo load in the panel are simulated.

## Inside and camera view

- In the `stand.py` and `walk.py` viewers, press `1` to hide the lid and see the main board, and `0` to hide the body shell too and see the battery and hip servos.
- Press `]` to look through the robot's own camera, `ov2640`. Its 120° is taken as the diagonal of a distortion-free 4:3 image (108° × 92°).

## After a CAD change

Follow [Development: after a CAD change](../../docs/development.md#after-a-cad-change). Placement, joint limits and part colours are read from the `.sc` files, shapes from the STLs.

## Conventions

- Controls are 18 joint angles in radians, legs in the order `rf rm rr lf lm lr`, each `coxa femur tibia`.
- Zero is femur level and shin vertical. Positive femur raises the knee, positive tibia swings the foot outward.
- **Keep femur + tibia at or above -60 deg.** The model does not enforce it; on the robot the foot can hit the coxa.
- The body frame is the CAD one: +Y forward, +X right.

The same conventions apply to the whole project, see [Architecture](../../docs/architecture.md#conventions).

## Gait

Tripod gait: 0.8 s cycle, feet on the floor 55 % of it, 18 mm foot lift, body frame 66 mm up (about 30 mm under the belly).
Commands are vx (right), vy (forward) in m/s and wz (counter-clockwise) in rad/s.

- Good default: up to 0.12 m/s forward. Loaded legs stay under 80 % of stall at 0.08 m/s.
- Above about 0.15 m/s, shorten the cycle to 0.5-0.6 s. It reaches 0.2 m/s in simulation, but servos then sit at stall 23-25 % of the time.
- Servos touch their torque limit only on legs in the air at normal speed, because targets jump every 20 ms. A 10 ms update cuts that from 8 % of the time to 1 % (22 mm lift, 0.08 m/s). Check that the servos accept 100 Hz before using it.
- `leg_ik` raises `Unreachable` outside the joint limits, femur + tibia >= -60 deg included. Clamp commands before calling it.
- `walk.py` is open loop on a flat floor. `robot.py` adds the firmware's balancing.

## Assumptions to replace with measurements

- Printed parts 100 % filled; battery 120 g, board 40 g, antennas 8 g each, gas sensor 6 g, light 6 g, camera 1 g, wiring and screws 18 g (all in `build_from_cad.py`). Total 872 g.
- Servo torque and speed from seller data, interpolated to the 5.54 V rail. Stall torque is a peak, not a continuous rating.
- Servo stiffness (stall torque at 3 deg error), rotor inertia, foot friction 0.8 (in `build_model.py`).
- Not modelled: gear backlash and friction, printed-part flex, voltage sag, servo heating, PWM delay.
- Collision shapes are simple boxes, cylinders and spheres, checked for false contact only at femur 0 to 60 deg and tibia -60 to 45 deg.
