# Tutorial: use Tarsus, step by step

From an empty computer to a robot that inspects a gas station and hands you a report. Everything here runs with the **simulated robot**, which answers like the real one. No hardware needed.

Do the steps in order the first time. Each says what you should see.

| Step | What you learn | Time |
|:---|:---|:---|
| [1](#1-install) | Install | 10 min |
| [2](#2-start-the-simulated-robot-and-the-app) | Start the simulated robot and the app | 2 min |
| [3](#3-stand-up-and-walk) | Stand, walk, stop, sit | 5 min |
| [4](#4-camera-photos-videos-and-the-light) | Photos, videos, the light | 3 min |
| [5](#5-let-it-go-by-itself) | Let it go by itself | 5 min |
| [6](#6-find-a-gas-leak) | Find a gas leak | 5 min |
| [7](#7-inspect-and-get-the-report) | Inspect, and get the report | 15 min |
| [8](#8-tell-it-what-to-do-in-words) | Tell it what to do in words | 10 min |
| [9](#9-rough-ground) | Rough ground | 3 min |
| [10](#10-use-a-phone) | Use a phone | 5 min |
| [11](#11-use-ros-2) | RViz, maps and your own programs | 15 min |
| [12](#12-the-real-robot) | What is different with the real robot | |

Something does not work? [Problems and answers](#problems-and-answers).

## 1. Install

Linux, Python 3 (tried with 3.13) and `gcc`. On Ubuntu:

```bash
sudo apt install git gcc python3-venv ffmpeg          # ffmpeg only for MP4 videos
git clone https://github.com/EnejiOhieku/Tarsus.git
cd Tarsus
python3 -m venv .venv
source .venv/bin/activate                             # again in every new terminal
pip install -r software/tarsus_sim/requirements.txt -r software/tarsus_lair/requirements.txt
```

Check it:

```bash
python3 software/tarsus_sim/stand.py                  # ends with: All checks passed
```

## 2. Start the simulated robot and the app

Two terminals, both in the `Tarsus` folder with the environment active. Which one you start first does not matter.

```bash
python3 software/tarsus_lair/main.py                                 # terminal 1: the app
python3 software/tarsus_sim/robot.py --world pipeline --view         # terminal 2: the robot, in a gas station
```

- The app first says **No robot**, and **Servos off** a few seconds after the robot has started.
- `--view` shows the robot in its world. Drag to turn the view, scroll to zoom, `Tab` opens a panel with options. Leave `--view` out on a slow computer.
- You hear the robot's buzzer, servos and steps. `--no-sound` turns them off.
- Other places: `parlour`, `pipe`, `construction`, `warehouse`, `garden`. [All options](../software/tarsus_sim/README.md#the-simulated-robot).

![The simulated robot in the gas station](images/simulator.jpg)

To end, close the app and press `Ctrl` `C` in terminal 2.

## 3. Stand up and walk

1. Press the orange button **Switch servos on**. It says **Seated**.
2. Press it again, now **Stand up**. It says **Standing**.
3. Hold `W`. The robot walks, and stops when you let go. `S` is back, `A` and `D` are sideways, `Q` and `E` turn. The sticks on the screen do the same.
4. Walk slowly at a traffic cone. About 30 cm before it the robot stops by itself: **Something is 30 cm ahead**. You can still turn and walk back. Things lower than about 4 cm it steps over.
5. Press the red **Stop**, or the space bar. It stands still until you press **Continue**.
6. **Sit down**, then **Switch servos off** when you are done.

![The Drive page: camera, depth, legs, sticks, gas and battery](images/drive.jpg)

On **Posture** you lift, lower and lean the body, and on **Emotes** it waves or dances.

## 4. Camera, photos, videos and the light

The buttons lie on the camera picture:

| Button | What it does |
|:---|:---|
| Camera | Takes a photo, into `Pictures/Tarsus`. It also goes into the [report](#7-inspect-and-get-the-report) |
| **Record** | Starts a video. Press it again to save it |
| Lamp: **Auto**, **On**, **Off** | The light beside the camera. Each press takes the next. On **Auto** it is only as bright as the picture needs |

To see the light work, restart the robot in the dark:

```bash
python3 software/tarsus_sim/robot.py --world pipeline --dark --view
```

With the lamp on **Auto**, the number on the button climbs and the picture clears up within seconds.

## 5. Let it go by itself

Stand the robot up, switch on **AI walking** on the Drive page, and open **Go**.

1. Click the floor in the camera picture, or a spot on the map. It walks there, around obstacles. In `--world warehouse` click the top of the ramp: it walks up. Where the ground goes down out of sight it first stops, turns there and looks.
2. Press **Explore**. It looks at everything it can reach within 4 m and draws the map. This takes minutes. Press **Stop** when you have seen enough.
3. Press **Come back**. It returns to where it started.

In `--world parlour`, try **Find > ball**.

**AI walking** is a trained network that chooses how to walk. On gravel, and inside a pipe, the feet slip much less with it, so the map stays right.

If a foot gets caught on the way, the line under the map says *Stuck. Getting free*: it lifts its feet higher, backs up and tries again, and then goes on with its task.

## 6. Find a gas leak

The gas station has a leak, and so has `--world pipe`.

1. Start fresh: `python3 software/tarsus_sim/robot.py --world pipeline --view`, stand up, switch **AI walking** on.
2. Beside the battery you see **Gas** in ppm. It changes as the robot walks.
3. Open **Go** and choose **Follow > The gas to the leak**.
4. Watch the map. The robot stops here and there to measure, and red spots grow where there is more. Above 1000 ppm the reading turns red and the robot beeps.
5. After 2 to 5 minutes it stands in front of the leak: *The gas comes from about x …, y …*. The place is now on the map as **gas leak**.

![The Go page after the search: the map with the gas, and the leaking flange in the camera](images/go-leak.jpg)

To hide a leak yourself: `--world flat --leak 0.5 1.5` lets gas out 0.5 m to the right and 1.5 m ahead. `--cold` shows how the sensor warms up after switching on.

> [!WARNING]
> The gas values are estimates, and the robot is not made for explosive air. Read [Gas and inspections](../software/tarsus_lair/README.md#gas-and-inspections) before you use this with real gas.

## 7. Inspect, and get the report

Three ways, from least to most help:

| You want | On **Go**, choose |
|:---|:---|
| To drive yourself, and get a report of what you saw | Drive, take photos, then **Report > Make the report now** |
| The robot to do the round alone | **Report > Inspect this place**. No internet and no AI needed |
| An AI to coordinate it: closer looks, signs and gauges read, findings in words | **Report > Inspect with the assistant**. Optional, needs [step 8](#8-tell-it-what-to-do-in-words) |

Try the second one now, in the gas station, with the robot standing and **AI walking** on. It walks the whole place, takes a photo every metre, follows the gas, comes back, and the report opens in your browser. Allow 5 to 15 minutes. **Stop** ends it at any time, and **Make the report now** still gives you what it has.

<p align="center"><img src="images/report.jpg" alt="The first page of a report: map with the robot's way, the gas and the leak" width="60%" /></p>

The report has the map, findings, photos, the gas over time, and how far to trust it. To send it to somebody, take the file from `Documents/Tarsus`. To get a PDF, print it from the browser. **Report > Start a new map and report** begins a new one.

## 8. Tell it what to do in words

The assistant needs a key from a language model provider. [Token Harbor](https://tokenharbor.ai) has a free model that can read pictures.

1. Open **Assistant** under Settings (on a phone: **AI > Model**). Choose the provider, paste your key and press **Save and test**.
2. Stand the robot up and switch **AI walking** on.
3. Type in the panel on the right, for example:
    - `Walk half a metre, look around and tell me what you see.`
    - `Read the pressure gauge at the front right.`
    - `Inspect valve V1: go near it, take a photo and write down what you see.`
4. It shows its plan and each step. Write to it while it works to correct it. **Stop** ends it.

**To let it coordinate a whole inspection**, choose **Report > Inspect with the assistant** on **Go**, or say what matters to you: `Inspect this station: the three valves, the gauge and the gas. Write down what you find and make the report.` It plans the stops, looks, measures, writes down findings with photos and makes the report. Check what it wrote: the photos are in the report for that.

**Ideas** has more, for every place. An inspection with the assistant took 20 to 35 minutes in our trials, and a model can be wrong: read [what it can and cannot do](../software/tarsus_lair/README.md#the-assistant).

## 9. Rough ground

```bash
python3 software/tarsus_sim/robot.py --world rubble --view      # or hills, stones, steps, slope, ditches, pipes, tube
```

Stand up and drive ahead with **AI walking** off, then again with it on. With it the robot changes its height, step and gait for what it sees ahead. `--level 0.5` is easier, `--seed 2` gives another piece of ground. [How it was trained](../software/tarsus_rl/README.md).

**Get stuck, and get free:**

1. `python3 software/tarsus_sim/robot.py --world pipes --level 0.6 --seed 8 --view`, stand up, **AI walking** off.
2. Hold the left stick, or `W`. After about 25 cm its feet catch on a pipe. It walks on the spot, and 5 to 10 s later the picture says **I am stuck**, and why.
3. Let go and press **Free it**. It stands level, raises its body, lifts its feet high and climbs over. A stick, a key or **Stop** ends that at once.

While you steer it only tells you. When it walks by itself it does this on its own. [What it looks for, and what it tries](../software/tarsus_lair/README.md#when-it-gets-stuck).

## 10. Use a phone

1. [Build the app for Android](../software/tarsus_lair/README.md#build-for-android) and install it.
2. Put the phone and the computer into the same Wi-Fi. Close the app on the computer, or keep it: they link.
3. Start `robot.py` on the computer. The phone finds it within seconds.

If it does not: some networks keep devices apart, and a firewall may block TCP 7447 or UDP 7446. Then open **Settings > Connection** on the phone. A phone's own hotspot, with the computer in it, works best.

The phone has five places at the left: Drive, Go, Body, AI and Settings. Steps 3 to 8 work the same with a finger.

## 11. Use ROS 2

Needs ROS 2 Lyrical, [installed and built](getting-started.md#ros-2). In every terminal:

```bash
source software/tarsus_ros/install/setup.bash
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
```

**See it and drive it**

```bash
ros2 launch tarsus_bringup tarsus.launch.py                   # terminal 1: RViz
python3 software/tarsus_sim/robot.py --world room             # terminal 2: the robot, in the Python environment of step 1
ros2 run tarsus_bringup teleop                                # terminal 3: it lists its keys
```

**Map a room**: as above, but with `slam.launch.py` in terminal 1. Drive slowly along the walls. [Save the map](../software/tarsus_ros/README.md#map-a-room).

**Let it go by itself**: `guide.launch.py network:=true` in terminal 1, and `--world pipeline`. Stand it up with `teleop`, then:

```bash
ros2 topic echo /guide/answer &
ros2 topic pub --once /guide/ask std_msgs/msg/String "data: leak"         # or inspect, explore, home, find ball, report
```

**From your own program**: read the sensors, send speeds.

```bash
ros2 topic list
ros2 topic echo /gas
ros2 param set /tarsus_vision light.mode on
ros2 service call /tarsus/emote tarsus_msgs/srv/Emote "{name: hello}"
```

[All topics and services](superpowers/specs/2026-12-24-software-design.md), [controlling it from code](../software/tarsus_ros/README.md#control-it-from-your-own-code).

## 12. The real robot

**It has not been built yet**, so nobody has tried this. The app and ROS are used the same way. Before that:

1. Build it: [assembly](assembly.md).
2. Power it for the first time by the [bring-up guide](bring-up.md), with nothing skipped.
3. Flash both firmwares, store the Wi-Fi, and calibrate servos and IMU: [main firmware](../software/tarsus_firmware/README.md#first-use), [vision firmware](../software/tarsus_vision_firmware/README.md#build-and-flash).
4. Make the first steps on a stand with the legs in the air, then on the floor with a hand near the power switch.

Expect it to walk worse than in the simulation: real feet slip, servos are weaker when warm, and Wi-Fi has gaps.

## Problems and answers

| What you see | What to do |
|:---|:---|
| `cannot load the model`, or errors about the XML | `pip install` of step 1 in the active environment. The model needs MuJoCo 4 |
| `this computer is too slow` | Leave out `--view`. If that is not enough, add `--no-video` |
| The app says **No robot** | Is `robot.py` running, and without `no Zenoh router yet`? If the app runs on another device, see [step 10](#10-use-a-phone) |
| **Stand up** is refused, or the robot sits down | The app says why in the line under the title. After a fault, press **Clear fault** |
| It stands and does not walk | Something higher than 4 cm is ahead, or a slope of more than about 15°. Or you pressed **Stop**: press **Continue** |
| It walks and does not get on | Press **Free it** on the picture |
| **Follow > The gas to the leak** is not in the list | The gas sensor does not answer |
| *The gas sensor is still warming up* | Wait 1 to 4 minutes. The simulated one does this only with `--cold` |
| *It did not find where it comes from* | Walk a metre or two to another spot and start again |
| The map is smeared | **Report > Start a new map and report**, and switch on **AI walking** |
| No sound from the simulated robot | `pip install sounddevice` in the environment, or install `pulseaudio-utils` |
| The assistant stops with a message about the model | Choose another one in the assistant's settings. Free models have limits |
| The app closed or froze | **Settings > Connection** shows a report of it |
