# tarsus_rl

Teaches Tarsus to walk on rough ground by reinforcement learning, in simulation.

**State: works in simulation, never tried on the robot.** The trained network is in [`tarsus_walk`](../tarsus_ros/README.md#walk-on-rough-ground), which runs it over ROS 2. This folder is only needed to train, compare or film.

## What it learns

Five times a second the network looks at the ground and chooses how to walk. The robot's own firmware still works out the legs and keeps its limits, and the network cannot move a single joint.

| In | Out, as a `BodyCommand` |
|:---|:---|
| Point cloud, kept as a height map of 0.64 × 0.4 m around the robot | Speed, 0.4 to 1.3 times what you ask |
| IMU: tilt, turning, shaking, and how far it has turned off course | Small steering corrections. Holding the heading is plain arithmetic around the network |
| Load on each foot | Body height, pitch and roll |
| Speed you ask for, speed and height it has now, its last answer | Gait, step height, step time, share of time on the ground |

It is trained with PPO against the firmware's own C code (`../tarsus_core`) in MuJoCo, on random ground: hills, rough, stones, steps, slope, ditches and rubble. Since January 2027 also over pipes that lie across the way and inside a pipe, and more often on the kinds where it does badly. Friction, weight, servo strength, sensor errors and delay change from run to run.

## Results

**Simulated.** 14 s straight ahead at 0.09 m/s, on 216 pieces of ground not used in training, 24 of each kind. The obstacle stop is left out, to see what the legs can do:

| | Usual gait | Best fixed settings | Network |
|:---|---:|---:|---:|
| Distance, share of what was asked | 63 % | 102 % | 100 % |
| Too slow or too fast by, on average | 37 % | 16 % | **10 %** |
| Got less than half the way | 33 % | 6 % | 2 % |
| Turned off course | 18° | 5° | 5° |
| Mean tilt | 1.8° | 2.1° | 2.2° |
| Shaking, rad/s | 0.35 | 0.49 | 0.47 |
| Busiest servo, share of stall torque | 0.60 | 0.67 | 0.62 |
| Fell | 0 | 0 | 1 |

- *Usual gait* is what the robot does by itself. *Best fixed settings* are the best of 81 tries, the same for all ground, with the same heading hold as the network.
- Most of the gain over the usual gait comes from better settings and from holding the heading. What the network adds is a steadier speed, with a little less shaking and servo load.
- Pipes across the way are the weak spot: 79 % of the way, against 96 to 110 % on all other ground. Its steps are at most 35 mm high, and some pipes are higher. [Getting free](#getting-stuck) takes care of them.
- On the robot the **obstacle stop** comes first. It looks at how near something is, not at how high. In the simulation it held the robot before slopes of 6° and more about half the time, and before most steps. [More on that](#getting-stuck).
- Earlier versions of this page called slopes the weak spot. That was a fault of the test ground: a steep bank of 4 to 8 cm stood around the start. It is now a kind of its own, `bank`, and `slope` begins gently.
- The real ground, servos and depth sensor will differ. Try it first on low obstacles, with a hand near the power switch.

## Getting stuck

**Why it happens.** In the simulation there was one cause: something higher than the step, 18 mm with the usual gait and at most 35 mm with the network. With the ground 30 % lower, nothing got stuck on pipes and steps. Twice the friction or twice the servo strength changed nothing. Of 23 stuck runs on pipes, steps of 50 mm freed all, steps of 35 mm a third, and the wave gait with 35 mm made it worse. The belly touched the ground only some of the time.

The app therefore [notices when it is stuck, and gets free with high steps](../tarsus_lair/README.md#when-it-gets-stuck). `stuck.py` measures that, with the app's own code against the simulated robot, on the same pieces of ground with and without.

**Simulated**, 30 pieces of each kind of ground, not used while building this. The goal is 1.3 m ahead, and it has 75 s at most:

| | Really stuck, without | At the goal, without | At the goal, with | Held by the obstacle stop, with | Time to the goal, without and with |
|:---|---:|---:|---:|---:|---:|
| **Usual gait:** pipes | 93 % | 10 % | 100 % | 0 % | 70 s, 20 s |
| slope | 0 % | 47 % | 47 % | 53 % | 13 s, 13 s |
| ditches | 17 % | 80 % | 90 % | 10 % | 21 s, 16 s |
| steps | 27 % | 40 % | 53 % | 43 % | 30 s, 21 s |
| tube | 77 % | 30 % | 97 % | 3 % | 54 s, 19 s |
| flat, hills, rough | 22 % | 92 % | 94 % | 6 % | 20 s, 16 s |
| **Network:** pipes | 37 % | 90 % | 100 % | 0 % | 25 s, 15 s |
| slope | 0 % | 60 % | 60 % | 40 % | 11 s, 11 s |
| ditches | 0 % | 100 % | 100 % | 0 % | 13 s, 13 s |
| steps | 3 % | 90 % | 90 % | 7 % | 14 s, 14 s |
| tube | 0 % | 100 % | 100 % | 0 % | 14 s, 14 s |
| flat, hills, rough | 2 % | 97 % | 99 % | 1 % | 14 s, 13 s |

- It tried to get free 204 times, also with the obstacle stop switched off, and managed 198 times (97 %), in 5 s each. Before that it needs about 3 s to notice. In nearly all cases the first way was enough.
- It never fell, in 1560 runs. 7 alarms were false: it was getting on at more than 60 % of its speed. None of them on flat ground.
- All 6 failures were on steps that go down: it does not walk on where it cannot see the floor.

**In the gas station** (simulated), an inspection with the usual gait, 8 rounds each, ended after 8 minutes:

| | Without | With |
|:---|---:|---:|
| Really stuck | 52 times, 1239 s together | 11 times, 36 s together, and 39 times 5 s to get free |
| Came home in time | 1 of 8 | 6 of 8 |
| Floor it saw | 28.8 m² | 31.4 m² |
| Map off by | 0.45 m | 0.17 m |
| False alarms | | 4 |
| Fell | 0 | 0 |

**The signs**, in moments when the robot was really stuck, and in moments when it was getting on:

| | Noticed when stuck | False |
|:---|---:|---:|
| Told to turn, and no turn | 19 % | 0.1 % |
| Jerks from side to side | 99.6 % | 31 % |
| A foot hangs in the air | 33 % | 1.6 % |
| Swings aside | 60 % | 3.4 % |
| Tilts more and more | 0 % | 0.3 % |
| The ground ahead does not come nearer | 56 % | 0.1 % |
| Its place on the map stays | 39 % | 2.6 % |
| The same, and feet or tilt agree | 19 % | 0.4 % |
| **All together: stuck** | **90 %** | **1.8 %** |
| All together: unknown | 9 % | 16 % |

No sign is good enough alone. The best ones are blind most of the time, and the one that notices everything is wrong a third of the time. The tilt never helped. The moments count from the first one, so part of the *unknown* is the time it needs to be sure.

**What is missing:**

- **The obstacle stop holds the robot before slopes and most steps.** It stops for anything nearer than 30 cm in the middle of the depth picture, and rising ground is that too. In the simulation slopes of 4° were free, and from 6° it held the robot half of the time and more. No way of walking helps there. The obstacle stop would have to look at height and tilt as well. It is a safety function, so it was left as it is.
- It does not go down steps when it cannot see the floor behind the edge.
- A network trained for getting free is not needed for this ground: the fixed moves manage more than 80 %.
- The real floor is slippery or soft in ways that are not simulated, and the real depth sensor sees less. The limits in `free.py` will need another look on the real robot.

## Train longer on a graphics card

[**Open the notebook in Google Colab**](https://colab.research.google.com/github/EnejiOhieku/Tarsus/blob/main/software/tarsus_rl/colab.ipynb), choose a T4 GPU, and run all. It goes on from the shipped network, saves to your Google Drive, compares old and new, and gives you a `policy.npz` for the app. On your own NVIDIA card: `python3 train_gpu.py --hours 4`.

- `train.py` gains nothing from a graphics card: nearly all its time goes into physics on the processor. `train_gpu.py` moves the physics to the card with [MuJoCo Warp](https://github.com/google-deepmind/mujoco_warp) and simulates thousands of robots at once. The robot's own C code still runs in the loop, on the processor.
- Without a card, `test_gpu.py` shows that both worlds agree: reward, tilt, shaking and distance within about 2 %. **It has not run on a real card yet**, so its speed is unknown. The training prints it: decisions per second. `train.py` reaches about 300 on four cores.
- Always compare with `evaluate.py` before you use a new network. The training's own score is not the exact simulator.

## Use it

Needs Python with `torch`, `mujoco`, `numpy` and `cffi`, and gcc. For video also `pillow` and `imageio-ffmpeg`. No graphics card is needed to train. From this folder:

```bash
python3 train.py --minutes 90                                    # to runs/walk/: policy.npz is the best so far. --resume goes on
python3 evaluate.py --policy runs/walk/policy.npz                # the table above, on ground of its own. --seed for other ground
python3 evaluate.py --find-fixed                                 # searches the best fixed settings again: fixed.json, where training starts
python3 video.py --policy runs/walk/policy.npz                   # usual gait and network side by side
python3 stuck.py                                                 # getting stuck and free, about 12 minutes. --station 8: in the gas station
cp runs/walk/policy.npz ../tarsus_ros/src/tarsus_walk/scripts/   # use it over ROS
cp runs/walk/policy.npz ../tarsus_lair/                          # and in the app. Or load the file in the app itself
```

The shipped network took 90 minutes on four processor cores: 1.7 million decisions, about four days of walking.

**A longer training is saved in `checkpoint/`, and is not in use.** Ten hours in January 2027 with a larger network, 4.8 million decisions. Against the shipped network, on the same ground (simulated):

| | Shipped | `checkpoint/policy.npz` |
|:---|---:|---:|
| 270 runs on all nine kinds: distance, share of what was asked | 95 % | 99 % |
| The same runs: fell | 1 | 6 |
| 240 more runs on slope and pipes: under half the way | 24 % | 21 % |
| The same runs: fell | 0 | 8 |

In these runs `slope` still was the ground with the steep bank, now `bank`. It gets a little further but falls more often, so the robot keeps the shipped one. To go on training from there (the newest state is in `last.pt`, every lesson in `log.csv`):

```bash
mkdir -p runs && cp -r checkpoint runs/long
python3 train.py --out runs/long --resume --sizes 256 128 --minutes 600
```

| File | What it is |
|:---|:---|
| `terrain.py` | the kinds of ground |
| `env.py` | the simulated robot as a training exercise, with the reward |
| `train.py`, `evaluate.py`, `video.py` | see above |
| `colab.ipynb`, `train_gpu.py`, `gpu_env.py`, `batch.c` | the same training for thousands of robots on a graphics card |
| `../tarsus_ros/src/tarsus_walk/scripts/brain.py` | height map, inputs, outputs and network, shared by training and the robot |

If you change what `brain.py` puts in or takes out, train again, and copy it to `../tarsus_lair` too.
