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
- On the robot the **obstacle stop** comes first. It lets the robot walk up slopes of about 15° and over steps of 4 cm. [Measured here](#the-obstacle-stop).
- Earlier versions of this page called slopes the weak spot. That was a fault of the test ground: a steep bank of 4 to 8 cm stood around the start. It is now a kind of its own, `bank`, and `slope` begins gently.
- The real ground, servos and depth sensor will differ. Try it first on low obstacles, with a hand near the power switch.

## Getting stuck

**Why it happens.** In the simulation there was one cause: something higher than the step, 18 mm with the usual gait and at most 35 mm with the network. With the ground 30 % lower, nothing got stuck on pipes and steps. Twice the friction or twice the servo strength changed nothing. Of 23 stuck runs on pipes, steps of 50 mm freed all, steps of 35 mm a third, and the wave gait with 35 mm made it worse. The belly touched the ground only some of the time.

The app therefore [notices when it is stuck, and gets free with high steps](../tarsus_lair/README.md#when-it-gets-stuck). `stuck.py` measures that, with the app's own code against the simulated robot, on the same pieces of ground with and without.

**Simulated**, 30 pieces of each kind of ground, not used while building this, and with [the obstacle stop of that time](#the-obstacle-stop), which held the robot before many slopes and steps. The depth pictures arrive 0.1 s late, as over a network. The goal is 1.3 m ahead, and it has 75 s at most:

| | Really stuck, without | At the goal, without | At the goal, with | Held by the obstacle stop, with | Time to the goal, without and with |
|:---|---:|---:|---:|---:|---:|
| **Usual gait:** pipes | 97 % | 7 % | 97 % | 3 % | 72 s, 20 s |
| slope | 3 % | 40 % | 33 % | 60 % | 13 s, 13 s |
| ditches | 23 % | 80 % | 87 % | 10 % | 20 s, 16 s |
| steps | 10 % | 37 % | 43 % | 57 % | 23 s, 22 s |
| tube | 77 % | 43 % | 100 % | 0 % | 52 s, 19 s |
| flat, hills, rough | 21 % | 88 % | 92 % | 8 % | 21 s, 16 s |
| **Network:** pipes | 27 % | 87 % | 100 % | 0 % | 24 s, 16 s |
| slope | 0 % | 53 % | 53 % | 47 % | 11 s, 11 s |
| ditches | 0 % | 100 % | 100 % | 0 % | 13 s, 13 s |
| steps | 0 % | 77 % | 77 % | 23 % | 14 s, 15 s |
| tube | 0 % | 100 % | 100 % | 0 % | 14 s, 14 s |
| flat, hills, rough | 4 % | 97 % | 97 % | 3 % | 13 s, 13 s |

- It tried to get free 215 times, also with the obstacle stop switched off, and managed 209 times (97 %), in 5 s each. Before that it needs about 3 s to notice. In nearly all cases the first way was enough.
- It never fell, in 1560 runs. 17 alarms were false: it was getting on at more than 60 % of its speed. Most of them were inside a tube, none on flat ground.
- Most failures were on steps that go down: it does not walk on where it cannot see the floor. On the steepest slopes, about 15°, it gave up in 3 of 60 runs in which it would have got on slowly.
- **Steered by a person**, with the app only watching: really stuck 83 times on pipes, noticed 82 times, half of them within 3.2 s and 90 % within 7.6 s. In 8 of 67 other runs it said so although the robot was only slow.

**In the gas station** (simulated), an inspection with the usual gait, 8 rounds each, ended after 8 minutes:

| | Without | With |
|:---|---:|---:|
| Really stuck | 48 times, 1610 s together | 12 times, 40 s together, and 46 times 5 s to get free |
| Came home in time | 0 of 8 | 7 of 8 |
| Floor it saw | 28.0 m² | 33.3 m² |
| Map off by | 0.45 m | 0.13 m |
| False alarms | | 3 |
| Fell | 0 | 0 |

**The signs**, in moments when the robot was really stuck, and in moments when it was getting on:

| | Noticed when stuck | False |
|:---|---:|---:|
| Told to turn, and no turn | 23 % | 0.2 % |
| Jerks from side to side | 99.8 % | 32 % |
| A foot hangs in the air | 31 % | 2.5 % |
| Swings aside | 67 % | 4.4 % |
| Tilts more and more | 0 % | 0.3 % |
| The ground ahead does not come nearer | 61 % | 0.2 % |
| Its place on the map stays | 30 % | 3.1 % |
| The same, and feet or tilt agree | 12 % | 1.1 % |
| **All together: stuck** | **92 %** | **2.4 %** |
| All together: unknown | 7 % | 17 % |

No sign is good enough alone. The best ones are blind most of the time, and the one that notices everything is wrong a third of the time. The tilt never helped. The moments count from the first one, so part of the *unknown* is the time it needs to be sure.

### The obstacle stop

Until January 2027 the stop halted the robot for anything nearer than 30 cm in a fixed part of the depth picture, and rising ground is that too. Now it [follows the ground ahead](../tarsus_vision_firmware/README.md#obstacle-stop). A `~` after a kind of ground brings the old one back:

```bash
python3 stuck.py --fields 20 --kinds slope slope~ steps steps~
```

**Simulated**, 20 new pieces of each kind, the same for both, with getting free switched on:

| | At the goal, old and new stop | Held by it, old and new |
|:---|---:|---:|
| **Usual gait:** slope | 40, 85 % | 55, 5 % |
| steps | 30, 70 % | 70, 0 % |
| hills | 85, 95 % | 15, 0 % |
| pipes | 90, 100 % | 10, 0 % |
| tube | 95, 100 % | 5, 0 % |
| ditches | 70, 100 % | 30, 0 % |
| rough | 95, 100 % | 5, 0 % |
| **Network:** slope | 65, 90 % | 35, 10 % |
| steps | 55, 95 % | 45, 0 % |
| hills | 90, 100 % | 10, 0 % |
| pipes, tube, ditches, rough | 100, 100 % | 0, 0 % |

- It never fell, in 1120 runs. The slopes that still held it were all of about 15°, the steepest here.
- The usual gait now gets stuck on steps more often, 60 % of the runs instead of 10 %: it walks up to edges that used to stop it. Most of the time it then gets free.
- **Single things**, at the usual height and with the body raised: walls, thin posts, a shoe, bars from 60 to 200 mm and edges and pipes from 45 mm all stop it 27 to 30 cm away. With the body raised the old stop missed edges, pipes and bars of 45 to 70 mm.
- Ramps of 18 to 20° are at the limit: it walks up in short pieces, or stops at their foot. From 22° it stays at the foot.

### The app's map, on slopes and at edges

The app's own map follows the ground since January 2027, [like the stop](../tarsus_lair/README.md#slopes-steps-and-edges), so *Go* and *Inspect* use slopes and steps. `ways.py` sends the robot to a place 2 m ahead, across ground it has to cross or must not:

```bash
python3 ways.py
```

**Simulated**, 12 new pieces of each kind, the same for both maps:

| Ahead, with the usual gait | At the goal, old and new map | Fell, old and new | Nearest to the edge, old and new |
|:---|---:|---:|---:|
| ramp up, 8 to 14° | 0, 12 of 12 | 0, 0 | |
| ramp down, 8 to 14° | 0, 12 of 12 | 0, 0 | |
| ramp up and down again | 0, 12 of 12 | 0, 0 | |
| steps of 16 to 28 mm, up or down | 0, 9 of 12 | 0, 0 | |
| hills, level floor, a wall with a way around | 12, 12 of 12 each | 0, 0 | |
| an edge, 6 to 30 cm deep | cannot be reached | 6, 0 of 12 | 1, 22 cm |
| a ditch 12 to 28 cm wide, 6 to 25 cm deep | cannot be reached | 4, 0 of 12 | 1, 17 cm |
| a bank 70 cm wide with drops beside it | 12, 12 of 12 | 0, 0 | 16, 17 cm |
| up a ramp, and an edge at its end | cannot be reached | 0, 0 of 12 | 88, 22 cm |

- *Nearest* is the distance from the middle of the robot. Its feet reach 15 cm ahead and 13 cm to the side.
- **The old map was not safe at edges.** It drew floor across ditches, and looked only at the middle of its way, so it walked along an edge with its feet over it. Before this trial that was not known.
- Another 120 pieces with edges, ditches and banks, 30 of each of the last four kinds, with the new map alone: it never fell or went over an edge, and came no nearer than 17 cm. After the last changes (how it walks when the map may be wrong, see below) 60 more: the same, no nearer than 19 cm.
- **Getting free** works at least as well: in `stuck.py` with slopes, steps, hills, ditches and pipes, 20 of each, 98 of 100 runs reached the goal with the old map and all 100 with the new one.
- **Over steps it often stops short.** It crossed them, but on 13 of 27 pieces (12 in the table and 15 more) it stopped 45 to 65 cm before the goal and said it had arrived: its feet slip there, and nothing on the robot measures that. On ramps that happened once in 15 more.
- **With AI walking**, 12 other pieces of each kind (`--network`), it is the same picture:

| Ahead, with the network | At the goal, old and new map | Fell or went over the edge, old and new | Nearest to the edge, old and new |
|:---|---:|---:|---:|
| ramps: up, down, over | 0, 12 of 12 each | 0, 0 | |
| steps | 0, 11 of 12 | 0, 0 | |
| hills | 11, 12 of 12 | 0, 0 | |
| level floor, a wall with a way around | 12, 12 of 12 each | 0, 0 | |
| an edge | cannot be reached | 1, 0 of 12 | 0, 17 cm |
| a ditch | cannot be reached | 1, 0 of 12 | 1, 18 cm |
| a bank with drops beside it | 10, 12 of 12 | 0, 0 | 20, 18 cm |
| up a ramp, and an edge at its end | cannot be reached | 1, 0 of 12 | 5, 19 cm |

**Whole inspection rounds** with getting free switched on (`stuck.py --station 2 --world pipe`), a few only. None fell:

| Place | Came home, old and new map | Floor seen, old and new | Map off at the end, old and new |
|:---|---:|---:|---:|
| Warehouse | 2, 2 of 2 | 13.5, 13.1 m² | 4, 11 cm |
| Gas station | 2, 2 of 2 | 32.8, 36.2 m² | 10, 19 cm |
| Inside the pipe | 2 of 2, 3 of 4 | 3.8, 4.5 m² | 39, 26 cm |

- These rounds showed a danger of its own. Where nothing shows that it gets on, as in a smooth pipe, it can take itself for stuck. Its map then lags behind, and it came too near the open end of the pipe. With an earlier state of the new map it fell there in two of 12 rounds. Since then it walks only onto floor it sees at that moment as long as its map may be wrong: 8 more rounds in the pipe, half of them with getting free switched off, none fell.

**What is missing:**

- **It does not notice ditches narrower than about 8 cm.** They were not tried either.
- It does not go down where it cannot see the floor behind the edge, like a sharp ridge or a slope of more than about 15°.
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
python3 ways.py                                                  # the app's Go over slopes, steps and in front of edges, about 6 minutes
python3 stuck.py                                                 # getting stuck and free, about 15 minutes. --station 8: in the gas station. --hand: a person steers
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
