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

It is trained with PPO against the firmware's own C code (`../tarsus_core`) in MuJoCo, on seven kinds of random ground: hills, rough, stones, steps, slope, ditches and rubble. Friction, weight, servo strength, sensor errors and delay change from run to run.

## Results

**Simulated.** 14 s straight ahead at 0.09 m/s, on 126 pieces of ground not used in training:

| | Usual gait | Best fixed settings | Network |
|:---|---:|---:|---:|
| Distance, share of what was asked | 67 % | 103 % | 100 % |
| Too slow or too fast by, on average | 34 % | 18 % | **12 %** |
| Got less than half the way | 29 % | 6 % | 5 % |
| Turned off course | 15° | 4° | 5° |
| Mean tilt | 1.8° | 2.4° | 2.3° |
| Shaking, rad/s | 0.33 | 0.49 | 0.45 |
| Busiest servo, share of stall torque | 0.59 | 0.66 | 0.61 |
| Fell | 0 | 0 | 1 |

- *Usual gait* is what the robot does by itself. *Best fixed settings* are the best of 81 tries, the same for all ground, with the same heading hold as the network.
- Most of the gain over the usual gait comes from better settings and from holding the heading. What the network adds is a steadier speed, with a little less shaking and servo load.
- Steep slopes are the weak spot. Above about 12° it covers some 60 % of the way, and in 120 runs on slopes it fell twice. So did the fixed settings.
- The real ground, servos and depth sensor will differ. Try it first on low obstacles, with a hand near the power switch.

## Use it

Needs Python with `torch`, `mujoco`, `numpy` and `cffi`, and gcc. For video also `pillow` and `imageio-ffmpeg`. No graphics card is needed to train. From this folder:

```bash
python3 train.py --minutes 90                                    # to runs/walk/: policy.npz is the best so far. --resume goes on
python3 evaluate.py --policy runs/walk/policy.npz                # the table above, on ground of its own. --seed for other ground
python3 evaluate.py --find-fixed                                 # searches the best fixed settings again: fixed.json, where training starts
python3 video.py --policy runs/walk/policy.npz                   # usual gait and network side by side
cp runs/walk/policy.npz ../tarsus_ros/src/tarsus_walk/scripts/   # use it
```

The shipped network took 90 minutes on four processor cores: 1.7 million decisions, about four days of walking.

| File | What it is |
|:---|:---|
| `terrain.py` | the kinds of ground |
| `env.py` | the simulated robot as a training exercise, with the reward |
| `train.py`, `evaluate.py`, `video.py` | see above |
| `../tarsus_ros/src/tarsus_walk/scripts/brain.py` | height map, inputs, outputs and network, shared by training and the robot |

If you change what `brain.py` puts in or takes out, train again.
