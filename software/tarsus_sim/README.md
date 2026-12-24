# tarsus_sim

MuJoCo model of Tarsus v1, with the leg kinematics and walking gait. Needs Python with `mujoco` and `numpy` (`pillow` for `--render`). ROS is only needed to regenerate the URDF.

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

| File | What it is |
|---|---|
| `tarsus.xml` | the model, **generated**, do not edit |
| `build_model.py` | URDF to `tarsus.xml`: adds floor, servos, foot and IMU sensors, `stand` pose |
| `gait.py` | leg IK and tripod gait, plain math with no libraries, meant to be ported to the Zephyr firmware |
| `walk.py` | drives the gait at the 50 Hz servo rate and checks it |
| `teleop.py` | live control: walking, speed, body height and yaw, pitch, roll |
| `emotes.py` | the emotes and dance that `teleop.py` plays |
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
- Open loop on a flat floor: no IMU or foot-sensor feedback yet.

## Assumptions to replace with measurements

- Printed parts 100 % filled; battery 120 g, board 40 g, antennas 8 g each, camera 1 g, wiring and screws 18 g (all in `build_from_cad.py`). Total 853 g.
- Servo torque and speed from seller data, interpolated to the 5.54 V rail. Stall torque is a peak, not a continuous rating.
- Servo stiffness (stall torque at 3 deg error), rotor inertia, foot friction 0.8 (in `build_model.py`).
- Not modelled: gear backlash and friction, printed-part flex, voltage sag, servo heating, PWM delay.
- Collision shapes are simple boxes, cylinders and spheres, checked for false contact only at femur 0 to 60 deg and tibia -60 to 45 deg.
