# CAD

The current mechanical design of Tarsus, v1. `spider_assembly.sc` is the whole robot with 18 moving joints.

- Use **SolidCraft 0.25.1** only. Do not open and save these files in another version. It is not on PyPI; get it from the project's GitHub releases.
- The `.sc` files are the source. Everything in `exports/` is generated.
- To put the robot together, see [Assembly](../docs/assembly.md).

<p align="center">
  <img src="exports/renders/spider_front.png" alt="Robot, front view" width="49%" />
  <img src="exports/renders/body_open.png" alt="Body with the lid removed" width="49%" />
</p>

## Files

### Printed parts

| File | What it is | Print |
|:---|:---|:---|
| `coxa.sc` | Hip bracket, 30 mm from yaw axis to femur axis. Same part for all six legs | PETG, supports |
| `femur.sc` | MG92B at the hip end, MG90S at the knee, 55 mm axis to axis | PETG, tab-plate side up |
| `tibia.sc` | Shin, 80 mm from knee axis to ground, channel for the foot sensor tail | PETG, supports |
| `foot_cap.sc` | Presses the FSR 400 foot sensor through a Ø4.6 mm nub | TPU |
| `idler_bush.sc` | Pivot sleeve, 3 per leg, with M3×8 and an M3 nut | PETG |
| `lower_body.sc` | Battery bay, six hip servo mounts, idler nuts | PETG, floor down; 36 mm bridges over the bay |
| `upper_body.sc` | Board bay on the servo deck, rocker switch, USB opening | PETG, deck down |
| `lid.sc` | Lift-off lid held by magnets, two antenna holes, hood over the USB port | PETG, top face down |
| `battery_door.sc` | Rear battery door, two M2 screws | PETG |
| `head.sc` | Holds the A010 upright, camera cable groove up the back | PETG, on its base, light supports |
| `camera_plate.sc` | Replaceable OV2640 plate | PETG, front face down |
| `camera_cover.sc` | Covers the camera flex on the back of the head, 4 × M2×4 | PETG, outer face down |

### Assemblies

| File | What it is |
|:---|:---|
| `spider_assembly.sc` | Whole robot, 18 revolute joints |
| `body_assembly.sc` | Body with hip servos, hip brackets and a 104 × 35 × 18 mm battery |
| `leg_assembly.sc` | One leg, 3 revolute joints |

### Reference shapes, not printed

| File | What it is |
|:---|:---|
| `main_board_ref.sc` | Main board with components, imported from `electronics/tarsus_main_board/fabrication/tarsus_main_board.step`. Rebuild it when the board changes |
| `battery_ref.sc` | 2S 2200 mAh LiPo with its power and balance leads. Pack 104 × 35 × 18 mm, lead route and plugs **assumed** |
| `a010_ref.sc` | A010 depth sensor. Ears, lens and infrared emitter scaled from photos |
| `camera_ref.sc` | OV2640 120° module with its flex to the board, **sizes assumed** |
| `antenna_ref.sc` | 2.4 GHz stick antenna with its SMA bulkhead, two on the lid, **sizes assumed** |
| `mg92b_ref.sc` | MG92B servo, **dimensions unverified** |
| `mg90s_ref.sc`, `horn_ref.sc` | MG90S servo, and the trimmed horn with its centre screw (3 per leg) |

In `exports/`, a part whose bodies have different colours is exported body by body, as `<part>_<body>.stl`. The board meshes `main_board_ref_<colour>.stl` come from `scripts/export_board.py`.

## Body axes

z = 0 is the hip servo spline reference, +y is forward, and the board is centred on x = y = 0. Hip axes in mm: corners (±32, ±53) with the legs at ±60° and ±120°, middles (±55.5, 0).

## Joint range

Zero is femur level and shin vertical. Positive raises the femur and swings the foot outward.

| Joint | One leg alone | On the robot |
|:---|:---|:---|
| Coxa | ±45° | **±30°** |
| Femur | ±90° | ±90° |
| Tibia (knee) | -60° to +90° | -60° to +90° |
| Femur + tibia | at least -60°, or the foot can hit the coxa | same |

At ±30° neighbouring legs stay at least 11 mm apart in every femur and knee pose checked. At 45° toward each other they collide.

## Sensor view

The front legs enter the A010's view when they swing inward past 0°: about 6 % is covered at 5° and 16 % at 15°. The camera always sees the front legs low in its image, below about 12° under the horizon.

## Servos

Six MG92B lift the femurs. Twelve MG90S drive the hips and knees.

**Measure an MG92B before printing `coxa` and `femur`.** The model uses 35 mm total height with the shaft, and 22.8 mm from the case bottom to the underside of the tabs. Both come from a seller's table for the 360° version. If yours differ, set these in *both* files:

- `lift_h` = total height − 0.29
- `lift_tab` = total height − tab height − 0.29

Hole spacing (27.5 mm) and spline position are assumed equal to the MG90S.

**Load:** in [simulation](../software/tarsus_sim/README.md), at 853 g on three legs, the femur servo runs at 30 to 37 % of stall torque depending on the pose. Keep the shin near vertical, because the knee is a weaker MG90S.

## Lid magnets

The lid is held by 8 disc magnets, 5 mm diameter × 2 mm thick: four in the body posts and four in the lid ears. Lips on all four sides stop it sliding.

- The pockets are 5.2 × 2.1 mm (`mag_d` and `mag_t` in both `lid.sc` and `upper_body.sc`). Print one corner first to test the fit.
- Check the polarity of every pair **before** gluing. Glue each magnet about 0.1 mm below flush.
- Lift the lid with a fingernail in the notch on either side. Do not pick the robot up by the lid.

## Internal antennas (optional)

Small stick-on 2.4 GHz antennas can replace the two in the lid holes. Stick them inside the front wall, one each side of the head, not on the lid, so no cable ties the lid down. Free wall is about 24 × 14 mm on the right and 25 × 10 mm on the left. Keep them off the battery, servo wires and the A010. Range is not tested.

## Still assumed

- Magnet pocket fit and holding force

- Camera module 8.5 mm square with a Ø7 mm lens barrel (the plate opening is Ø7.6 mm)
- Antennas 108 mm long, Ø10 mm
- A010 emitter height, ± 1 mm. Its lower edge is level with the lip that holds the sensor, so check that the lip does not block it
- A010 hole pitch 17.4 ± 0.5 mm and hole diameter, so the holes are slotted
- Rocker switch cut-out 13.8 × 8.8 mm (KCD11 size)
- Printed strength: not analysed or load-tested

## Collision check

Sweeps one joint of `leg_assembly.sc` and reports overlaps. From the repository root:

```bash
python3 cad/scripts/check_leg.py "$(which solidcraft-cli)" femur_pitch 0 90 5
```

Joints are `coxa_yaw`, `femur_pitch` and `knee_pitch`, followed by start, end and step in degrees. Add `knee_pitch=30` to hold another joint at an angle.
