# Assembly

> [!NOTE]
> Nobody has built this yet. The steps come from the CAD model. Print and fit **one leg** before printing all six.

## Before printing

These sizes are assumed. Measure the real parts first:

- **MG92B servo:** total height and tab height. Adjust `coxa` and `femur` as described in the [CAD README](../cad/README.md#servos).
- **MaixSense A010:** mounting hole spacing (17.4 mm assumed).
- **OV2640 camera:** module size (8.5 mm square assumed).
- **MQ-4 gas sensor and LED star board:** diameters (19 mm and 20 to 21.3 mm assumed), see the [CAD README](../cad/README.md#gas-sensor-and-camera-light).
- **Power switch:** the cut-out suits a KCD11 rocker. It only switches a transistor on the board (less than 1 mA), so thin wire is enough.

## Parts

| Printed part | Quantity | Material |
|:---|:---|:---|
| `coxa`, `femur`, `tibia` | 6 each | PETG |
| `foot_cap` | 6 | TPU |
| `idler_bush` | 18 | PETG |
| `lower_body`, `upper_body`, `lid`, `battery_door` | 1 each | PETG |
| `head`, `camera_plate`, `camera_cover` | 1 each | PETG |

Print orientation is in the [CAD README](../cad/README.md#files). Files are in [`cad/exports`](../cad/exports).

| Bought part | Quantity |
|:---|:---|
| MG92B servo (femur) | 6 |
| MG90S servo (coxa, tibia) | 12 |
| FSR 400 foot sensor | 6 |
| Assembled main board | 1 |
| 2S LiPo, 2200 mAh (104 × 35 × 18 mm) or 3000 mAh (73.5 × 34 × 18.2 mm) | 1 |
| MaixSense A010 depth sensor | 1 |
| OV2640 camera, 120°, cable 75 mm or longer | 1 |
| MQ-4 gas sensor, bare (not on a module board) | 1 |
| White LED, 1 W, on a 20 mm star board, with a 14 × 14 × 6 mm stick-on heat sink | 1 |
| JST-PH leads: 2-pin × 2 (light, power switch), 3-pin × 1 (gas sensor) | 3 |
| Threaded Wi-Fi antenna with IPEX lead (or [internal antennas](../cad/README.md#internal-antennas-optional)) | 2 |
| Disc magnet, 5 mm diameter × 2 mm | 8 |
| Rocker switch | 1 |
| M2 and M3 screws and nuts | see the steps |

The schematic labels the foot sensors FSR402. The foot is designed around the smaller FSR 400, which connects the same way.

## 1. Legs (six times)

1. Fit the M3 nuts in the femur **before** the servos.
2. Fit the MG92B at the hip end of the femur and the MG90S at the knee end.
3. Trim the single-arm servo horns to 9.5 mm from axis to tip. Use the horn supplied with each servo, because the MG92B spline may differ.
4. Centre every servo electrically before fitting its horn. The zero pose is femur level and shin vertical.
5. Join each joint with the horn on one side and an `idler_bush`, M3×8 screw and M3 nut on the other.
6. Place the foot sensor, run its tail up the shin channel, and press on the foot cap.

## 2. Head

1. Fix the A010 upright with 2 × M2 screws through its ears, nuts behind.
2. Fit the camera to `camera_plate` and the plate to the head.
3. Solder three wires to the trimmed pins of the MQ-4 ([wiring](hardware.md#vision-mcu-pins-u8)) and two to the LED board. Clamp the sensor in the right ring of `camera_cover` with an M2×8 screw. Stick the heat sink on the LED board and fix it in the left ring with 2 × M2×4.
4. Screw the head to the upper body with 2 × M3×8 from below. Do this **before** joining the body halves.

## 3. Body

1. Glue the [lid magnets](../cad/README.md#lid-magnets) into the upper body posts and the lid ears. Check the polarity of every pair first. Put M3 nuts in the six floor pockets of the lower body.
2. Tilt each hip servo in, cable end first, and fix its tabs with M2 screws.
3. Fit the upper body with 4 × M3×10 from below, then 2 × M3×8 inside the rear deck.
4. Drop the A010 plug through the deck slot and run the camera cable up the back of the head. Lay the cable flat in its groove, then pass the gas sensor and light wires through the two holes in the neck roof and fit `camera_cover` with 4 × M2×4. Longer screws can reach the A010. The cover hides the A010 nuts, so tighten those first.
5. Fit the board on its four posts with 4 × M3×6.
6. Connect servos, foot sensors, camera, depth sensor, gas sensor, light, antennas and power switch. Use the [servo channel table](hardware.md#servo-channels).
7. Set the lid on its magnets, then fit the battery door with 2 × M2.

Complete [board bring-up](bring-up.md) on the bench before closing the body.

## Before it moves

- Limit the coxa joints to ±30°. Beyond that, neighbouring legs can collide.
- Check every [joint limit](architecture.md#joint-limits-on-the-robot) with the robot held off the ground.
