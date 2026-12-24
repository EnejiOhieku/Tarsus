# Tarsus spider v3 CAD

SolidCraft **0.25.1** only (not on PyPI; use the project's GitHub release). The `.sc` files are the source of truth;
everything in `exports/` is generated. Do not open and save these files with another version.

| File | What it is | Print |
|---|---|---|
| `coxa.sc` | hip bracket, yaw axis to femur axis 30 mm; 2.75 mm wider on the idler side for the MG92B. Same part for all six legs | PETG, supports |
| `femur.sc` | MG92B at the hip end (deeper pocket), MG90S at the knee, 55 mm axis to axis | PETG, tab-plate side up |
| `tibia.sc` | shin, knee axis to ground 80 mm, FSR tail channel | PETG, supports |
| `foot_cap.sc` | presses the FSR 400 through a Ø4.6 nub | TPU |
| `idler_bush.sc` | pivot sleeve, 3 per leg, with M3×8 and an M3 nut | PETG |
| `lower_body.sc` | battery bay, six hip servo mounts, idler nuts | PETG, floor down; 36 mm bridges over the bay |
| `upper_body.sc` | board bay on the servo deck, rocker switch, USB opening | PETG, deck down |
| `lid.sc` | lift-off lid held by magnets, two antenna holes, hood over the USB port | PETG, top face down |
| `battery_door.sc` | rear battery door, two M2 screws | PETG |
| `head.sc` | A010 upright, camera cable groove up the back | PETG, on its base, light supports |
| `camera_plate.sc` | replaceable OV2640 plate, 8.5 mm module and Ø7.6 lens **assumed** | PETG, front face down |
| `a010_ref.sc` | A010 envelope, ears scaled from photos | not printed |
| `mg92b_ref.sc` | MG92B envelope, **dimensions unverified** | not printed |
| `main_board_ref.sc` | main board with components, imported from `electronics/tarsus_main_board/fabrication/tarsus_main_board.step`; rebuild it when the board changes | not printed |
| `mg90s_ref.sc`, `horn_ref.sc` | servo and horn envelopes for fit checks | not printed |
| `body_assembly.sc` | body with hip servos, hip brackets and a 104 × 35 × 18 battery envelope | – |
| `spider_assembly.sc` | whole robot, 18 revolute joints | – |
| `leg_assembly.sc` | one leg, 3 revolute joints | – |

**Joint range** (0 = femur level, shin vertical; + raises the femur / swings the foot outward), single leg only:
coxa ±45°, femur ±90°, knee −60° to +90°, **and femur + knee ≥ −60°**, or the foot can hit the coxa.
**On the robot, limit the coxa to ±30°.** Neighbouring legs then stay at least 11 mm apart in every checked femur and knee pose;
at 45° toward each other they collide.

**Sensor view:** the front legs enter the A010's view when they swing inward past 0° (about 6 % covered at 5°, 16 % at 15°).
The camera always sees the front legs in the lower part of its image, below about 12° under the horizon.

**Servos:** 6 × MG92B (femur lift) and 12 × MG90S (hip yaw, knee).
**Measure an MG92B before printing `coxa` and `femur`.** The model uses 35 mm total height with the shaft and 22.8 mm from the case
bottom to the underside of the tabs, from a seller's table for the 360° version. If yours differ, set `lift_h` = total height − 0.29 and
`lift_tab` = total height − tab height − 0.29 in *both* files. Hole spacing (27.5 mm) and spline position are assumed equal to the MG90S.
Use the horn that comes with the MG92B; its spline may not match the MG90S.

**Load (estimate, robot 830–870 g):** in a tripod gait the middle leg carries about half the weight. With the shin vertical the
femur servo needs about 1.6–1.7 kg·cm at femur 45° and 1.9 at 35°, against roughly 3.3 kg·cm stall at 5.5 V (between the listed 3.1 at 5 V
and 3.5 at 6 V). Keep the shin near vertical: the knee is still an MG90S.

**Assembly:** trim the single-arm horn to 9.5 mm from its axis to the tip. Fit M3 nuts in the femur before the servos.

**Body axes:** z = 0 is the hip servo spline reference, y+ is forward, board centred on x = y = 0.
Hip axes: corners (±32, ±53) with the legs at ±60° / ±120°, middles (±55.5, 0).

**Head assembly:** fix the head to the upper deck with 2 × M3×8 from below *before* joining the bodies; the front pair (M3×10)
goes through the head's feet into the lower body. A010: 2 × M2 through the ears, nuts behind. Its UART plug drops through the deck slot.
The camera flex runs from the board up the back of the head: about 65 mm, so use a 75 mm or longer cable.

**Body assembly:** M3 nuts in the six floor pockets → tilt each servo in, cable end first → M2 tab screws (a nut fits the
relief at the cable end) → upper body, 4 × M3×10 from below and 2 × M3×8 inside the rear deck (the front pair holds the head) → board on 4 × M3×6 →
lid, held by magnets (below). Rocker switch cut-out 13.8 × 8.8 mm (KCD11 size); check its current rating. Antenna holes are Ø6.5 with one flat.

**Lid magnets:** 8 × disc magnets, 5 mm diameter × 2 mm thick, four in the body posts and four in the lid ears. Glue each one in, about 0.1 mm below flush.
Check the polarity of every pair before gluing. The pockets are 5.2 × 2.1 mm (`mag_d`, `mag_t` in both `lid.sc` and `upper_body.sc`): print one
corner first to test the fit. Lips on all four sides stop the lid sliding. Lift it with a fingernail in the notch on either side.
Do not pick the robot up by the lid.

**Internal antennas (optional):** both ESP32 modules have antenna connectors, so small stick-on 2.4 GHz antennas can replace the two in the lid holes.
Stick them inside the front wall, one each side of the head, not on the lid, so no cable ties the lid down. Free wall is about
24 × 14 mm on the right and 25 × 10 mm on the left. Keep them off the battery, servo wires and the A010. Range is not tested.

**Check:** `python3 cad/scripts/check_leg.py <solidcraft-cli> femur_pitch 0 90 5`
