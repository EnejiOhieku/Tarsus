# Tarsus spider v3 CAD

SolidCraft **0.25.1** only (not on PyPI; use the project's GitHub release). The `.sc` files are the source of truth;
everything in `exports/` is generated. Do not open and save these files with another version.

| File | What it is | Print |
|---|---|---|
| `coxa.sc` | hip bracket, yaw axis to femur axis 30 mm | PETG, supports |
| `femur.sc` | holds the femur and knee servos, 55 mm axis to axis | PETG, tab-plate side up |
| `tibia.sc` | shin, knee axis to ground 80 mm, FSR tail channel | PETG, supports |
| `foot_cap.sc` | presses the FSR 400 through a Ø4.6 nub | TPU |
| `idler_bush.sc` | pivot sleeve, 3 per leg, with M3×8 and an M3 nut | PETG |
| `lower_body.sc` | battery bay, six hip servo mounts, idler nuts | PETG, floor down; 36 mm bridges over the bay |
| `upper_body.sc` | board bay on the servo deck, rocker switch, USB opening | PETG, deck down |
| `lid.sc` | removable lid, two antenna holes, hood over the USB port | PETG, top face down |
| `battery_door.sc` | rear battery door, two M2 screws | PETG |
| `mg90s_ref.sc`, `horn_ref.sc` | servo and horn envelopes for fit checks | not printed |
| `body_assembly.sc` | body with hip servos, hip brackets and a 104 × 35 × 18 battery envelope | – |
| `leg_assembly.sc` | one leg, 3 revolute joints | – |

**Joint range** (0 = femur level, shin vertical; + raises the femur / swings the foot outward), single leg only:
coxa ±45°, femur ±90°, knee −60° to +90°, **and femur + knee ≥ −60°**, or the foot can hit the coxa.
The body and neighbouring legs will reduce this.

**Assembly:** trim the single-arm horn to 9.5 mm from its axis to the tip. Fit M3 nuts in the femur before the servos.

**Body axes:** z = 0 is the hip servo spline reference, y+ is forward, board centred on x = y = 0.
Hip axes: corners (±32, ±53) with the legs at ±60° / ±120°, middles (±55.5, 0).

**Body assembly:** M3 nuts in the six floor pockets → tilt each servo in, cable end first → M2 tab screws (a nut fits the
relief at the cable end) → upper body, 4 × M3×10 from below and 4 × M3×8 inside the front and rear decks → board on 4 × M3×6 →
lid, 4 × M3×10. Rocker switch cut-out 13.8 × 8.8 mm (KCD11 size); check its current rating. Antenna holes are Ø6.5 with one flat.

**Check:** `python3 cad/scripts/check_leg.py <solidcraft-cli> femur_pitch 0 90 5`
