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
| `mg90s_ref.sc`, `horn_ref.sc` | servo and horn envelopes for fit checks | not printed |
| `leg_assembly.sc` | one leg, 3 revolute joints | – |

**Joint range** (0 = femur level, shin vertical; + raises the femur / swings the foot outward), single leg only:
coxa ±45°, femur ±90°, knee −60° to +90°, **and femur + knee ≥ −60°**, or the foot can hit the coxa.
The body and neighbouring legs will reduce this.

**Assembly:** trim the single-arm horn to 9.5 mm from its axis to the tip. Fit M3 nuts in the femur before the servos.

**Check:** `python3 cad/scripts/check_leg.py <solidcraft-cli> femur_pitch 0 90 5`
