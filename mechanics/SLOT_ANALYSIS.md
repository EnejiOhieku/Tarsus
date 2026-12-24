# Tarsus Link Slot Analysis

> [!WARNING]
> **Historical.** This describes the earlier prototype design, which was replaced by [`cad/`](../cad/README.md). Nothing here applies to the current robot.

Extracted geometry from the **original STLs** and the smoothed STEP parts, used to
place servos from the actual pockets instead of hand-typed constants.

## Method

| tool | what it does |
|---|---|
| `scripts/stl_features.py` | pure-numpy binary STL read; bbox, signed volume, dominant normals, planar-face census |
| `scripts/stl_circles.py` | RANSAC circle fit per candidate axis → hole/boss radius, centre, axial span |
| `scripts/part_features.py` | FreeCAD: every B-Rep face classified plane/cylinder, holes vs bosses, ray-cast concavity |
| `scripts/find_slots.py` | concave faces clustered by **shared B-Rep edges** → one cluster per recess |
| `scripts/solve_slot_frames.py` | per recess, solve the **oriented box** (axes + centre + size) from its wall planes |

A face is part of a recess if a ray leaving it along its outward normal
**re-enters** the solid. Concave faces sharing an edge belong to the same
feature. The oriented box is then the frame a servo must drop into.

Outputs are in `exports/analysis/`.

## Part local frames (all parts are prismatic plates)

| part | bbox (part coords) | extent | big faces | hinge / notable axis |
|---|---|---|---|---|
| `chassis_body` | X[−60,60] Y[−5,17] Z[−53.3,53.3] | 120 × 22 × 106.6 | ±Y (top/bottom) | Y = up, thickness 22 |
| `body_cover` | X[−43.4,43.4] Y[0,11] Z[−50.8,50.8] | 86.7 × 11 × 101.6 | ±Y | Y = up, thickness 11 |
| `hip_link` | X[−20,20] Y[−23.5,23.5] Z[−20,20] | 40 × 47 × 40 | ±X, ±Z | pitch clevis along **X**, yaw along **Z** |
| `femur_link` | X[−32,32] Y[−5,17.5] Z[−8,8] | 64 × 22.5 × 16 | ±Z (1168 mm²) | pivots along **Z**, bone along **X** |
| `tibia_link` | X[−20,20] Y[0.07,19.93] Z[−17.9,70.4] | 40 × 19.9 × 88.3 | ±X (1305 mm²) | knee pin along **X**, shank along **Z** |

The assembly lifts parts upright with `R_UPRIGHT` mapping part (x,y,z) → world
(x, −z, y), so **part +Y becomes world +Z (up)**.

## Servo model frame

`mg90s_servo_frame` — the part the builder inserts:

- bbox X[−25.20, 7.00] Y[−6.25, 6.08] Z[−31.96, 0.72], volume 7112.7 mm³
- **shaft along +Z, spline at the origin**, body extending to Z ≈ −32
- cross-section 32.2 (X) × 12.3 (Y)
- the body is **not centred on the shaft**: it reaches 25.2 one way in X and only
  7.0 the other, i.e. the case sits **9.1 mm off** the shaft axis

`mg90s_realistic` (the source) confirms the hardware: output boss r = 5.9 about
**+Y** at (5.38, 17.02, 0), mounting holes r = 1.25 at X = ±13.75 (27.5 spacing),
axis +Y, on the face Y = −11.28.

## Six coxa bays in the chassis

Solved pocket frames (part coords; world horizontal = (x, −z)):

| area | size (X×Z×Y) | part centre | radius | world angle |
|---|---|---|---|---|
| 491.3 | 16.57 × 26.69 × 17.00 | ( 20.81, 8.46, 34.83) | 40.57 | **−59.1°** |
| 491.3 | 16.57 × 26.69 × 17.00 | ( 20.81, 8.46, −34.83) | 40.57 | **+59.1°** |
| 491.3 | 16.57 × 26.69 × 17.00 | (−20.81, 8.46, 34.83) | 40.57 | **−120.9°** |
| 491.3 | 16.00 × 26.69 × 17.00 | (−25.00, 8.50, −36.65) | 44.36 | **+124.3°** |
| 335.4 | 16.00 × 24.00 × 17.00 | ( 44.00, 8.50, 0.00) | 44.00 | **0°** |
| 335.4 | 16.00 × 24.00 × 17.00 | (−44.00, 8.50, 0.00) | 44.00 | **180°** |

**The six bays are on a 60° hexagon: 0°, ±60°, ±120°, 180°.**

Independent proof — the chassis outer-rim angular histogram (5° bins) peaks at
−180/−175, −125/−120/−115, −65/−60, −10/0/+10, +55/+60, +110/+115/+120, +170/+180,
and the chassis footprint is 120.0 × 106.6 mm: a 60° six-arm layout gives
Z = X·sin 60° = 103.9 (observed 106.6), whereas a 45° layout would give 120 × 120.

## Tibia link

- The fork/clevis opens along **X**; the two prongs carry the knee pin.
- Knee pin hole on the raw STL: **r ≈ 3.5 at local (0, 10, −7.92)**, axis X,
  through (X −17.3 … +18.3).
- Foot ball: sphere r 3.05 at (0, 10, 70.37).
- Mid-shank lightening hole: r ≈ 6.9 at (0, 10, 45.27), axis X.
- **`tibia_link.step` contains 0 cylindrical faces** — the knee pin hole was
  never cut in the smoothed part (compare femur 4, hip 41, cover 78).

## Femur link

- Two through-windows 13 (X) × 24 (Y) × 17 (Z) centred at X = ±16.
- Proximal pivot r 1.5, axis Z, at (−27.15, 5.93); distal at (+27.04, 5.93).
- Two servo screw holes r ≈ 1.0 at X = ±4 (27.5 mm apart is *not* used here —
  these are 8 mm apart, i.e. the servo is screwed through its own case holes).

## Hip link

- Pitch clevis: r 3.5 counterbore about X at (−21.0, 17.509, 0).
- Yaw bore: r 3.5 about Z at (0, −17.509, 15.0).
- Large recesses at (18.0, 12.28, −0.06) and (0.76, −11.95, −17.94),
  7.49 × 17.9 × 4.0 — the two clevis openings.

## Consequences for the assembly builder

1. **Leg yaw angles were wrong.** `build_tarsus_assembly_v7.py` used
   `0, ±45, ±135, 180`; the chassis is a **60° hexagon**, so every leg was 15°
   off its arm. *Fixed:* legs now at `0, ±59.1, ±120.9, 180` with bay positions
   taken from the solved frames.
2. **Tibia knee pivot was wrong.** Builder and `smooth_brep_parts.py` both used
   Z = −5.95; the real hole is at **Z = −7.92** (≈ 2 mm along the shank), so the
   tibia was displaced about its own knee joint. *Fixed:* `TIBIA_KNEE_LOC` is now
   `[0, 10, -7.92]`.
3. **`tibia_link.step` has no knee bore at all** — the smoothing pass never cut
   it, so no snap/hole can be used there. *Open:* re-export the tibia with the
   bore, or model it natively.
4. **Coxa servo X offset.** The servo case sits 9.1 mm off its own shaft axis, so
   a shaft-only frame leaves the case off-centre in the bay. *Open:* compensate
   when the native servo part is rebuilt.
5. **`appearance.assign` was silently failing** — `pbr` requires
   `metallic, roughness, dielectric_ior`; the builder passed only two. *Fixed.*

## Status

| item | status |
|---|---|
| 60° hexagon leg layout | applied and **verified: worst yaw error 0.04°** |
| measured bay centres | applied (`frames_chassis_body.json`) |
| tibia knee at Z = −7.92 | applied — feet now land at Z = 0.0 (was −2.13) |
| resumable build (crash-safe) | applied — `TARSUS_RESUME=1` |
| rebuild + render validation | `tarsus_hex60_rebuild.sc` (its `rebuild60_*.png` renders were replaced by `exports/renders/`) |
| native parametric links | next stage |

## Verified result (`tarsus_hex60_rebuild.sc`)

37 joints, 0 errors, 0 conflicts, 38 bodies. Mirror pairs agree to 0.002 mm.

| leg | yaw | bay | error | hip r | knee r |
|---|---|---|---|---|---|
| rf | −59.14 | −59.10 | −0.04 | 40.57 | 129.73 |
| rm | 0.00 | 0.00 | 0.00 | 44.00 | 133.15 |
| rr | +59.14 | +59.10 | +0.04 | 40.57 | 129.72 |
| lf | −120.86 | −120.90 | +0.04 | 40.57 | 129.72 |
| lm | 180.00 | 180.00 | 0.00 | 44.00 | 133.15 |
| lr | +120.86 | +120.90 | −0.04 | 40.57 | 129.73 |

### Two things the rebuild exposed

1. **The bays are at two radii**: the diagonal bays sit at r = 40.57 mm, the
   front/rear bays at r = 44.00 mm, and their pockets differ in size
   (16.6×26.7 vs 16.0×24.0). A single "mount radius" is therefore wrong; each
   leg now uses its own measured bay.
2. **The neutral pose is nearly straight.** Femur −12°, tibia −35° ⇒ only a 23°
   knee bend, so the foot lands at r ≈ 192–196 mm on a 120 mm chassis
   (≈ 44 + 64 + 88, i.e. almost fully extended). This is the pre-existing
   `THETA_F_DEG = 12` / `THETA_T_DEG = 55` tuning, not the 60° change — but it
   dominates how the model reads and should be retuned for a real stance.