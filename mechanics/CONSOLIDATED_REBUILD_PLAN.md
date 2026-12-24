# Tarsus Master Assembly — Consolidated Rebuild Plan

> [!WARNING]
> **Historical.** This describes the earlier prototype design, which was replaced by [`cad/`](../cad/README.md). Nothing here applies to the current robot.

Status when written: **planned, not started.** The coxa-servo defect is fixed and the verified
file is the working master. Remaining defects are grouped here so they are fixed
in **one** rebuild pass rather than several.

- Working master: [`solidcraft/tarsus_master_assembly.sc`](solidcraft/tarsus_master_assembly.sc)
- Pre-fix backup: `solidcraft/tarsus_master_assembly_before_coxa_fix.sc`
- Builder: [`scripts/build_tarsus_assembly_v7.py`](scripts/build_tarsus_assembly_v7.py)
- One-shot repair (already applied): [`scripts/fix_coxa_servos.py`](scripts/fix_coxa_servos.py)
- Verification: [`scripts/verify_coxa_fix.py`](scripts/verify_coxa_fix.py)

Current master: 38 bodies, 37 joints (19 rigid + 18 revolute), 0 errors,
0 joint conflicts.

---

## 1. Defects already fixed

### 1.1 Six coxa servos stacked at the world origin — FIXED

All six `servo_coxa_<leg>` occurrences sat at COM `(-8.55, -0.05, -18.75)`
(Z −31.96 … +0.29), i.e. hanging ~30 mm below a chassis occupying Z 28.1 … 50.1.
Six chassis bays rendered empty.

Two independent causes:

1. `joint_mount_coxa_servo_<leg>` was created with no `at` frame. A rigid
   `joint.as_built` defaults to **b's origin**, so all six recorded `(0,0,0)`
   instead of their bay (the revolute `joint_coxa_<leg>` already passed one).
2. The servo basis `[u_rad, u_pitch, u_up]` is **left-handed**: because
   `u_rad × u_pitch = −u_up`, its determinant is **−1**. `occurrence.move`
   refuses mirror matrices, so the placement was silently rejected and each
   servo stayed at the part origin.

Fixes applied to the builder:

- explicit `at` frame on the six mount joints (`point = M`, `z = u_up`);
- basis changed to `[u_rad, u_up × u_rad, u_up]` (det = +1, X radial, Z up).

Verified in the saved master — every servo distinct, mirror-symmetric, and
seated in its bay:

| leg | COM | bbox Z | det |
|---|---|---|---|
| rf | ( 18.92, −28.09, 31.35) | 18.14 → 50.39 | +1 |
| rm | ( 32.25,  −0.05, 31.33) | 18.14 → 50.39 | +1 |
| rr | ( 18.99,  28.02, 31.33) | 18.14 → 50.39 | +1 |
| lf | (−18.99, −28.02, 31.33) | 18.14 → 50.39 | +1 |
| lm | (−32.25,   0.05, 31.33) | 18.14 → 50.39 | +1 |
| lr | (−18.92,  28.09, 31.35) | 18.14 → 50.39 | +1 |

Deck top is Z 50.1, so `zmax = 50.39` is the servo flush in the bay.

### 1.2 Builder output paths are now parameterised

`build_tarsus_assembly_v7.py` honours `TARSUS_MASTER_OUT` and
`TARSUS_RENDER_PREFIX`, so a rebuild can never clobber the working master or the
existing renders:

```sh
TARSUS_MASTER_OUT=mechanics/solidcraft/tarsus_rebuild.sc \
TARSUS_RENDER_PREFIX=rebuild \
python3 mechanics/scripts/build_tarsus_assembly_v7.py
```

---

## 2. Defects to fix in the rebuild pass

### 2.0 P0 — layout defects found by slot analysis (applied)

Extracted from the original STLs — see [`SLOT_ANALYSIS.md`](SLOT_ANALYSIS.md) for
the method and the full tables.

- **The legs were on a 45° layout; the chassis is a 60° hexagon.** Solved bay
  centres give 0°, ±59.1°, ±120.9°, 180°; the chassis footprint is
  120.0 × 106.6 mm (= X·sin60°), not 120 × 120. Every leg was 15° off its arm.
  *Applied* to the builder with measured bay positions.
- **The tibia knee pivot was 2 mm off.** Real bore is `r≈3.5` at local
  `(0, 10, −7.92)`; the builder used −5.95. *Applied.*
- **`tibia_link.step` has no knee bore** (0 cylindrical faces vs femur 4,
  hip 41, cover 78) — the smoothing pass never cut it. *Open.*
- **`appearance.assign` was silently failing** (`pbr` needs `dielectric_ior`).
  *Applied.*

### 2.0b P0 — backend crash on `component.insert_design` (mitigated)

The rebuild quit inside `component.insert_design` on `mg90s_servo_frame.sc`.
The call succeeds in isolation and in every insertion order tested, so the crash
is **flaky, not deterministic**. Mitigation: the builder now checkpoints after the
chassis/cover and after every leg, and `TARSUS_RESUME=1` reopens the partial file
and skips finished legs, so a crash costs one leg rather than the run.

### 2.1 P1 — `body_cover` penetrates the chassis bay (1819.3 mm³)

Cover bbox Z 39.1 … 50.1 sits inside the chassis band (Z 28.1 … 50.1), so the
whole lower skirt of the canopy is buried in the chassis. The builder flips the
cover 180° about X so the dome sits open-side down, and the flip leaves it
~11 mm too low — suspiciously close to `DECK_TOP_DZ = 11.9`.

**Fix:** after the 180° X flip, translate the cover so its underside lands on the
deck top (Z ≥ 50.1), or perform the flip about the deck plane instead of the
origin. Re-run `inspect.interference` on chassis↔cover alone to confirm → 0 mm³.

### 2.2 P1 — Hip links intersect the chassis (151.3 / 206.6 mm³)

| pair | interference |
|---|---|
| chassis ↔ hip_rm, hip_lm | 206.6 mm³ each |
| chassis ↔ hip_rf, hip_rr, hip_lf, hip_lr | 151.3 mm³ each |

**Decide first:** is a hip boss pressed into the chassis (acceptable, document as
press-fit) or is the hip meant to sit proud of the bay wall (a real clash)?
Then re-derive the hip mount transforms from the measured chassis bay geometry,
or accept and annotate.

### 2.3 P2 — `servo_femur_rr` clips the chassis (11.9 mm³)

Small but real. Nudge the femur pitch axis ~1 mm, or re-seat the femur servo in
its coxa pocket. Recheck the other five legs — the 42-pair interference sweep
expired on budget before they were measured.

### 2.4 P2 — Feet at Z = −2.13 (below the ground datum)

All six feet are coplanar but 2.13 mm under Z = 0, so the robot sinks into the
floor in every render, and any ROS 2 / Gazebo frame assuming ground = Z 0 is
2.13 mm off.

**Fix (choose one):**
- define a `GROUND_Z` parameter and shift the whole assembly +2.13 mm in Z; or
- adjust the neutral tibia angle so the foot contact lands exactly on Z = 0.

The second keeps the chassis datum; the first keeps the leg lengths. Prefer the
second, since `L1/L2/L3` are stated in the README.

### 2.5 P3 — Generic imported body names

Bodies are named `Open CASCADE STEP translator 7.8 1`, `1 (2)`, `2 (3)`, …
Component names are fine. `body.rename` exists and **features that use the body
follow**, so this is cheap:

```json
{"command": "body.rename", "params": {"body": "Open CASCADE STEP translator 7.8 1", "name": "chassis_shell"}}
```

Do it for all 38 bodies, deriving the name from the parent component
(`servo_coxa_rf` → `servo_coxa_rf_body`, etc.).

### 2.6 P3 — 18 open-shell import warnings

Every `mg90s_servo_frame` import warns
`solid '…': imported as an open body (the shell is not closed)` yet all measure
`closed: true` afterwards — the STEP shell is not stitched at import. Run the
parts through `scripts/smooth_brep_parts.py` (or re-export as a solid) before
insertion so the import is clean and booleans are faster.

### 2.7 P3 — Hip-link COM asymmetry (~0.5 mm)

Pivots are exactly mirror-symmetric, but the hip-link COMs are not, e.g.
`hip_rf` offset (13.0, −12.5) vs `hip_lf` (−12.5, −13.0). A proper rotation
cannot fix an asymmetric part: the left legs are a **rotated** copy of a chiral
part, not a mirrored one. If the legs are meant to mirror, one side has the
servo on the opposite face. Decide whether the hip link should be a mirrored
instance.

### 2.8 P3 — Documentation drift

`mechanics/README.md` says the master has **19 joints**; it has **37**
(19 rigid + 18 revolute). The "19" is the rigid count. The joint table is also
missing the six `joint_mount_tibia_servo_<leg>` rows. README also still points
at the deprecated `build_solidcraft_assembly.py`.

### 2.9 Known risk — rebuild re-exposes the crash path

The one unclean-exit report on record
(`2026-10-29T15:23:07Z`, v0.25.1) is `component.insert_design` on this same
assembly. A from-scratch rebuild issues ~38 of those calls. Run the rebuild in
its own subprocess, save incrementally, and keep the working master untouched
(already guaranteed by `TARSUS_MASTER_OUT`).

---

## 3. Suggested rebuild order

1. Fix 2.1 (cover) and 2.2 (hips) first — geometry, so interference can be
   re-measured once.
2. Fix 2.3 (femur servo) and re-run the full interference sweep with a larger
   budget; target 0 hard clashes.
3. Fix 2.4 (ground datum) last among geometry, then re-render all six views.
4. Apply 2.5 (body renames) and 2.6 (shell cleanup) as post-processing.
5. Update README (2.8) and only then promote the rebuild over the master.

## 4. Why one pass

The old builder is now correct for the bug that mattered. Rebuilding today would
reproduce 2.1–2.9 unchanged, re-expose the crash path, and overwrite the
verified master — so the rebuild is worth doing once, with all of the above.