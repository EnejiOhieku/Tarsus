# Tarsus Mechanics

FreeCAD parametric design files and manufacturing exports for the **Tarsus** hexapod robot chassis.

## Structure

```
mechanics/
├── freecad/       ← FreeCAD source files (.FCStd)
│   ├── body/      ← Main chassis body and top plate
│   ├── legs/      ← Coxa, femur, tibia link assemblies
│   └── mounts/    ← PCB mount, servo brackets, camera/ToF mounts
└── exports/       ← Manufacturing exports (STEP, STL, DXF)
    ├── step/      ← STEP files for reference / assembly
    └── stl/       ← STL files for 3D printing
```

## Planned Assemblies

| Assembly | Status |
|:---|:---|
| Main body / top plate | 🔲 Planned |
| Coxa link (×6) | 🔲 Planned |
| Femur link (×6) | 🔲 Planned |
| Tibia link (×6) | 🔲 Planned |
| PCB mounting plate | 🔲 Planned |
| Camera / ToF visor mount | 🔲 Planned |
| Servo bracket (coxa) | 🔲 Planned |

## FreeCAD Version

FreeCAD 1.0+ recommended. All source files use the Part Design workbench with fully constrained sketches.

## Export Workflow

After modifying a `.FCStd` file:
1. Export STEP: `File → Export → STEP AP214` → `exports/step/`
2. Export STL (for 3D-printable parts): `File → Export → STL Mesh` → `exports/stl/`
