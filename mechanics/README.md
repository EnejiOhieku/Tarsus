# Tarsus Mechanics

Parametric 3D CAD design files, FreeCAD source assemblies, and manufacturing exports (STEP, STL) for the **Tarsus** 18-DOF hexapod robot chassis.

---

## 📂 Structure

```
mechanics/
├── freecad/                         ← FreeCAD 1.0+ source files (.FCStd)
│   ├── body/
│   │   ├── tarsus_chassis_body.FCStd ← Encloses 110x106.5mm PCB, battery bay, 6 servo bays
│   │   └── tarsus_top_cover.FCStd    ← Upper hood + OV2640 camera mount visor
│   ├── legs/
│   │   ├── coxa_link.FCStd           ← Coxa link (L1 = 30mm, MS90S horn to femur clevis)
│   │   ├── femur_link.FCStd          ← Femur link (L2 = 55mm, MS90S servo cradle)
│   │   └── tibia_link.FCStd          ← Tibia link (L3 = 80mm, ~8mm FS402 sensor foot pad)
│   ├── mounts/
│   │   ├── ms90s_servo.FCStd         ← Micro servo reference model (MG90S/MS90S)
│   │   └── lipo_battery.FCStd        ← 2S LiPo battery reference (95 x 34 x 16 mm)
│   └── tarsus_assembly.FCStd         ← Complete assembly with App::Part containers for URDF export
├── exports/
│   ├── step/                         ← STEP AP214 models for CAD & assembly
│   │   ├── chassis_body.step
│   │   ├── top_cover.step
│   │   ├── coxa_link.step
│   │   ├── femur_link.step
│   │   ├── tibia_link.step
│   │   ├── ms90s_servo.step
│   │   ├── lipo_battery.step
│   │   └── tarsus_full_assembly.step
│   └── stl/                          ← High-res STLs for 3D printing & ROS 2 meshes
│       ├── chassis_body.stl
│       ├── top_cover.stl
│       ├── coxa_link.stl
│       ├── femur_link.stl
│       └── tibia_link.stl
└── scripts/
    └── generate_tarsus_cad.py        ← Parametric FreeCAD Python CAD generation suite
```

---

## 🤖 Assemblies & Components

| Component | Status | Description |
|:---|:---|:---|
| **Chassis Body** | ✅ Completed | Lower hull enclosing `tarsus_main_board` (110×106.5mm PCB) with 4 standoffs, rear USB-C & power switch ports, lateral wire routing slots, and 6 coxa servo bays |
| **Top Cover & Visor** | ✅ Completed | Protective hood with integrated OV2640 camera mount (8.5mm round aperture + module pocket), ventilation louvers, and NeoPixel LED window |
| **LiPo Battery Bay** | ✅ Completed | Lower belly cavity ($98 \times 36 \times 18$ mm) for $95 \times 34 \times 16$ mm 2S LiPo with dual velcro retention slots and wire pass-through |
| **Coxa Link** | ✅ Completed | $L_1 = 30\text{ mm}$ bracket connecting vertical Yaw servo horn to horizontal Pitch clevis |
| **Femur Link** | ✅ Completed | $L_2 = 55\text{ mm}$ rigid beam housing the Tibia MS90S pitch servo |
| **Tibia Link** | ✅ Completed | $L_3 = 80\text{ mm}$ arced shank terminating in an 8.0mm flat circular pad with recessed seat and wire routing groove for the **FS402 force sensor** |
| **Master Assembly** | ✅ Completed | Organizes `base_link` and 6 leg assemblies (`RF`, `RM`, `RR`, `LF`, `LM`, `LR`) using FreeCAD `App::Part` containers ready for URDF export plugins |

---

## 🛠️ Regeneration & Automation

To regenerate all CAD source documents, STEP models, and STLs:

```bash
freecad.cmd mechanics/scripts/generate_tarsus_cad.py
```

---

## 🌐 URDF & Simulation Export

The master assembly `tarsus_assembly.FCStd` uses native `App::Part` containers for each link and joint frame. It directly maps to the ROS 2 description package at [`software/tarsus_ros/src/tarsus_description/`](../software/tarsus_ros/src/tarsus_description/).

To view the robot model in ROS 2 / RViz:

```bash
cd software/tarsus_ros
colcon build --symlink-install
source install/setup.bash
ros2 launch tarsus_description view_robot.launch.py
```
