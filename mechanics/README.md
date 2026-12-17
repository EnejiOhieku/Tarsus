# Tarsus Mechanics

Parametric 3D CAD design files, native **SolidCraft** source models, kinematic assemblies, and manufacturing exports (STEP, STL) for the **Tarsus** 18-DOF hexapod robot chassis.

---

## 📂 Structure

```
mechanics/
├── solidcraft/                      ← Primary CAD source files (.sc)
│   ├── chassis_body.sc              ← Encloses motherboard, battery bay, 6 coxa servo bays
│   ├── body_cover.sc                ← Upper protective canopy + visor
│   ├── hip_link.sc                  ← Coxa link (L1 = 30mm, MS90S horn to femur clevis)
│   ├── femur_link.sc                ← Femur link (L2 = 55mm, MS90S servo cradle)
│   ├── tibia_link.sc                ← Tibia link (L3 = 80mm, ground shank)
│   └── tarsus_master_assembly.sc    ← Complete 18-DOF kinematic assembly, 37 joints (19 rigid + 18 revolute)
├── exports/
│   ├── step/                        ← Production STEP AP214 B-Rep solids
│   │   ├── chassis_body.step
│   │   ├── body_cover.step
│   │   ├── hip_link.step
│   │   ├── femur_link.step
│   │   └── tibia_link.step
│   ├── stl/                         ← Canonical high-res STLs for 3D printing & ROS 2
│   │   ├── chassis_body.stl
│   │   ├── body_cover.stl
│   │   ├── hip_link.stl
│   │   ├── femur_link.stl
│   │   └── tibia_link.stl
│   └── renders/                     ← Shaded renders of tarsus_hex60_v2.sc in 10 configurations
├── scripts/
│   ├── convert_stls_to_step.py      ← OpenCASCADE B-Rep mesh-to-solid STEP converter
│   ├── build_tarsus_assembly_v7.py  ← Current SolidCraft MCP assembly builder
│   ├── render_configs.py            ← Poses tarsus_hex60_v2.sc and writes exports/renders/
│   ├── stl_features.py              ← Pure-numpy STL analysis (bbox, normals, volume)
│   ├── stl_circles.py               ← RANSAC hole/boss extraction from STL
│   ├── part_features.py             ← FreeCAD B-Rep census (planes, cylinders, holes)
│   ├── find_slots.py                ← Ray-cast concavity + adjacency → recesses
│   ├── solve_slot_frames.py         ← Solves each pocket's oriented box (servo frames)
│   ├── verify_hex60.py              ← Leg yaw / servo-in-bay / foot check
│   ├── fix_coxa_servos.py           ← One-shot repair: coxa servos into their chassis bays
│   ├── verify_coxa_fix.py           ← Per-occurrence placement + render check
│   └── build_solidcraft_assembly.py ← Deprecated first-generation builder
└── freecad/                         ← Legacy FreeCAD 1.0+ reference models
```

---

## 🖼️ Renders

The latest assembly, [`tarsus_hex60_v2.sc`](solidcraft/tarsus_hex60_v2.sc), posed through its own joints. Colours are for the renders only and mark part types: orange for cover and femurs, light grey for hips and tibias, blue for MG90S servos, black for foot caps. The poses are illustrative and have not been fully checked for part collisions.

<table>
  <tr>
    <td align="center"><img src="exports/renders/tarsus_home_iso.png" alt="Home stance" width="100%" /><br/>Home stance</td>
    <td align="center"><img src="exports/renders/tarsus_home_side.png" alt="Home, side" width="100%" /><br/>Home, side</td>
  </tr>
  <tr>
    <td align="center"><img src="exports/renders/tarsus_home_top.png" alt="Home, top" width="100%" /><br/>Home, top</td>
    <td align="center"><img src="exports/renders/tarsus_tall.png" alt="Tall stance" width="100%" /><br/>Tall stance</td>
  </tr>
  <tr>
    <td align="center"><img src="exports/renders/tarsus_crouch.png" alt="Crouch" width="100%" /><br/>Crouch</td>
    <td align="center"><img src="exports/renders/tarsus_stowed.png" alt="Stowed" width="100%" /><br/>Stowed</td>
  </tr>
  <tr>
    <td align="center"><img src="exports/renders/tarsus_tripod_gait.png" alt="Tripod gait, mid-step" width="100%" /><br/>Tripod gait, mid-step</td>
    <td align="center"><img src="exports/renders/tarsus_reach.png" alt="Front legs raised" width="100%" /><br/>Front legs raised</td>
  </tr>
  <tr>
    <td align="center"><img src="exports/renders/tarsus_cover_off.png" alt="Cover removed" width="100%" /><br/>Cover removed</td>
    <td align="center"><img src="exports/renders/tarsus_leg_closeup.png" alt="Leg close-up" width="100%" /><br/>Leg close-up</td>
  </tr>
</table>

Regenerate them all (or name the shots you want):
```bash
python3 mechanics/scripts/render_configs.py
```

---

## 🤖 Assemblies & Kinematics (SolidCraft)

The primary master assembly is located at [`mechanics/solidcraft/tarsus_master_assembly.sc`](solidcraft/tarsus_master_assembly.sc).

### Kinematic Joint Hierarchy

| Joint Name | Parent Component | Child Component | Joint Type | Axis | Angular Limits | Description |
|:---|:---|:---|:---|:---|:---|:---|
| `joint_cover_canopy` | `chassis_body` | `body_cover` | `rigid` | — | Fixed | Top canopy hood flush fastening |
| `joint_mount_coxa_servo_<leg>` | `chassis_body` | `servo_coxa_<leg>` (x6) | `rigid` | — | Fixed | 6x MG90S coxa yaw servos inside chassis pods |
| `joint_mount_femur_servo_<leg>` | `hip_<leg>` | `servo_femur_<leg>` (x6) | `rigid` | — | Fixed | 6x MG90S femur pitch servos inside coxa link pockets |
| `joint_mount_tibia_servo_<leg>` | `femur_<leg>` | `servo_tibia_<leg>` (x6) | `rigid` | — | Fixed | 6x MG90S tibia knee servos in the femur distal cheek |
| `joint_coxa_rf` | `chassis_body` | `hip_rf` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Right Front Coxa horizontal sweep |
| `joint_femur_rf` | `hip_rf` | `femur_rf` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Right Front Thigh elevation |
| `joint_tibia_rf` | `femur_rf` | `tibia_rf` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Right Front Knee flexion |
| `joint_coxa_rm` | `chassis_body` | `hip_rm` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Right Middle Coxa horizontal sweep |
| `joint_femur_rm` | `hip_rm` | `femur_rm` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Right Middle Thigh elevation |
| `joint_tibia_rm` | `femur_rm` | `tibia_rm` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Right Middle Knee flexion |
| `joint_coxa_rr` | `chassis_body` | `hip_rr` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Right Rear Coxa horizontal sweep |
| `joint_femur_rr` | `hip_rr` | `femur_rr` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Right Rear Thigh elevation |
| `joint_tibia_rr` | `femur_rr` | `tibia_rr` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Right Rear Knee flexion |
| `joint_coxa_lf` | `chassis_body` | `hip_lf` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Left Front Coxa horizontal sweep |
| `joint_femur_lf` | `hip_lf` | `femur_lf` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Left Front Thigh elevation |
| `joint_tibia_lf` | `femur_lf` | `tibia_lf` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Left Front Knee flexion |
| `joint_coxa_lm` | `chassis_body` | `hip_lm` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Left Middle Coxa horizontal sweep |
| `joint_femur_lm` | `hip_lm` | `femur_lm` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Left Middle Thigh elevation |
| `joint_tibia_lm` | `femur_lm` | `tibia_lm` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Left Middle Knee flexion |
| `joint_coxa_lr` | `chassis_body` | `hip_lr` | `revolute` | $[0, 0, 1]$ (Yaw) | $[-45^\circ, +45^\circ]$ | Left Rear Coxa horizontal sweep |
| `joint_femur_lr` | `hip_lr` | `femur_lr` | `revolute` | Pitch | $[-60^\circ, +60^\circ]$ | Left Rear Thigh elevation |
| `joint_tibia_lr` | `femur_lr` | `tibia_lr` | `revolute` | Pitch | $[-90^\circ, +30^\circ]$ | Left Rear Knee flexion |

---

## 🛠️ Automation & Regeneration

### 1. Ingest STLs & Reconstruct B-Rep STEP Solids
```bash
freecad.cmd -c "exec(open('mechanics/scripts/convert_stls_to_step.py').read())"
```

### 2. Build SolidCraft Master Assembly & Render
```bash
python3 mechanics/scripts/build_tarsus_assembly_v7.py
```

The output path and render prefix are overridable, so a trial rebuild cannot
clobber the working master:
```bash
TARSUS_MASTER_OUT=mechanics/solidcraft/tarsus_rebuild.sc \
TARSUS_RENDER_PREFIX=rebuild \
python3 mechanics/scripts/build_tarsus_assembly_v7.py
```

> See [`CONSOLIDATED_REBUILD_PLAN.md`](CONSOLIDATED_REBUILD_PLAN.md) for the
> outstanding assembly defects (cover/chassis overlap, hip interferences,
> ground datum, body naming) before running a full rebuild.

### 3. Open in SolidCraft GUI
```bash
solidcraft mechanics/solidcraft/tarsus_master_assembly.sc
```

### 4. Interactive Simulation & Evaluation via CLI
```bash
# Evaluate assembly joints and constraints
solidcraft-cli eval mechanics/solidcraft/tarsus_master_assembly.sc

# Take a headless snapshot render
solidcraft-cli snapshot mechanics/solidcraft/tarsus_master_assembly.sc --out render.png --view iso
```

---

## 🌐 URDF & Simulation Export

The SolidCraft master assembly maintains identical kinematic frames, joint limits, and link lengths ($L_1 = 30\text{ mm}, L_2 = 55\text{ mm}, L_3 = 80\text{ mm}$) to the ROS 2 description package at [`software/tarsus_ros/src/tarsus_description/`](../software/tarsus_ros/src/tarsus_description/).

To view the robot model in ROS 2 / RViz:

```bash
cd software/tarsus_ros
colcon build --symlink-install
source install/setup.bash
ros2 launch tarsus_description view_robot.launch.py
```
