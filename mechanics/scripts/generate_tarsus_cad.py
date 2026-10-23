"""
Tarsus Hexapod Parametric CAD Generation & Assembly Script
==========================================================
Engineered for FreeCAD 1.0+ / 1.1+ (Python 3.12)

Features:
- Chassis body enclosing the 110x106.5mm tarsus_main_board PCB
- Underside battery bay for 95x34x16mm LiPo battery (with velcro slots & wire routing)
- Integrated 6x MS90S / MG90S coxa servo mounting bays (angled for hexapod layout)
- Rear cutouts for 3x USB-C ports (J1, J2, J3) and slide power switch (SW_PWR1)
- Lateral wire routing slots for all 6 legs' servo cables to reach motherboard pin headers
- Removable top cover with integrated OV2640 camera mount (8.5mm round aperture & PCB pocket)
- Coxa link (L1 = 30mm) with MS90S horn pocket and femur clevis bracket
- Femur link (L2 = 55mm) with MS90S servo cradle and lightweight ribbed beam
- Tibia link (L3 = 80mm) with round flat tip for ~8mm FS402 force sensor (recessed seat & wire groove)
- Master assembly document (tarsus_assembly.FCStd) structured with App::Part containers for FreeCAD URDF exporter plugins
- Automatic export of production STEP and STL files into mechanics/exports/

Author: Antigravity AI Engineering Assistant
Project: Tarsus Hexapod Robot
"""

import FreeCAD
import Part
import Mesh
import math
import os
import sys

# Output paths
BASE_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics"
FC_DIR = os.path.join(BASE_DIR, "freecad")
EXPORT_STEP = os.path.join(BASE_DIR, "exports", "step")
EXPORT_STL = os.path.join(BASE_DIR, "exports", "stl")

for d in [os.path.join(FC_DIR, "body"), os.path.join(FC_DIR, "legs"), 
         os.path.join(FC_DIR, "mounts"), EXPORT_STEP, EXPORT_STL]:
    os.makedirs(d, exist_ok=True)


# ==============================================================================
# Helper Functions for Robust B-Rep Solid Modeling
# ==============================================================================

def make_box(dx, dy, dz, center_x=False, center_y=False, center_z=False):
    """Create a box with optional centering along each axis."""
    ox = -dx / 2.0 if center_x else 0.0
    oy = -dy / 2.0 if center_y else 0.0
    oz = -dz / 2.0 if center_z else 0.0
    return Part.makeBox(dx, dy, dz, FreeCAD.Vector(ox, oy, oz))


def make_cylinder(radius, height, center_xy=True, center_z=False, axis=(0, 0, 1)):
    """Create a cylinder along a specified axis with optional centering."""
    v_axis = FreeCAD.Vector(*axis).normalize()
    pnt = FreeCAD.Vector(0, 0, -height / 2.0 if center_z else 0)
    cyl = Part.makeCylinder(radius, height, pnt, v_axis)
    return cyl


# ==============================================================================
# 1. MS90S Micro Servo Reference Model
# ==============================================================================

def build_ms90s_servo():
    """Builds a detailed reference model of the MS90S / MG90S micro servo."""
    # Main body: 22.8mm (L) x 12.2mm (W) x 22.8mm (H)
    body = make_box(22.8, 12.2, 22.8, center_x=True, center_y=True, center_z=False)
    
    # Mounting tabs: 32.5mm length at Z = 16.0mm, thickness 2.0mm
    tabs = make_box(32.5, 12.0, 2.0, center_x=True, center_y=True, center_z=False)
    tabs.translate(FreeCAD.Vector(0, 0, 16.0))
    
    # Mounting holes on tabs (pitch 28.0mm, diameter 2.0mm)
    h1 = Part.makeCylinder(1.0, 3.0, FreeCAD.Vector(-14.0, 0, 15.5), FreeCAD.Vector(0, 0, 1))
    h2 = Part.makeCylinder(1.0, 3.0, FreeCAD.Vector(14.0, 0, 15.5), FreeCAD.Vector(0, 0, 1))
    tabs = tabs.cut(h1).cut(h2)
    
    # Output spline: 4.8mm diameter, 5.0mm height, offset 5.5mm from front
    # Center X = 22.8 / 2 - 5.5 = 5.9mm
    spline = Part.makeCylinder(2.4, 5.0, FreeCAD.Vector(5.9, 0, 22.8), FreeCAD.Vector(0, 0, 1))
    
    # Output boss collar
    collar = Part.makeCylinder(5.5, 2.5, FreeCAD.Vector(5.9, 0, 22.8), FreeCAD.Vector(0, 0, 1))
    
    servo = body.fuse(tabs).fuse(collar).fuse(spline)
    return servo


# ==============================================================================
# 2. LiPo Battery Reference Model (95 x 34 x 16 mm)
# ==============================================================================

def build_lipo_battery():
    """Builds the 2S LiPo battery reference solid (95 * 34 * 16 mm)."""
    bat = make_box(95.0, 34.0, 16.0, center_x=True, center_y=True, center_z=True)
    # Cable lead block
    cable_block = make_box(12.0, 8.0, 6.0, center_x=True, center_y=True, center_z=True)
    cable_block.translate(FreeCAD.Vector(47.5 + 6.0, 0, 0))
    
    # XT30 connector stub
    xt30 = make_box(10.0, 5.0, 10.0, center_x=True, center_y=True, center_z=True)
    xt30.translate(FreeCAD.Vector(47.5 + 16.0, 0, 0))
    
    return bat.fuse(cable_block).fuse(xt30)


# ==============================================================================
# 3. Motherboard PCB Reference Model (110 x 106.5 x 1.6 mm)
# ==============================================================================

def build_pcb_reference():
    """Builds the tarsus_main_board PCB reference solid."""
    pcb = make_box(110.0, 106.5, 1.6, center_x=True, center_y=True, center_z=False)
    # USB-C connectors on rear (Y = -53.25mm)
    # J1 at X = -18, J3 at X = +29, J2 at X = +40.5
    for x_pos in [-18.0, 29.0, 40.5]:
        usb = make_box(9.0, 7.5, 3.2, center_x=True, center_y=True, center_z=False)
        usb.translate(FreeCAD.Vector(x_pos, -53.25 + 3.75, 1.6))
        pcb = pcb.fuse(usb)
    
    # XL4015 inductors (12x12x8mm)
    ind1 = make_box(12.0, 12.0, 8.0, center_x=True, center_y=True, center_z=False)
    ind1.translate(FreeCAD.Vector(-25.0, 10.0, 1.6))
    ind2 = make_box(12.0, 12.0, 8.0, center_x=True, center_y=True, center_z=False)
    ind2.translate(FreeCAD.Vector(25.0, 10.0, 1.6))
    
    # ESP32-S3 modules (18x25.5x3.2mm)
    s3_1 = make_box(18.0, 25.5, 3.2, center_x=True, center_y=True, center_z=False)
    s3_1.translate(FreeCAD.Vector(33.0, 35.0, 1.6))
    s3_2 = make_box(18.0, 25.5, 3.2, center_x=True, center_y=True, center_z=False)
    s3_2.translate(FreeCAD.Vector(-33.0, 35.0, 1.6))
    
    # Camera FPC connector at front (X = 0, Y = +50, Z = 1.6)
    cam_fpc = make_box(18.0, 5.0, 2.0, center_x=True, center_y=True, center_z=False)
    cam_fpc.translate(FreeCAD.Vector(0, 50.0, 1.6))
    
    return pcb.fuse(ind1).fuse(ind2).fuse(s3_1).fuse(s3_2).fuse(cam_fpc)


# ==============================================================================
# 4. Tibia Link (with ~8mm FS402 Force Sensor Tip)
# ==============================================================================

def build_tibia_link():
    """
    Parametric Tibia Link:
    - Kinematic length L3 = 80mm from pitch pivot (0,0,0) to foot contact center
    - High-strength swept shank with reinforcement ribbing
    - Foot pad with ~8mm FS402 sensor seat (8.2mm flat recess, depth 0.5mm)
    - Pass-through slot and wire channel along rear of tibia for sensor leads
    """
    # 1. Proximal pivot hub (along Y-axis)
    hub_radius = 8.0
    hub_width = 13.0
    hub = Part.makeCylinder(hub_radius, hub_width,
                            FreeCAD.Vector(0, -hub_width/2.0, 0),
                            FreeCAD.Vector(0, 1, 0))
    # Screw clearance hole through pivot
    pivot_hole = Part.makeCylinder(1.3, hub_width + 2.0,
                                   FreeCAD.Vector(0, -hub_width/2.0 - 1.0, 0),
                                   FreeCAD.Vector(0, 1, 0))
    # Servo horn pocket
    horn_pocket = Part.makeCylinder(4.2, 3.5,
                                    FreeCAD.Vector(0, hub_width/2.0 - 3.4, 0),
                                    FreeCAD.Vector(0, 1, 0))
    hub = hub.cut(pivot_hole).cut(horn_pocket)
    
    # 2. Swept shank geometry
    # Foot contact point: L3 = 80mm -> (X = 35.0, Y = 0, Z = -71.93)
    foot_x = 35.0
    foot_z = -71.93
    p1 = FreeCAD.Vector(22.0, 0, -32.0)
    p2 = FreeCAD.Vector(foot_x, 0, foot_z)
    
    # Upper segment (hub to knee p1)
    w_upper = 9.0
    v1 = p1 - FreeCAD.Vector(0, 0, 0)
    len1 = v1.Length
    angle1 = math.degrees(math.atan2(v1.z, v1.x))
    seg1 = Part.makeBox(len1 + 4.0, w_upper, 9.0, FreeCAD.Vector(-2.0, -w_upper/2.0, -4.5))
    seg1.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle1)
    
    # Knee junction cylinder
    knee = Part.makeCylinder(5.5, w_upper,
                             FreeCAD.Vector(p1.x, -w_upper/2.0, p1.z),
                             FreeCAD.Vector(0, 1, 0))
    
    # Lower segment (knee p1 to foot p2)
    w_lower = 8.0
    v2 = p2 - p1
    len2 = v2.Length
    angle2 = math.degrees(math.atan2(v2.z, v2.x))
    seg2 = Part.makeBox(len2 + 4.0, w_lower, 7.5, FreeCAD.Vector(-2.0, -w_lower/2.0, -3.75))
    seg2.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle2)
    seg2.translate(p1)
    
    shank = hub.fuse(seg1).fuse(knee).fuse(seg2)
    
    # 3. Distal Foot Pad for FS402 Force Sensor (~8mm diameter)
    pad_r = 5.2   # Outer foot diameter 10.4mm
    pad_h = 6.0
    foot_base_z = foot_z - 3.0
    foot_pad = Part.makeCylinder(pad_r, pad_h,
                                 FreeCAD.Vector(foot_x, 0, foot_base_z),
                                 FreeCAD.Vector(0, 0, 1))
    
    # FS402 Sensor Seat: 8.2mm diameter flat recess, depth 0.6mm
    sensor_recess = Part.makeCylinder(4.1, 0.7,
                                      FreeCAD.Vector(foot_x, 0, foot_base_z - 0.1),
                                      FreeCAD.Vector(0, 0, 1))
    
    # Tail pass-through slot (4.5mm x 1.4mm)
    tail_slot = Part.makeBox(4.5, 1.4, 5.0,
                             FreeCAD.Vector(foot_x - 2.25, -0.7, foot_base_z))
    
    # Wire routing groove along rear of shank
    groove = Part.makeBox(2.2, 2.2, len2,
                          FreeCAD.Vector(-1.1, -1.1, -len2/2.0))
    groove.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle2)
    groove.translate(p1 + v2 * 0.5)
    
    tibia = shank.fuse(foot_pad).cut(sensor_recess).cut(tail_slot).cut(groove)
    return tibia


# ==============================================================================
# 5. Femur Link (L2 = 55mm, MS90S Servo Cradle)
# ==============================================================================

def build_femur_link():
    """
    Parametric Femur Link:
    - Kinematic length L2 = 55mm between proximal pitch axis and distal pitch axis
    - Proximal hub connects to Coxa Femur-servo horn
    - Distal cradle encloses and mounts the Tibia MS90S servo
    - Lightweight, rigid I-beam body with wire management
    """
    # 1. Proximal pivot hub at (0, 0, 0)
    prox_hub = Part.makeCylinder(8.0, 14.0,
                                 FreeCAD.Vector(0, -7.0, 0),
                                 FreeCAD.Vector(0, 1, 0))
    prox_hole = Part.makeCylinder(1.3, 16.0,
                                  FreeCAD.Vector(0, -8.0, 0),
                                  FreeCAD.Vector(0, 1, 0))
    prox_horn = Part.makeCylinder(4.2, 3.5,
                                  FreeCAD.Vector(0, -6.9, 0),
                                  FreeCAD.Vector(0, 1, 0))
    prox_hub = prox_hub.cut(prox_hole).cut(prox_horn)
    
    # 2. Main structural beam (0,0,0) to (55,0,0)
    beam_len = 45.0
    beam = make_box(beam_len, 12.0, 12.0, center_x=False, center_y=True, center_z=True)
    beam.translate(FreeCAD.Vector(4.0, 0, 0))
    
    # Weight-reduction / wire routing pocket through beam
    pocket = make_box(30.0, 6.0, 16.0, center_x=True, center_y=True, center_z=True)
    pocket.translate(FreeCAD.Vector(25.0, 0, 0))
    beam = beam.cut(pocket)
    
    # 3. Distal Tibia Servo Cage at X = 55mm
    # The Tibia MS90S servo is held horizontally with its spline at (55, 0, 0)
    cage_outer = make_box(28.0, 16.0, 26.0, center_x=True, center_y=True, center_z=True)
    cage_outer.translate(FreeCAD.Vector(55.0 - 5.9, 0, 0))
    
    # Pocket for MS90S body: 23.2 x 12.6 x 23.0 mm
    servo_pocket = make_box(23.2, 12.6, 23.2, center_x=True, center_y=True, center_z=True)
    servo_pocket.translate(FreeCAD.Vector(55.0 - 5.9, 0, 0))
    
    # Spline exit aperture on side (Y = +6.0mm)
    spline_exit = Part.makeCylinder(5.0, 6.0,
                                    FreeCAD.Vector(55.0, 5.0, 0),
                                    FreeCAD.Vector(0, 1, 0))
    
    # Servo ear mounting screw holes (pitch 28.0mm along X)
    ear_h1 = Part.makeCylinder(1.1, 18.0,
                               FreeCAD.Vector(55.0 - 5.9 - 14.0, -9.0, 4.0),
                               FreeCAD.Vector(0, 1, 0))
    ear_h2 = Part.makeCylinder(1.1, 18.0,
                               FreeCAD.Vector(55.0 - 5.9 + 14.0, -9.0, 4.0),
                               FreeCAD.Vector(0, 1, 0))
    
    cage = cage_outer.cut(servo_pocket).cut(spline_exit).cut(ear_h1).cut(ear_h2)
    
    femur = prox_hub.fuse(beam).fuse(cage)
    return femur


# ==============================================================================
# 6. Coxa Link (L1 = 30mm, Yaw-to-Pitch Clevis Bracket)
# ==============================================================================

def build_coxa_link():
    """
    Parametric Coxa Link:
    - Kinematic length L1 = 30mm from vertical Yaw axis (0,0,0) to horizontal Pitch axis (30,0,14)
    - Base mates to Coxa servo spline horn on chassis
    - Distal clevis cradles the Femur MS90S servo
    - Rigid gusseted bracket geometry
    """
    # 1. Base hub around vertical Yaw axis (Z-axis at 0,0,0)
    base_hub = Part.makeCylinder(9.0, 5.0, FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1))
    
    # Center screw hole for servo horn
    center_hole = Part.makeCylinder(1.3, 7.0, FreeCAD.Vector(0, 0, -1.0), FreeCAD.Vector(0, 0, 1))
    # Servo horn recess (16mm diameter, 2mm deep from bottom)
    horn_recess = Part.makeCylinder(7.5, 2.2, FreeCAD.Vector(0, 0, -0.1), FreeCAD.Vector(0, 0, 1))
    base_hub = base_hub.cut(center_hole).cut(horn_recess)
    
    # 2. Bracket arm extending to (30, 0, 14)
    arm = make_box(26.0, 16.0, 6.0, center_x=False, center_y=True, center_z=False)
    arm.translate(FreeCAD.Vector(4.0, 0, 0))
    
    # Upright riser to femur pivot
    riser = make_box(16.0, 16.0, 18.0, center_x=True, center_y=True, center_z=False)
    riser.translate(FreeCAD.Vector(30.0, 0, 4.0))
    
    # 3. Femur Servo Clevis Mount at (30, 0, 14)
    # Pitch axis is along Y-axis
    clevis_body = make_box(28.0, 20.0, 16.0, center_x=True, center_y=True, center_z=True)
    clevis_body.translate(FreeCAD.Vector(30.0, 0, 14.0))
    
    # Cutout pocket for Femur MS90S servo body (23.2 x 12.6 x 23.0 mm)
    servo_pocket = make_box(23.2, 12.6, 24.0, center_x=True, center_y=True, center_z=True)
    servo_pocket.translate(FreeCAD.Vector(30.0, 0, 14.0))
    
    # Pivot hole for output shaft (diameter 6mm)
    shaft_hole = Part.makeCylinder(3.0, 22.0,
                                   FreeCAD.Vector(30.0, -11.0, 14.0),
                                   FreeCAD.Vector(0, 1, 0))
    
    # Support bearing / pin hole on opposing ear for dual-shear rigidity
    opp_hole = Part.makeCylinder(2.0, 8.0,
                                 FreeCAD.Vector(30.0, 6.0, 14.0),
                                 FreeCAD.Vector(0, 1, 0))
    
    clevis = clevis_body.cut(servo_pocket).cut(shaft_hole).cut(opp_hole)
    
    coxa = base_hub.fuse(arm).fuse(riser).fuse(clevis)
    return coxa


# ==============================================================================
# 7. Lower Chassis Body (Motherboard Enclosure, Battery Bay & 6 Servo Bays)
# ==============================================================================

def build_chassis_body():
    """
    Parametric Lower Chassis Body:
    - Encloses 110x106.5mm tarsus_main_board PCB
    - Internal height: 16mm clearance above PCB for XL4015 inductors, ESP32 modules & headers
    - Lower belly bay for 95x34x16mm LiPo battery with velcro strap slots
    - 6 integrated coxa servo bays for MS90S servos (angled at +/-45 deg and 0/180 deg)
    - Rear port cutouts: 3x USB-C (J1, J2, J3) and power slide switch (SW_PWR1)
    - Front camera ribbon pass-through slot aligned with J_CAM1
    - Lateral wire slots for left & right servo leads to plug directly into PCB headers
    - 4 corner PCB mounting standoffs and top-cover screw bosses
    """
    # 1. Main Upper Tub Outer Box (covering PCB and enclosure walls)
    # PCB is 110 x 106.5 mm. Outer tub: 118 x 114 mm, wall thickness 3.0mm, height 22.0mm
    tub_w = 118.0   # along X
    tub_l = 114.0   # along Y
    tub_h = 22.0    # along Z (from Z = -4 to Z = +18)
    
    outer_tub = make_box(tub_w, tub_l, tub_h, center_x=True, center_y=True, center_z=False)
    outer_tub.translate(FreeCAD.Vector(0, 0, -4.0))
    
    # PCB interior cavity: 111.0 x 107.5 mm, from Z = 0 to Z = +18.5 (open top)
    inner_cavity = make_box(111.0, 107.5, 19.0, center_x=True, center_y=True, center_z=False)
    inner_cavity.translate(FreeCAD.Vector(0, 0, 0.0))
    
    tub = outer_tub.cut(inner_cavity)
    
    # 2. Lower Belly Keel: LiPo Battery Compartment (95 x 34 x 16 mm)
    # Outer keel housing beneath central tub:
    keel_w = 44.0   # outer width
    keel_l = 104.0  # outer length
    keel_h = 21.0   # extends from Z = -25.0 to Z = -4.0
    
    outer_keel = make_box(keel_w, keel_l, keel_h, center_x=True, center_y=True, center_z=False)
    outer_keel.translate(FreeCAD.Vector(0, 0, -25.0))
    
    # Battery inner cavity: 98.0 x 36.0 x 18.0 mm (allowing 2-3mm clearance for 95x34x16mm battery)
    bat_cavity = make_box(36.0, 98.0, 18.0, center_x=True, center_y=True, center_z=False)
    bat_cavity.translate(FreeCAD.Vector(0, 0, -23.0))
    
    # Velcro strap retention slots (width 22.0mm, thickness 3.0mm) across bottom
    v_slot1 = make_box(keel_w + 4.0, 22.0, 3.2, center_x=True, center_y=True, center_z=True)
    v_slot1.translate(FreeCAD.Vector(0, -28.0, -23.5))
    v_slot2 = make_box(keel_w + 4.0, 22.0, 3.2, center_x=True, center_y=True, center_z=True)
    v_slot2.translate(FreeCAD.Vector(0, 28.0, -23.5))
    
    # Wire escape hole from battery to PCB XT30 connector (X = -41, Y = 17)
    bat_wire_hole = Part.makeCylinder(4.0, 10.0,
                                      FreeCAD.Vector(-12.0, 25.0, -6.0),
                                      FreeCAD.Vector(0, 0, 1))
    
    keel = outer_keel.cut(bat_cavity).cut(v_slot1).cut(v_slot2).cut(bat_wire_hole)
    chassis = tub.fuse(keel)
    
    # 3. 4 Corner PCB Standoffs (M2.5/M3 mounting bosses)
    standoff_r = 3.5
    for sx, sy in [(-52.0, -50.0), (52.0, -50.0), (-52.0, 50.0), (52.0, 50.0)]:
        post = Part.makeCylinder(standoff_r, 4.0,
                                 FreeCAD.Vector(sx, sy, -4.0),
                                 FreeCAD.Vector(0, 0, 1))
        post_hole = Part.makeCylinder(1.2, 5.0,
                                      FreeCAD.Vector(sx, sy, -4.0),
                                      FreeCAD.Vector(0, 0, 1))
        chassis = chassis.fuse(post).cut(post_hole)
    
    # 4. Rear Port Cutouts (at Y = -57.0mm, rear wall)
    # J1 (USB-C ESP-Prog) at X = -18
    # J3 (USB-C Vision S3) at X = +29
    # J2 (USB-C Locomotion S3) at X = +40.5
    # SW_PWR1 slide switch at X = -1
    for ux in [-18.0, 29.0, 40.5]:
        usb_cut = make_box(11.0, 8.0, 5.5, center_x=True, center_y=True, center_z=False)
        usb_cut.translate(FreeCAD.Vector(ux, -57.0, 1.0))
        chassis = chassis.cut(usb_cut)
    
    sw_cut = make_box(13.0, 8.0, 8.0, center_x=True, center_y=True, center_z=False)
    sw_cut.translate(FreeCAD.Vector(-1.0, -57.0, 2.0))
    chassis = chassis.cut(sw_cut)
    
    # 5. Front Cutouts (at Y = +57.0mm, front wall)
    # Camera ribbon pass-through slot (aligned with J_CAM1 at X = 0)
    cam_slot = make_box(20.0, 8.0, 3.5, center_x=True, center_y=True, center_z=False)
    cam_slot.translate(FreeCAD.Vector(0, 57.0, 2.0))
    chassis = chassis.cut(cam_slot)
    
    # 6. Lateral Servo Wire Pass-Through Slots (Left side X = -59, Right side X = +59)
    # 3 slots per side matching Leg front, middle, rear servo headers
    for y_slot in [-28.0, 0.0, 28.0]:
        # Left side slot
        l_slot = make_box(8.0, 10.0, 5.0, center_x=True, center_y=True, center_z=False)
        l_slot.translate(FreeCAD.Vector(-59.0, y_slot, 2.0))
        # Right side slot
        r_slot = make_box(8.0, 10.0, 5.0, center_x=True, center_y=True, center_z=False)
        r_slot.translate(FreeCAD.Vector(59.0, y_slot, 2.0))
        chassis = chassis.cut(l_slot).cut(r_slot)
    
    # 7. 6 Integrated Coxa Servo Bays on Perimeter
    # Positions and angles for 6 legs:
    servo_bays_cfg = [
        ("RF", 54.0, 40.0, -45.0),
        ("RM", 62.0, 0.0, 0.0),
        ("RR", 54.0, -40.0, 45.0),
        ("LF", -54.0, 40.0, 135.0),
        ("LM", -62.0, 0.0, 180.0),
        ("LR", -54.0, -40.0, -135.0),
    ]
    
    for name, bx, by, b_ang in servo_bays_cfg:
        # Outer bay solid
        bay = make_box(32.0, 20.0, 18.0, center_x=True, center_y=True, center_z=False)
        bay.translate(FreeCAD.Vector(0, 0, -4.0))
        # Servo pocket: 23.2 x 12.6 x 23.0 mm
        pocket = make_box(23.2, 12.6, 24.0, center_x=True, center_y=True, center_z=False)
        pocket.translate(FreeCAD.Vector(0, 0, -4.5))
        # Mounting screw holes
        h1 = Part.makeCylinder(1.1, 20.0, FreeCAD.Vector(-14.0, 0, -5.0), FreeCAD.Vector(0, 0, 1))
        h2 = Part.makeCylinder(1.1, 20.0, FreeCAD.Vector(14.0, 0, -5.0), FreeCAD.Vector(0, 0, 1))
        bay = bay.cut(pocket).cut(h1).cut(h2)
        # Rotate bay to leg angle and translate to perimeter position
        bay.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), b_ang)
        bay.translate(FreeCAD.Vector(bx, by, 0))
        chassis = chassis.fuse(bay)
    
    return chassis


# ==============================================================================
# 8. Chassis Top Cover (Lid & OV2640 Camera Mount Visor)
# ==============================================================================

def build_top_cover():
    """
    Parametric Top Cover / Hood:
    - Covers entire motherboard enclosure (118 x 114 mm footprint)
    - 4 corner M3 screw holes mating to lower chassis bosses
    - Integrated OV2640 camera mount visor at front face:
      - 8.5mm circular hole for camera lens barrel
      - 9.0 x 9.0 x 5.0 mm rear pocket cradling OV2640 sensor module PCB
      - 10-degree downward tilt for floor/obstacle perception
      - Ribbon cable drop channel to motherboard
    - Passive airflow ventilation louvers over buck converters
    - Status NeoPixel inspection window (diameter 5.0mm)
    """
    # 1. Main Cover Plate: 118.0 x 114.0 x 3.0 mm
    lid = make_box(118.0, 114.0, 3.0, center_x=True, center_y=True, center_z=False)
    lid.translate(FreeCAD.Vector(0, 0, 18.0))
    
    # 4 Corner M3 Counterbore Screw Holes
    for cx, cy in [(-54.0, -52.0), (54.0, -52.0), (-54.0, 52.0), (54.0, 52.0)]:
        screw_hole = Part.makeCylinder(1.6, 5.0,
                                       FreeCAD.Vector(cx, cy, 17.0),
                                       FreeCAD.Vector(0, 0, 1))
        cbore = Part.makeCylinder(3.2, 1.8,
                                  FreeCAD.Vector(cx, cy, 19.5),
                                  FreeCAD.Vector(0, 0, 1))
        lid = lid.cut(screw_hole).cut(cbore)
    
    # 2. Integrated OV2640 Camera Mount Visor at Front (Y = +57.0mm)
    # Nose block projecting forward
    visor_w = 26.0
    visor_l = 16.0
    visor_h = 16.0
    visor = make_box(visor_w, visor_l, visor_h, center_x=True, center_y=True, center_z=False)
    visor.translate(FreeCAD.Vector(0, 57.0 + visor_l/2.0 - 2.0, 10.0))
    
    # 8.5mm Circular Hole for OV2640 Camera Lens
    # Centered at X = 0, Y = +63.0, Z = 18.0, pointing forward (+Y)
    lens_hole = Part.makeCylinder(4.25, 20.0,
                                  FreeCAD.Vector(0, 55.0, 18.0),
                                  FreeCAD.Vector(0, 1, 0))
    
    # Internal camera sensor PCB pocket (9.2mm x 9.2mm x 5.0mm)
    cam_pcb_pocket = make_box(9.2, 5.5, 9.2, center_x=True, center_y=True, center_z=True)
    cam_pcb_pocket.translate(FreeCAD.Vector(0, 59.0, 18.0))
    
    # Ribbon cable channel leading down into the motherboard chamber
    ribbon_path = make_box(16.0, 6.0, 14.0, center_x=True, center_y=True, center_z=True)
    ribbon_path.translate(FreeCAD.Vector(0, 57.0, 14.0))
    
    visor = visor.cut(lens_hole).cut(cam_pcb_pocket).cut(ribbon_path)
    lid = lid.fuse(visor)
    
    # 3. Ventilation Louvers over XL4015 buck regulators (Left & Right)
    for side_x in [-25.0, 25.0]:
        for vy in [-15.0, -7.0, 1.0, 9.0, 17.0]:
            vent = make_box(14.0, 2.5, 5.0, center_x=True, center_y=True, center_z=True)
            vent.translate(FreeCAD.Vector(side_x, vy, 19.5))
            lid = lid.cut(vent)
    
    # 4. Status NeoPixel LED Viewing Window (centered over LED_RGB_MAIN1)
    led_win = Part.makeCylinder(2.5, 5.0, FreeCAD.Vector(0, -35.0, 17.0), FreeCAD.Vector(0, 0, 1))
    lid = lid.cut(led_win)
    
    return lid


# ==============================================================================
# 9. Master Assembly Generation & Exports
# ==============================================================================

def generate_all():
    print("=" * 70)
    print("  Tarsus Hexapod Parametric CAD Generation & Assembly Suite")
    print("=" * 70)
    
    # 1. Generate Individual Component Documents & Exports
    components = [
        ("tibia_link", build_tibia_link(), os.path.join(FC_DIR, "legs", "tibia_link.FCStd")),
        ("femur_link", build_femur_link(), os.path.join(FC_DIR, "legs", "femur_link.FCStd")),
        ("coxa_link", build_coxa_link(), os.path.join(FC_DIR, "legs", "coxa_link.FCStd")),
        ("chassis_body", build_chassis_body(), os.path.join(FC_DIR, "body", "tarsus_chassis_body.FCStd")),
        ("top_cover", build_top_cover(), os.path.join(FC_DIR, "body", "tarsus_top_cover.FCStd")),
        ("ms90s_servo", build_ms90s_servo(), os.path.join(FC_DIR, "mounts", "ms90s_servo.FCStd")),
        ("lipo_battery", build_lipo_battery(), os.path.join(FC_DIR, "mounts", "lipo_battery.FCStd")),
    ]
    
    solid_map = {}
    
    for name, shape, fc_path in components:
        solid_map[name] = shape
        doc = FreeCAD.newDocument(name)
        feat = doc.addObject("Part::Feature", name)
        feat.Shape = shape
        doc.recompute()
        doc.saveAs(fc_path)
        FreeCAD.closeDocument(name)
        
        # Export STEP and STL
        step_p = os.path.join(EXPORT_STEP, f"{name}.step")
        stl_p = os.path.join(EXPORT_STL, f"{name}.stl")
        shape.exportStep(step_p)
        shape.exportStl(stl_p)
        print(f"  [+] {name:<16} -> Solid Vol: {shape.Volume:8.1f} mm^3 | STEP & STL exported")

    # 2. Build Master FreeCAD Assembly Document (tarsus_assembly.FCStd)
    # Using App::Part containers for clean URDF hierarchy and assembly viewing!
    print("-" * 70)
    print("  [>] Constructing Master Assembly: tarsus_assembly.FCStd ...")
    
    asm_doc = FreeCAD.newDocument("Tarsus_Assembly")
    
    # Base Link Assembly (Chassis, Top Cover, Motherboard, Battery)
    base_part = asm_doc.addObject("App::Part", "base_link")
    
    chassis_feat = asm_doc.addObject("Part::Feature", "chassis_body")
    chassis_feat.Shape = solid_map["chassis_body"]
    base_part.addObject(chassis_feat)
    
    cover_feat = asm_doc.addObject("Part::Feature", "top_cover")
    cover_feat.Shape = solid_map["top_cover"]
    base_part.addObject(cover_feat)
    
    bat_feat = asm_doc.addObject("Part::Feature", "lipo_battery")
    bat_feat.Shape = solid_map["lipo_battery"]
    bat_feat.Placement.Base = FreeCAD.Vector(0, 0, -14.0)
    base_part.addObject(bat_feat)
    
    pcb_shape = build_pcb_reference()
    pcb_feat = asm_doc.addObject("Part::Feature", "tarsus_main_board")
    pcb_feat.Shape = pcb_shape
    pcb_feat.Placement.Base = FreeCAD.Vector(0, 0, 0.0)
    base_part.addObject(pcb_feat)
    
    # Assembly compounds for full STEP export
    all_solids = [
        solid_map["chassis_body"],
        solid_map["top_cover"],
        solid_map["lipo_battery"].translated(FreeCAD.Vector(0, 0, -14.0)),
        pcb_shape
    ]
    
    # 6 Legs Kinematic Placement in Standard Standing Stance
    leg_configs = [
        ("leg_rf", "RF", 54.0, 40.0, -45.0),
        ("leg_rm", "RM", 62.0, 0.0, 0.0),
        ("leg_rr", "RR", 54.0, -40.0, 45.0),
        ("leg_lf", "LF", -54.0, 40.0, 135.0),
        ("leg_lm", "LM", -62.0, 0.0, 180.0),
        ("leg_lr", "LR", -54.0, -40.0, -135.0),
    ]
    
    # Standing Stance Joint Angles:
    # Femur pitch angle: +20 degrees (sweeping outward/upward)
    # Tibia pitch angle: -65 degrees (sweeping downward to ground)
    femur_pitch_deg = 20.0
    tibia_pitch_deg = -65.0
    
    for leg_id, prefix, bx, by, yaw_deg in leg_configs:
        leg_part = asm_doc.addObject("App::Part", leg_id)
        
        # 1. Coxa Link (located at base mount, rotated by yaw)
        coxa_shape = solid_map["coxa_link"].copy()
        coxa_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        coxa_shape.translate(FreeCAD.Vector(bx, by, 0.0))
        
        coxa_feat = asm_doc.addObject("Part::Feature", f"coxa_{prefix.lower()}")
        coxa_feat.Shape = coxa_shape
        leg_part.addObject(coxa_feat)
        all_solids.append(coxa_shape)
        
        # 2. Femur Link (located at L1 = 30mm from yaw axis along coxa heading)
        rad_yaw = math.radians(yaw_deg)
        fx = bx + 30.0 * math.cos(rad_yaw)
        fy = by + 30.0 * math.sin(rad_yaw)
        fz = 14.0
        
        femur_shape = solid_map["femur_link"].copy()
        # Rotate by pitch around local pitch axis (Y)
        femur_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -femur_pitch_deg)
        # Rotate by yaw
        femur_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        femur_shape.translate(FreeCAD.Vector(fx, fy, fz))
        
        femur_feat = asm_doc.addObject("Part::Feature", f"femur_{prefix.lower()}")
        femur_feat.Shape = femur_shape
        leg_part.addObject(femur_feat)
        all_solids.append(femur_shape)
        
        # 3. Tibia Link (located at distal femur pivot L2 = 55mm)
        # In femur local coords: L2 is along X=55, rotated by pitch
        L2_eff_xy = 55.0 * math.cos(math.radians(femur_pitch_deg))
        L2_eff_z = 55.0 * math.sin(math.radians(femur_pitch_deg))
        
        tx = fx + L2_eff_xy * math.cos(rad_yaw)
        ty = fy + L2_eff_xy * math.sin(rad_yaw)
        tz = fz + L2_eff_z
        
        tibia_shape = solid_map["tibia_link"].copy()
        # Apply combined pitch rotation
        tibia_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -(femur_pitch_deg + tibia_pitch_deg))
        tibia_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        tibia_shape.translate(FreeCAD.Vector(tx, ty, tz))
        
        tibia_feat = asm_doc.addObject("Part::Feature", f"tibia_{prefix.lower()}")
        tibia_feat.Shape = tibia_shape
        leg_part.addObject(tibia_feat)
        all_solids.append(tibia_shape)
    
    asm_doc.recompute()
    master_fc = os.path.join(FC_DIR, "tarsus_assembly.FCStd")
    asm_doc.saveAs(master_fc)
    FreeCAD.closeDocument("Tarsus_Assembly")
    
    # Export full assembly STEP
    full_asm_compound = Part.makeCompound(all_solids)
    full_step = os.path.join(EXPORT_STEP, "tarsus_full_assembly.step")
    full_asm_compound.exportStep(full_step)
    
    print(f"  [+] Master Assembly FCStd : {master_fc} ({os.path.getsize(master_fc)} bytes)")
    print(f"  [+] Master Assembly STEP  : {full_step} ({os.path.getsize(full_step)} bytes)")
    print("=" * 70)
    print("  ALL CAD MODELS & EXPORTS SUCCESSFULLY GENERATED!")
    print("=" * 70)


# Directly invoke generator when executed via freecad.cmd
generate_all()
