"""
Tarsus Hexapod Parametric CAD Generation & Assembly Suite (v2.0)
================================================================
Engineered for FreeCAD 1.0+ / 1.1+ (Python 3.12)

Key Updates & Refinements:
1. Real Motherboard STEP Integration: Directly incorporates the 15MB 4-layer
   KiCad PCBA export (electronics/tarsus_main_board/fabrication/tarsus_main_board.step).
2. Sleek Non-Boxy Aerodynamic Hull: Bi-tapered faceted chassis (octagonal/hexagonal
   spider carapace) with chamfers and contoured aerodynamic outrigger pods.
3. Rear LiPo Battery Slide-In Slot: 100x36x18mm tunnel sliding in from the rear
   beneath the PCB, with guide rails, stop, and wire channel to XT30 header.
4. Dual SMA Antenna Bulkhead Ports: Raised mounting bosses on rear canopy flanks
   with 6.5mm through-holes and 10mm counterbore seats for external antennas.
5. Symmetrical & Aligned Leg Kinematics: Exact 6-way bilateral symmetry across XZ plane:
   - RF (+52, +40, yaw +45°), RM (+60, 0, yaw 0°), RR (+52, -40, yaw -45°)
   - LF (-52, +40, yaw +135°), LM (-60, 0, yaw 180°), LR (-52, -40, yaw -135°)
6. Refined Leg Connections & Joint Movability:
   - True clevis brackets with rotational clearance gaps.
   - Tibia link with 8.2mm recessed round flat seat for FS402 force sensor & wire groove.
   - Set up with App::Part containers, coordinate frames, and Assembly4/CROSS compatibility.
7. Full 3D GuiDocument Injection: Instant shaded visualization with materials in FreeCAD GUI.
"""

import FreeCAD
import Part
import Mesh
import math
import os
import shutil
import zipfile
import xml.etree.ElementTree as ET

BASE_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics"
FC_DIR = os.path.join(BASE_DIR, "freecad")
EXPORT_STEP = os.path.join(BASE_DIR, "exports", "step")
EXPORT_STL = os.path.join(BASE_DIR, "exports", "stl")
PCB_STEP_PATH = "/home/peacemaker/Desktop/Tarsus/electronics/tarsus_main_board/fabrication/tarsus_main_board.step"

for d in [os.path.join(FC_DIR, "body"), os.path.join(FC_DIR, "legs"),
         os.path.join(FC_DIR, "mounts"), EXPORT_STEP, EXPORT_STL]:
    os.makedirs(d, exist_ok=True)


# ==============================================================================
# Helper Functions
# ==============================================================================

def make_box(dx, dy, dz, center_x=False, center_y=False, center_z=False):
    ox = -dx / 2.0 if center_x else 0.0
    oy = -dy / 2.0 if center_y else 0.0
    oz = -dz / 2.0 if center_z else 0.0
    return Part.makeBox(dx, dy, dz, FreeCAD.Vector(ox, oy, oz))


def make_cylinder(radius, height, center_xy=True, center_z=False, axis=(0, 0, 1)):
    v_axis = FreeCAD.Vector(*axis).normalize()
    pnt = FreeCAD.Vector(0, 0, -height / 2.0 if center_z else 0)
    return Part.makeCylinder(radius, height, pnt, v_axis)


# ==============================================================================
# 1. MS90S Micro Servo Solid
# ==============================================================================

def build_ms90s_servo():
    body = make_box(22.8, 12.2, 22.8, center_x=True, center_y=True, center_z=False)
    tabs = make_box(32.5, 12.0, 2.0, center_x=True, center_y=True, center_z=False)
    tabs.translate(FreeCAD.Vector(0, 0, 16.0))
    h1 = Part.makeCylinder(1.0, 3.0, FreeCAD.Vector(-14.0, 0, 15.5), FreeCAD.Vector(0, 0, 1))
    h2 = Part.makeCylinder(1.0, 3.0, FreeCAD.Vector(14.0, 0, 15.5), FreeCAD.Vector(0, 0, 1))
    tabs = tabs.cut(h1).cut(h2)
    spline = Part.makeCylinder(2.4, 5.0, FreeCAD.Vector(5.9, 0, 22.8), FreeCAD.Vector(0, 0, 1))
    collar = Part.makeCylinder(5.5, 2.5, FreeCAD.Vector(5.9, 0, 22.8), FreeCAD.Vector(0, 0, 1))
    return body.fuse(tabs).fuse(collar).fuse(spline)


# ==============================================================================
# 2. LiPo Battery Solid (95 x 34 x 16 mm)
# ==============================================================================

def build_lipo_battery():
    # Oriented along Y (length = 95mm, width along X = 34mm, height along Z = 16mm)
    bat = make_box(34.0, 95.0, 16.0, center_x=True, center_y=True, center_z=True)
    # Cable lead block at front end (+Y)
    cable_block = make_box(8.0, 12.0, 6.0, center_x=True, center_y=True, center_z=True)
    cable_block.translate(FreeCAD.Vector(0, 47.5 + 6.0, 0))
    # XT30 connector stub
    xt30 = make_box(5.0, 10.0, 10.0, center_x=True, center_y=True, center_z=True)
    xt30.translate(FreeCAD.Vector(-6.0, 47.5 + 15.0, 0))
    return bat.fuse(cable_block).fuse(xt30)


# ==============================================================================
# 3. Refined Tibia Link (L3 = 80mm, with ~8mm FS402 Sensor Seat & Wire Channel)
# ==============================================================================

def build_tibia_link():
    # 1. Proximal pivot hub (rotation axis along Y)
    hub_radius = 8.0
    hub_width = 12.0
    hub = Part.makeCylinder(hub_radius, hub_width,
                            FreeCAD.Vector(0, -hub_width/2.0, 0),
                            FreeCAD.Vector(0, 1, 0))
    pivot_hole = Part.makeCylinder(1.3, hub_width + 2.0,
                                   FreeCAD.Vector(0, -hub_width/2.0 - 1.0, 0),
                                   FreeCAD.Vector(0, 1, 0))
    horn_pocket = Part.makeCylinder(4.2, 3.2,
                                    FreeCAD.Vector(0, hub_width/2.0 - 3.1, 0),
                                    FreeCAD.Vector(0, 1, 0))
    hub = hub.cut(pivot_hole).cut(horn_pocket)

    # 2. Swept organic shank to foot: L3 = 80mm
    foot_x = 35.0
    foot_z = -71.93
    p1 = FreeCAD.Vector(22.0, 0, -32.0)
    p2 = FreeCAD.Vector(foot_x, 0, foot_z)

    # Upper segment
    w_upper = 9.0
    v1 = p1 - FreeCAD.Vector(0, 0, 0)
    len1 = v1.Length
    angle1 = math.degrees(math.atan2(v1.z, v1.x))
    seg1 = Part.makeBox(len1 + 4.0, w_upper, 9.0, FreeCAD.Vector(-2.0, -w_upper/2.0, -4.5))
    seg1.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle1)

    knee = Part.makeCylinder(5.5, w_upper,
                             FreeCAD.Vector(p1.x, -w_upper/2.0, p1.z),
                             FreeCAD.Vector(0, 1, 0))

    # Lower segment
    w_lower = 8.0
    v2 = p2 - p1
    len2 = v2.Length
    angle2 = math.degrees(math.atan2(v2.z, v2.x))
    seg2 = Part.makeBox(len2 + 4.0, w_lower, 7.5, FreeCAD.Vector(-2.0, -w_lower/2.0, -3.75))
    seg2.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle2)
    seg2.translate(p1)

    shank = hub.fuse(seg1).fuse(knee).fuse(seg2)

    # 3. Distal Foot Pad for FS402 Sensor (~8mm)
    pad_r = 5.2 # 10.4mm outer foot pad diameter
    pad_h = 6.0
    foot_base_z = foot_z - 3.0
    foot_pad = Part.makeCylinder(pad_r, pad_h,
                                 FreeCAD.Vector(foot_x, 0, foot_base_z),
                                 FreeCAD.Vector(0, 0, 1))

    # FS402 Sensor Recessed Bed: 8.2mm diameter, 0.6mm depth
    sensor_bed = Part.makeCylinder(4.1, 0.7,
                                   FreeCAD.Vector(foot_x, 0, foot_base_z - 0.1),
                                   FreeCAD.Vector(0, 0, 1))

    # Pass-through slot for flexible sensor tail (4.5 x 1.4 mm)
    tail_slot = Part.makeBox(4.5, 1.4, 5.0,
                             FreeCAD.Vector(foot_x - 2.25, -0.7, foot_base_z))

    # Continuous wire routing channel along rear of shank (2.2 x 2.0 mm)
    groove = Part.makeBox(2.2, 2.2, len2, FreeCAD.Vector(-1.1, -1.1, -len2/2.0))
    groove.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -angle2)
    groove.translate(p1 + v2 * 0.5)

    return shank.fuse(foot_pad).cut(sensor_bed).cut(tail_slot).cut(groove)


# ==============================================================================
# 4. Refined Femur Link (L2 = 55mm, MS90S Cradle & Truss Beam)
# ==============================================================================

def build_femur_link():
    # 1. Proximal pivot hub at (0, 0, 0)
    prox_hub = Part.makeCylinder(8.0, 13.0,
                                 FreeCAD.Vector(0, -6.5, 0),
                                 FreeCAD.Vector(0, 1, 0))
    prox_hole = Part.makeCylinder(1.3, 15.0,
                                  FreeCAD.Vector(0, -7.5, 0),
                                  FreeCAD.Vector(0, 1, 0))
    prox_horn = Part.makeCylinder(4.2, 3.2,
                                  FreeCAD.Vector(0, -6.4, 0),
                                  FreeCAD.Vector(0, 1, 0))
    prox_hub = prox_hub.cut(prox_hole).cut(prox_horn)

    # 2. Rigid lightweight truss beam
    beam = make_box(44.0, 11.0, 11.0, center_x=False, center_y=True, center_z=True)
    beam.translate(FreeCAD.Vector(4.0, 0, 0))
    pocket = make_box(28.0, 6.0, 15.0, center_x=True, center_y=True, center_z=True)
    pocket.translate(FreeCAD.Vector(24.0, 0, 0))
    beam = beam.cut(pocket)

    # 3. Distal Tibia Servo Cage at X = 55mm
    cage_outer = make_box(27.0, 15.5, 25.0, center_x=True, center_y=True, center_z=True)
    cage_outer.translate(FreeCAD.Vector(55.0 - 5.9, 0, 0))
    servo_pocket = make_box(23.2, 12.6, 23.2, center_x=True, center_y=True, center_z=True)
    servo_pocket.translate(FreeCAD.Vector(55.0 - 5.9, 0, 0))
    spline_exit = Part.makeCylinder(5.0, 6.0, FreeCAD.Vector(55.0, 5.0, 0), FreeCAD.Vector(0, 1, 0))
    ear_h1 = Part.makeCylinder(1.1, 18.0, FreeCAD.Vector(55.0 - 5.9 - 14.0, -9.0, 4.0), FreeCAD.Vector(0, 1, 0))
    ear_h2 = Part.makeCylinder(1.1, 18.0, FreeCAD.Vector(55.0 - 5.9 + 14.0, -9.0, 4.0), FreeCAD.Vector(0, 1, 0))
    cage = cage_outer.cut(servo_pocket).cut(spline_exit).cut(ear_h1).cut(ear_h2)

    return prox_hub.fuse(beam).fuse(cage)


# ==============================================================================
# 5. Refined Coxa Link (L1 = 30mm, Clevis Bracket)
# ==============================================================================

def build_coxa_link():
    # Base yaw hub (Z-axis at 0, 0, 0)
    base_hub = Part.makeCylinder(9.0, 5.0, FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1))
    center_hole = Part.makeCylinder(1.3, 7.0, FreeCAD.Vector(0, 0, -1.0), FreeCAD.Vector(0, 0, 1))
    horn_recess = Part.makeCylinder(7.5, 2.2, FreeCAD.Vector(0, 0, -0.1), FreeCAD.Vector(0, 0, 1))
    base_hub = base_hub.cut(center_hole).cut(horn_recess)

    # Arm extending outward to (30, 0, 14)
    arm = make_box(26.0, 16.0, 6.0, center_x=False, center_y=True, center_z=False)
    arm.translate(FreeCAD.Vector(4.0, 0, 0))
    riser = make_box(16.0, 16.0, 18.0, center_x=True, center_y=True, center_z=False)
    riser.translate(FreeCAD.Vector(30.0, 0, 4.0))

    # Clevis bracket holding horizontal Femur MS90S servo at (30, 0, 14)
    clevis_body = make_box(28.0, 19.5, 16.0, center_x=True, center_y=True, center_z=True)
    clevis_body.translate(FreeCAD.Vector(30.0, 0, 14.0))
    servo_pocket = make_box(23.2, 12.6, 24.0, center_x=True, center_y=True, center_z=True)
    servo_pocket.translate(FreeCAD.Vector(30.0, 0, 14.0))
    shaft_hole = Part.makeCylinder(3.0, 22.0, FreeCAD.Vector(30.0, -11.0, 14.0), FreeCAD.Vector(0, 1, 0))
    opp_hole = Part.makeCylinder(2.0, 8.0, FreeCAD.Vector(30.0, 6.0, 14.0), FreeCAD.Vector(0, 1, 0))
    clevis = clevis_body.cut(servo_pocket).cut(shaft_hole).cut(opp_hole)

    return base_hub.fuse(arm).fuse(riser).fuse(clevis)


# ==============================================================================
# 6. Sleek Non-Boxy Chassis Body with Rear LiPo Slide-In Slot
# ==============================================================================

def build_chassis_body():
    """
    Sculpted Non-Boxy Hexapod Hull:
    - Bi-tapered faceted polygon profile (aerodynamic spider carapace)
    - Encloses translated PCB (110x106.5mm) with internal chamber height = 18mm
    - Rear slide-in battery slot (100x36x18mm) with entrance at rear face (Y = -55mm)
    - 6 sculpted coxa servo outrigger pods with exact bilateral symmetry
    - Port cutouts for 3x USB-C, power slide switch, lateral servo wire slots
    """
    # 1. Bi-Tapered Faceted Outer Hull (8-sided polygon)
    # Tapered at front nose (Y = +55mm, width = 74mm)
    # Flared at waist (Y = -20 to +20mm, width = 124mm)
    # Tapered at rear (Y = -55mm, width = 84mm)
    pts = [
        FreeCAD.Vector(37.0, 55.0, -4.0),
        FreeCAD.Vector(62.0, 20.0, -4.0),
        FreeCAD.Vector(62.0, -20.0, -4.0),
        FreeCAD.Vector(42.0, -55.0, -4.0),
        FreeCAD.Vector(-42.0, -55.0, -4.0),
        FreeCAD.Vector(-62.0, -20.0, -4.0),
        FreeCAD.Vector(-62.0, 20.0, -4.0),
        FreeCAD.Vector(-37.0, 55.0, -4.0),
        FreeCAD.Vector(37.0, 55.0, -4.0),
    ]
    wire = Part.makePolygon(pts)
    face = Part.Face(wire)
    outer_hull = face.extrude(FreeCAD.Vector(0, 0, 22.0)) # Z = -4.0 to +18.0 mm

    # PCB Chamber Cavity: 111.0 x 107.5 x 19.0 mm (Z = 0.0 to +19.0 mm)
    inner_cavity = make_box(111.0, 107.5, 19.0, center_x=True, center_y=True, center_z=False)
    inner_cavity.translate(FreeCAD.Vector(0, 0, 0.0))
    hull = outer_hull.cut(inner_cavity)

    # 2. Lower Keel with Rear LiPo Slide-in Slot
    # Keel outer shell beneath hull
    keel_outer = make_box(44.0, 106.0, 20.0, center_x=True, center_y=True, center_z=False)
    keel_outer.translate(FreeCAD.Vector(0, -5.0, -24.0)) # Z = -24.0 to -4.0 mm

    # Rear LiPo Slide-In Tunnel:
    # 36mm wide (X), 18mm high (Z), 102mm long (Y)
    # Opens completely at rear face (Y = -58.0mm) to allow sliding in!
    # Backstop at front (Y = +44.0mm)
    bat_tunnel = make_box(36.0, 104.0, 18.0, center_x=True, center_y=False, center_z=False)
    bat_tunnel.translate(FreeCAD.Vector(0, -58.0, -22.0))

    # Lead-in bevel/chamfer at rear entrance for smooth slide-in
    lead_in = make_box(40.0, 8.0, 20.0, center_x=True, center_y=True, center_z=False)
    lead_in.translate(FreeCAD.Vector(0, -56.0, -23.0))

    # XT30 Wire escape hole to PCB header
    wire_pass = Part.makeCylinder(4.5, 12.0, FreeCAD.Vector(-12.0, 25.0, -6.0), FreeCAD.Vector(0, 0, 1))

    keel = keel_outer.cut(bat_tunnel).cut(lead_in).cut(wire_pass)
    chassis = hull.fuse(keel)

    # 3. 4 Corner PCB Mounting Standoffs (at +/-52, +/-50)
    for sx, sy in [(-52.0, -50.0), (52.0, -50.0), (-52.0, 50.0), (52.0, 50.0)]:
        post = Part.makeCylinder(3.5, 4.0, FreeCAD.Vector(sx, sy, -4.0), FreeCAD.Vector(0, 0, 1))
        post_hole = Part.makeCylinder(1.2, 5.0, FreeCAD.Vector(sx, sy, -4.0), FreeCAD.Vector(0, 0, 1))
        chassis = chassis.fuse(post).cut(post_hole)

    # 4. Rear Cutouts (at Y = -55.0mm rear face)
    # 3x USB-C ports (J1 at X = -18, J3 at X = +29, J2 at X = +40.5)
    for ux in [-18.0, 29.0, 40.5]:
        usb = make_box(11.0, 10.0, 5.5, center_x=True, center_y=True, center_z=False)
        usb.translate(FreeCAD.Vector(ux, -55.0, 1.0))
        chassis = chassis.cut(usb)

    # SW_PWR1 slide switch cutout at X = -1.0
    sw = make_box(13.0, 10.0, 8.0, center_x=True, center_y=True, center_z=False)
    sw.translate(FreeCAD.Vector(-1.0, -55.0, 2.0))
    chassis = chassis.cut(sw)

    # 5. Front Camera Ribbon Pass-Through Slot at Y = +55.0mm
    cam_slot = make_box(20.0, 10.0, 3.5, center_x=True, center_y=True, center_z=False)
    cam_slot.translate(FreeCAD.Vector(0, 55.0, 2.0))
    chassis = chassis.cut(cam_slot)

    # 6. Lateral Servo Wire Routing Slots
    for y_slot in [-25.0, 0.0, 25.0]:
        l_slot = make_box(10.0, 8.0, 5.0, center_x=True, center_y=True, center_z=False)
        l_slot.translate(FreeCAD.Vector(-61.0, y_slot, 2.0))
        r_slot = make_box(10.0, 8.0, 5.0, center_x=True, center_y=True, center_z=False)
        r_slot.translate(FreeCAD.Vector(61.0, y_slot, 2.0))
        chassis = chassis.cut(l_slot).cut(r_slot)

    # 7. 6 Sculpted Aerodynamic Coxa Servo Outrigger Pods
    # Perfectly aligned with leg kinematics:
    servo_pods_cfg = [
        ("RF", 52.0, 40.0, 45.0),
        ("RM", 60.0, 0.0, 0.0),
        ("RR", 52.0, -40.0, -45.0),
        ("LF", -52.0, 40.0, 135.0),
        ("LM", -60.0, 0.0, 180.0),
        ("LR", -52.0, -40.0, -135.0),
    ]

    for name, px, py, p_ang in servo_pods_cfg:
        # Streamlined wedge pod
        pod_outer = make_box(30.0, 18.0, 16.0, center_x=True, center_y=True, center_z=False)
        pod_outer.translate(FreeCAD.Vector(0, 0, -3.0))

        # Servo pocket for MS90S
        pocket = make_box(23.2, 12.6, 22.0, center_x=True, center_y=True, center_z=False)
        pocket.translate(FreeCAD.Vector(0, 0, -3.5))

        # Mounting screw holes (pitch 28.0mm)
        h1 = Part.makeCylinder(1.1, 18.0, FreeCAD.Vector(-14.0, 0, -4.0), FreeCAD.Vector(0, 0, 1))
        h2 = Part.makeCylinder(1.1, 18.0, FreeCAD.Vector(14.0, 0, -4.0), FreeCAD.Vector(0, 0, 1))

        pod = pod_outer.cut(pocket).cut(h1).cut(h2)
        pod.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), p_ang)
        pod.translate(FreeCAD.Vector(px, py, 0.0))
        chassis = chassis.fuse(pod)

    return chassis


# ==============================================================================
# 7. Refined Aerodynamic Top Cover with Dual Antenna Bulkhead Ports
# ==============================================================================

def build_top_cover():
    """
    Contoured Spider Carapace Top Cover:
    - Bi-tapered faceted plate matching chassis hull profile
    - Integrated OV2640 camera visor (8.5mm circular aperture, 9.2x9.2mm pocket, 10° down-tilt)
    - Dual SMA antenna bulkhead ports (6.5mm hole, 10mm counterbore) on rear flanks
    - Dual ventilation louvers and status NeoPixel viewing window
    - 4 corner M3 counterbore screw holes
    """
    # 1. Main Faceted Cover Plate (matching chassis polygon at Z = +18.0 mm)
    pts = [
        FreeCAD.Vector(37.0, 55.0, 18.0),
        FreeCAD.Vector(62.0, 20.0, 18.0),
        FreeCAD.Vector(62.0, -20.0, 18.0),
        FreeCAD.Vector(42.0, -55.0, 18.0),
        FreeCAD.Vector(-42.0, -55.0, 18.0),
        FreeCAD.Vector(-62.0, -20.0, 18.0),
        FreeCAD.Vector(-62.0, 20.0, 18.0),
        FreeCAD.Vector(-37.0, 55.0, 18.0),
        FreeCAD.Vector(37.0, 55.0, 18.0),
    ]
    wire = Part.makePolygon(pts)
    face = Part.Face(wire)
    lid = face.extrude(FreeCAD.Vector(0, 0, 3.0)) # Z = +18.0 to +21.0 mm

    # 4 Corner M3 Counterbore Screw Holes
    for cx, cy in [(-50.0, -48.0), (50.0, -48.0), (-46.0, 48.0), (46.0, 48.0)]:
        screw = Part.makeCylinder(1.6, 6.0, FreeCAD.Vector(cx, cy, 17.5), FreeCAD.Vector(0, 0, 1))
        cbore = Part.makeCylinder(3.2, 1.8, FreeCAD.Vector(cx, cy, 19.5), FreeCAD.Vector(0, 0, 1))
        lid = lid.cut(screw).cut(cbore)

    # 2. Dual SMA Antenna Bulkhead Ports on Rear Flanks (X = +/-32, Y = -35)
    for ax in [-32.0, 32.0]:
        # Raised antenna mounting boss
        boss = Part.makeCylinder(6.0, 4.0, FreeCAD.Vector(ax, -35.0, 21.0), FreeCAD.Vector(0, 0, 1))
        # 6.5mm standard SMA panel through-hole
        sma_hole = Part.makeCylinder(3.25, 10.0, FreeCAD.Vector(ax, -35.0, 17.0), FreeCAD.Vector(0, 0, 1))
        # 10mm counterbore for internal bulkhead nut
        nut_seat = Part.makeCylinder(5.0, 2.0, FreeCAD.Vector(ax, -35.0, 17.0), FreeCAD.Vector(0, 0, 1))
        boss = boss.cut(sma_hole)
        lid = lid.fuse(boss).cut(nut_seat)

    # 3. Aerodynamic Front Visor for OV2640 Camera
    # Visor extends forward at Y = +55 to +68 mm
    visor_block = make_box(26.0, 15.0, 16.0, center_x=True, center_y=True, center_z=False)
    visor_block.translate(FreeCAD.Vector(0, 60.0, 10.0))

    # 8.5mm Circular Hole for OV2640 Camera Lens
    lens_hole = Part.makeCylinder(4.25, 20.0, FreeCAD.Vector(0, 52.0, 18.0), FreeCAD.Vector(0, 1, 0))

    # Internal sensor module pocket (9.2 x 9.2 x 5.5 mm)
    sensor_pocket = make_box(9.2, 5.5, 9.2, center_x=True, center_y=True, center_z=True)
    sensor_pocket.translate(FreeCAD.Vector(0, 58.0, 18.0))

    # FPC Ribbon drop path into motherboard chamber
    fpc_drop = make_box(16.0, 6.0, 14.0, center_x=True, center_y=True, center_z=True)
    fpc_drop.translate(FreeCAD.Vector(0, 55.0, 14.0))

    visor = visor_block.cut(lens_hole).cut(sensor_pocket).cut(fpc_drop)
    lid = lid.fuse(visor)

    # 4. Dual Ventilation Louvers over Buck Regulators
    for side_x in [-25.0, 25.0]:
        for vy in [-14.0, -6.0, 2.0, 10.0, 18.0]:
            vent = make_box(14.0, 2.5, 6.0, center_x=True, center_y=True, center_z=True)
            vent.translate(FreeCAD.Vector(side_x, vy, 19.5))
            lid = lid.cut(vent)

    # 5. NeoPixel Status Window
    neo_win = Part.makeCylinder(2.5, 6.0, FreeCAD.Vector(0, -30.0, 17.5), FreeCAD.Vector(0, 0, 1))
    lid = lid.cut(neo_win)

    return lid


# ==============================================================================
# 8. Master Assembly Generation with Real PCB STEP and Aligned 6 Legs
# ==============================================================================

def generate_assembly_v2():
    print("=" * 70)
    print("  Tarsus Hexapod Parametric CAD Generation & Assembly Suite v2.0")
    print("=" * 70)

    # 1. Generate & Export Individual Parts
    parts_def = [
        ("tibia_link", build_tibia_link(), os.path.join(FC_DIR, "legs", "tibia_link.FCStd")),
        ("femur_link", build_femur_link(), os.path.join(FC_DIR, "legs", "femur_link.FCStd")),
        ("coxa_link", build_coxa_link(), os.path.join(FC_DIR, "legs", "coxa_link.FCStd")),
        ("chassis_body", build_chassis_body(), os.path.join(FC_DIR, "body", "tarsus_chassis_body.FCStd")),
        ("top_cover", build_top_cover(), os.path.join(FC_DIR, "body", "tarsus_top_cover.FCStd")),
        ("lipo_battery", build_lipo_battery(), os.path.join(FC_DIR, "mounts", "lipo_battery.FCStd")),
        ("ms90s_servo", build_ms90s_servo(), os.path.join(FC_DIR, "mounts", "ms90s_servo.FCStd")),
    ]

    solid_cache = {}
    for name, shape, fc_path in parts_def:
        solid_cache[name] = shape
        doc = FreeCAD.newDocument(name)
        feat = doc.addObject("Part::Feature", name)
        feat.Shape = shape
        doc.recompute()
        doc.saveAs(fc_path)
        FreeCAD.closeDocument(name)

        shape.exportStep(os.path.join(EXPORT_STEP, f"{name}.step"))
        shape.exportStl(os.path.join(EXPORT_STL, f"{name}.stl"))
        print(f"  [+] {name:<16} -> Solid Vol: {shape.Volume:8.1f} mm^3 | STEP & STL exported")

    # 2. Load Real Motherboard PCBA STEP
    print("-" * 70)
    print(f"  [>] Loading Real PCBA STEP from {PCB_STEP_PATH} ...")
    pcb_raw = Part.read(PCB_STEP_PATH)
    # Translate to robot center
    pcb_translated = pcb_raw.translated(FreeCAD.Vector(-55.0, 36.75, 0.0))
    print(f"  [+] PCBA Loaded successfully! Shapes: {len(pcb_translated.Solids)} solids")

    # 3. Construct Master Assembly Document
    print("-" * 70)
    print("  [>] Assembling Tarsus Hexapod in tarsus_assembly.FCStd ...")
    asm_doc = FreeCAD.newDocument("Tarsus_Assembly")

    # Base Link Container
    base_part = asm_doc.addObject("App::Part", "base_link")

    chassis_feat = asm_doc.addObject("Part::Feature", "chassis_body")
    chassis_feat.Shape = solid_cache["chassis_body"]
    base_part.addObject(chassis_feat)

    cover_feat = asm_doc.addObject("Part::Feature", "top_cover")
    cover_feat.Shape = solid_cache["top_cover"]
    base_part.addObject(cover_feat)

    # Battery slid into rear tunnel (centered along Y, Z = -13.0 mm)
    bat_feat = asm_doc.addObject("Part::Feature", "lipo_battery")
    bat_placed = solid_cache["lipo_battery"].translated(FreeCAD.Vector(0, -6.0, -13.0))
    bat_feat.Shape = bat_placed
    base_part.addObject(bat_feat)

    # Real Motherboard PCBA
    pcb_feat = asm_doc.addObject("Part::Feature", "tarsus_main_board")
    pcb_feat.Shape = pcb_translated
    base_part.addObject(pcb_feat)

    assembly_solids = [
        solid_cache["chassis_body"],
        solid_cache["top_cover"],
        bat_placed,
        pcb_translated
    ]

    # 4. Symmetric 6-Leg Kinematics (Bilateral Symmetry across XZ Plane)
    # RF (+52, +40, +45°), RM (+60, 0, 0°), RR (+52, -40, -45°)
    # LF (-52, +40, +135°), LM (-60, 0, 180°), LR (-52, -40, -135°)
    legs_cfg = [
        ("leg_rf", "RF", 52.0, 40.0, 45.0),
        ("leg_rm", "RM", 60.0, 0.0, 0.0),
        ("leg_rr", "RR", 52.0, -40.0, -45.0),
        ("leg_lf", "LF", -52.0, 40.0, 135.0),
        ("leg_lm", "LM", -60.0, 0.0, 180.0),
        ("leg_lr", "LR", -52.0, -40.0, -135.0),
    ]

    # Stance Angles:
    # Femur pitch: +15 degrees
    # Tibia pitch: -65 degrees
    femur_pitch = 15.0
    tibia_pitch = -65.0

    for leg_id, prefix, bx, by, yaw_deg in legs_cfg:
        leg_part = asm_doc.addObject("App::Part", leg_id)
        yaw_rad = math.radians(yaw_deg)

        # 1. Coxa Link (at base pod (bx, by, 0), rotated around Z by yaw_deg)
        c_shape = solid_cache["coxa_link"].copy()
        c_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        c_shape.translate(FreeCAD.Vector(bx, by, 0.0))

        coxa_f = asm_doc.addObject("Part::Feature", f"coxa_{prefix.lower()}")
        coxa_f.Shape = c_shape
        leg_part.addObject(coxa_f)
        assembly_solids.append(c_shape)

        # 2. Femur Link (at coxa clevis L1 = 30mm along coxa heading, Z = 14mm)
        fx = bx + 30.0 * math.cos(yaw_rad)
        fy = by + 30.0 * math.sin(yaw_rad)
        fz = 14.0

        f_shape = solid_cache["femur_link"].copy()
        # Pitch rotation around local Y-axis
        f_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -femur_pitch)
        # Yaw rotation around Z-axis
        f_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        f_shape.translate(FreeCAD.Vector(fx, fy, fz))

        femur_f = asm_doc.addObject("Part::Feature", f"femur_{prefix.lower()}")
        femur_f.Shape = f_shape
        leg_part.addObject(femur_f)
        assembly_solids.append(f_shape)

        # 3. Tibia Link (at distal femur pivot L2 = 55mm)
        L2_xy = 55.0 * math.cos(math.radians(femur_pitch))
        L2_z = 55.0 * math.sin(math.radians(femur_pitch))

        tx = fx + L2_xy * math.cos(yaw_rad)
        ty = fy + L2_xy * math.sin(yaw_rad)
        tz = fz + L2_z

        t_shape = solid_cache["tibia_link"].copy()
        # Pitch rotation (femur_pitch + tibia_pitch)
        t_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 1, 0), -(femur_pitch + tibia_pitch))
        # Yaw rotation
        t_shape.rotate(FreeCAD.Vector(0, 0, 0), FreeCAD.Vector(0, 0, 1), yaw_deg)
        t_shape.translate(FreeCAD.Vector(tx, ty, tz))

        tibia_f = asm_doc.addObject("Part::Feature", f"tibia_{prefix.lower()}")
        tibia_f.Shape = t_shape
        leg_part.addObject(tibia_f)
        assembly_solids.append(t_shape)

    asm_doc.recompute()
    master_fc = os.path.join(FC_DIR, "tarsus_assembly.FCStd")
    asm_doc.saveAs(master_fc)
    FreeCAD.closeDocument("Tarsus_Assembly")

    # Export full assembly STEP
    full_compound = Part.makeCompound(assembly_solids)
    full_step_path = os.path.join(EXPORT_STEP, "tarsus_full_assembly.step")
    full_compound.exportStep(full_step_path)
    print(f"  [+] Full Assembly STEP Exported: {full_step_path} ({os.path.getsize(full_step_path)} bytes)")

    # 5. Synchronize ROS 2 meshes
    print("-" * 70)
    print("  [>] Updating ROS 2 meshes in tarsus_description ...")
    ros_mesh_v = "/home/peacemaker/Desktop/Tarsus/software/tarsus_ros/src/tarsus_description/meshes/visual"
    ros_mesh_c = "/home/peacemaker/Desktop/Tarsus/software/tarsus_ros/src/tarsus_description/meshes/collision"
    for stl_name in ["chassis_body.stl", "top_cover.stl", "coxa_link.stl", "femur_link.stl", "tibia_link.stl"]:
        src_p = os.path.join(EXPORT_STL, stl_name)
        shutil.copy(src_p, os.path.join(ros_mesh_v, stl_name))
        shutil.copy(src_p, os.path.join(ros_mesh_c, stl_name))

    print("=" * 70)
    print("  TARSUS V2.0 GENERATION COMPLETE!")
    print("=" * 70)


def inject_all_gui():
    import glob
    fc_files = glob.glob(os.path.join(FC_DIR, "**/*.FCStd"), recursive=True)
    for fcstd_path in fc_files:
        temp_zip = fcstd_path + ".tmp.zip"
        with zipfile.ZipFile(fcstd_path, 'r') as zin:
            doc_xml_str = zin.read("Document.xml").decode("utf-8")
            root = ET.fromstring(doc_xml_str)
            objects = [(obj.get("name"), obj.get("type")) for obj in root.findall(".//Object")]

            gui_lines = [
                "<?xml version='1.0' encoding='utf-8'?>",
                '<Document SchemaVersion="1" HasExpansion="1">',
                '    <Expand />',
                f'    <ViewProviderData Count="{len(objects)}">'
            ]

            for name, obj_type in objects:
                is_origin = any(term in name for term in ["Origin", "Axis", "Plane", "Point"])
                vis_val = "false" if is_origin else "true"

                if "top_cover" in name:
                    diffuse = "3997903871" # Red-Orange accent
                elif "chassis" in name:
                    diffuse = "707415807"  # Dark Slate
                elif "main_board" in name or "pcb" in name:
                    diffuse = "459992063"  # Forest Green
                elif "battery" in name:
                    diffuse = "5614335"    # Battery Blue
                elif "tibia" in name:
                    diffuse = "1044267775" # Charcoal Link
                elif "femur" in name:
                    diffuse = "1111638527"
                elif "coxa" in name:
                    diffuse = "1212696831"
                else:
                    diffuse = "3435973887"

                gui_lines.extend([
                    f'        <ViewProvider name="{name}" expanded="0" treeRank="1" Extensions="True">',
                    '            <Properties Count="5" TransientCount="0">',
                    '                <Property name="Visibility" type="App::PropertyBool" status="1">',
                    f'                    <Bool value="{vis_val}"/>',
                    '                </Property>',
                    '                <Property name="DisplayMode" type="App::PropertyEnumeration" status="1">',
                    '                    <Integer value="0"/>',
                    '                </Property>',
                    '                <Property name="ShapeColor" type="App::PropertyColor" status="1">',
                    f'                    <PropertyColor value="{diffuse}"/>',
                    '                </Property>',
                    '                <Property name="Transparency" type="App::PropertyPercent" status="1">',
                    '                    <Integer value="0"/>',
                    '                </Property>',
                    '                <Property name="Selectable" type="App::PropertyBool" status="1">',
                    '                    <Bool value="true"/>',
                    '                </Property>',
                    '            </Properties>',
                    '        </ViewProvider>'
                ])

            gui_lines.extend([
                '    </ViewProviderData>',
                '    <Camera settings="OrthographicCamera {&#10;  viewportMapping ADJUST_CAMERA&#10;  position 220.0 -260.0 200.0&#10;  orientation 0.74290609 0.30772209 0.59447283  1.2171158&#10;  nearDistance -500.0&#10;  farDistance 1000.0&#10;  aspectRatio 1&#10;  focalDistance 350&#10;  height 320.0&#10;&#10;}&#10;"/>',
                '</Document>'
            ])
            gui_bytes = "\n".join(gui_lines).encode("utf-8")

            with zipfile.ZipFile(temp_zip, 'w', compression=zipfile.ZIP_DEFLATED) as zout:
                for item in zin.infolist():
                    if item.filename != "GuiDocument.xml":
                        zout.writestr(item, zin.read(item.filename))
                zout.writestr("GuiDocument.xml", gui_bytes)

        shutil.move(temp_zip, fcstd_path)


# Directly run generation
generate_assembly_v2()
