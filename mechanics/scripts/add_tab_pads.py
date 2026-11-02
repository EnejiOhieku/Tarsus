"""MG90S tab pads: the chassis and femur were drawn for an SG90, which is
~1.46 mm shorter below its mounting tabs (MG90S model: 18.46 mm, tab
underside at servo frame Z -13.5).  A 1.8 mm boss under each tab screw hole lets
the MG90S stand on its case bottom with its tabs screwed down flat.

  chassis_body: tab posts' tops at part Y 17 (world Z 50.1), holes 28 mm apart:
                rm/lm radial at X +-30 / +-58; diagonal bays fore-aft at
                (+-25, +-23.25) / (+-25, +-51.25).  Pads go up 1.48 mm (case bottom 0.02 mm
                over the floor).
  femur_link:   bottom plate underside at Y -5, tab holes at X +-2.2 / +-30.
                Pads go down 1.44 mm (0.02 mm to the tab;
                the case bottom sits on the top cap).

  chassis cable slots: 10 x 4 mm through the floor plate at r 22 on each
                leg's line (0, +-59.6, 180 +- 59.6 deg), so the FSR pair and
                servo leads drop into the body next to their bay.

    freecad.cmd -c "exec(open('scripts/add_tab_pads.py').read())"
"""
import math
import os
import FreeCAD
import Part

STEP = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"
CHASSIS_PAD = 1.48
FEMUR_PAD = 1.44
PAD_R = 2.4                 # clears the case ends by 0.12 mm (posts 28 apart, case 22.55)
HOLE_R = 1.05
Y = FreeCAD.Vector(0, 1, 0)

CHASSIS_HOLES = [(30, 0), (58, 0), (-30, 0), (-58, 0)] + [
    (sx * 25, sz * h) for sx in (1, -1) for sz in (1, -1) for h in (23.25, 51.25)]
FEMUR_HOLES = [(2.2, 0), (-2.2, 0), (30, 0), (-30, 0)]


SLOT_R, SLOT_L, SLOT_W = 22.0, 10.0, 4.0
LEG_ANGLES = [0.0, 59.6, -59.6, 180.0, 120.4, -120.4]


def cable_slots():
    out = []
    for a in LEG_ANGLES:
        a = math.radians(a)
        u = FreeCAD.Vector(math.cos(a), 0, math.sin(a))
        t = FreeCAD.Vector(-math.sin(a), 0, math.cos(a))
        c = u * SLOT_R - u * (SLOT_W / 2) - t * (SLOT_L / 2)
        b = Part.makeBox(SLOT_W, SLOT_L, 8.0)
        # box: X along u, Y along t, Z along -Y (part) through the floor
        b.Placement = FreeCAD.Placement(c + FreeCAD.Vector(0, 2.0, 0),
                                        FreeCAD.Rotation(u, t, FreeCAD.Vector(0, -1, 0), "ZXY"))
        out.append(b)
    return out


def padded(src, out, holes, y0, direction, PAD, extra_cuts=()):
    s = Part.read(os.path.join(STEP, src))
    solid = s.Solids[0]
    v0 = solid.Volume
    pads = [Part.makeCylinder(PAD_R, PAD, FreeCAD.Vector(x, y0, z), Y * direction) for x, z in holes]
    solid = solid.fuse(pads).removeSplitter()
    solid = solid.Solids[0] if solid.Solids else Part.Solid(solid.Shells[0])
    bores = [Part.makeCylinder(HOLE_R, PAD + 2.0, FreeCAD.Vector(x, y0 - direction * 1.0, z), Y * direction)
             for x, z in holes]
    solid = solid.cut(list(bores) + list(extra_cuts)).Solids[0]
    print(f"{out}: volume {v0:.1f} -> {solid.Volume:.1f}  valid {solid.isValid()}  bbox {solid.BoundBox}")
    solid.exportStep(os.path.join(STEP, out))


padded("chassis_body.step", "chassis_body_v2.step", CHASSIS_HOLES, 17.0, 1.0, CHASSIS_PAD, cable_slots())
padded("femur_link.step", "femur_link_v2.step", FEMUR_HOLES, -5.0, -1.0, FEMUR_PAD)
