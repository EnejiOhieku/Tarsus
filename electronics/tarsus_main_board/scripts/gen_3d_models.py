"""Generate 3D models missing from the KiCad 10 library install:
TS-1187A tactile switch, TI RNN0018A (TPS56C215 VQFN-HR) and JST VH B2P-VH vertical.

Writes 3dmodels/<name>.wrl (coloured, used by the 3D viewer and renders) and
3dmodels/<name>.step (same geometry, swapped in by `kicad-cli pcb export step
--subst-models`). Model frame = footprint frame with Y flipped, Z = 0 at the
board top, units mm. Dimensions follow each footprint's F.Fab outline and the
part datasheets (approximate where the datasheet gives only a range).

  /snap/bin/freecad.cmd scripts/gen_3d_models.py      (run from the project folder)
"""
import os

import FreeCAD as App
import Part

V = App.Vector
OUT = os.path.normpath(os.path.join(os.getcwd(), "3dmodels"))
os.makedirs(OUT, exist_ok=True)

BLACK = (0.10, 0.10, 0.10)
METAL = (0.82, 0.82, 0.84)
TIN = (0.75, 0.75, 0.72)
CREAM = (0.93, 0.90, 0.80)
MARK = (0.85, 0.85, 0.85)


def box(x0, y0, z0, x1, y1, z1):
    """axis box from footprint coords (y down) -> model coords (y up)"""
    ya, yb = -y1, -y0
    return Part.makeBox(x1 - x0, yb - ya, z1 - z0, V(x0, ya, z0))


def prism(pts_fp, z0, z1):
    """extrude a footprint-frame polygon"""
    pts = [V(x, -y, z0) for x, y in pts_fp] + [V(pts_fp[0][0], -pts_fp[0][1], z0)]
    face = Part.Face(Part.makePolygon(pts))
    return face.extrude(V(0, 0, z1 - z0))


def cyl(x, y, r, z0, z1):
    return Part.makeCylinder(r, z1 - z0, V(x, -y, z0))


def write(name, parts):
    """parts: list of (shape, rgb)"""
    Part.makeCompound([s for s, _ in parts]).exportStep(os.path.join(OUT, name + ".step"))
    k = 1 / 2.54  # KiCad VRML unit is 0.1 inch
    with open(os.path.join(OUT, name + ".wrl"), "w") as fh:
        fh.write("#VRML V2.0 utf8\n")
        for s, c in parts:
            verts, tris = s.tessellate(0.02)
            fh.write("Shape { appearance Appearance { material Material { diffuseColor %.3f %.3f %.3f "
                     "specularColor 0.2 0.2 0.2 shininess 0.3 } }\n" % c)
            fh.write(" geometry IndexedFaceSet { creaseAngle 0.5 coord Coordinate { point [\n")
            fh.write(",\n".join("%.4f %.4f %.4f" % (v.x * k, v.y * k, v.z * k) for v in verts))
            fh.write("] }\n coordIndex [\n")
            fh.write(",\n".join("%d,%d,%d,-1" % t for t in tris))
            fh.write("] } }\n")
    print("wrote", name)


# ---- XKB TS-1187A, 5.1 x 5.1 x 1.5 mm SMD tactile switch ----
oct_ = [(-1.4, -2.4), (1.4, -2.4), (2.4, -1.4), (2.4, 1.4), (1.4, 2.4), (-1.4, 2.4), (-2.4, 1.4), (-2.4, -1.4)]
sw = [(prism(oct_, 0.0, 0.80), BLACK),
      (prism([(-2.4, -2.4), (2.4, -2.4), (2.4, 2.4), (-2.4, 2.4)], 0.80, 0.95), METAL),
      (cyl(0, 0, 1.0, 0.95, 1.50), BLACK)]
for sx in (-1, 1):
    for sy in (-1, 1):
        y = sy * 1.875
        xa, xb = sorted((sx * 2.4, sx * 3.35))
        sw.append((box(xa, y - 0.25, 0.0, xb, y + 0.25, 0.15), METAL))           # foot
        xc, xd = sorted((sx * 2.4, sx * 2.55))
        sw.append((box(xc, y - 0.25, 0.0, xd, y + 0.25, 0.60), METAL))           # riser
write("SW_Push_1P1T_XKB_TS-1187A", sw)

# ---- TI RNN0018A (VQFN-HR 18, 3.5 x 3.5 x 0.9 mm) ----
pins = [(-1.65, -0.925, 0.6, 0.25), (-1.375, -0.35, 1.15, 0.4), (-1.375, 0.3, 1.15, 0.25),
        (-1.375, 0.85, 1.15, 0.25), (-1.375, 1.4, 1.15, 0.25), (-0.3, 0.65, 0.3, 2.6), (0.3, 0.65, 0.3, 2.6),
        (1.375, 1.4, 1.15, 0.25), (1.375, 0.85, 1.15, 0.25), (1.375, 0.3, 1.15, 0.25), (1.375, -0.35, 1.15, 0.4),
        (1.65, -0.925, 0.6, 0.25)] + [(x, -1.65, 0.25, 0.6) for x in (1.25, 0.75, 0.25, -0.25, -0.75, -1.25)]
E = 1.75
qfn = [(box(-E, -E, 0.0, E, E, 0.90), BLACK), (cyl(-1.2, -1.2, 0.18, 0.90, 0.92), MARK)]
for x, y, w, h in pins:
    x0, x1, y0, y1 = x - w / 2, x + w / 2, y - h / 2, y + h / 2
    # only the part that reaches the package edge shows as a side terminal
    if x0 < -E + 0.3:
        qfn.append((box(-E - 0.02, y0, 0.0, -E + 0.3, y1, 0.20), TIN))
    if x1 > E - 0.3:
        qfn.append((box(E - 0.3, y0, 0.0, E + 0.02, y1, 0.20), TIN))
    if y0 < -E + 0.3:
        qfn.append((box(x0, -E - 0.02, 0.0, x1, -E + 0.3, 0.20), TIN))
    if y1 > E - 0.3:
        qfn.append((box(x0, E - 0.3, 0.0, x1, E + 0.02, 0.20), TIN))
write("Texas_RNN0018A", qfn)

# ---- JST VH B2P-VH, 2 pins, 3.96 mm, vertical ----
H = 11.0
housing = box(-1.95, -2.0, 0.0, 5.91, 4.8, H)
for px in (0.0, 3.96):
    housing = housing.cut(box(px - 1.5, -1.4, 1.5, px + 1.5, 2.4, H + 0.1))  # contact cavity
housing = housing.fuse(box(-0.75, -3.7, 5.0, 4.71, -2.0, 9.5))  # latch rib
vh = [(housing, CREAM)]
for px in (0.0, 3.96):
    vh.append((box(px - 0.55, -0.55, -3.4, px + 0.55, 0.55, 9.0), TIN))
write("JST_VH_B2P-VH_1x02_P3.96mm_Vertical", vh)
