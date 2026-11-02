"""Stretch a link across a plane, for MG90S stacks that outgrow the 30 mm forks.

The part is split at AXIS = CUT; the side below the cut moves -STRETCH along
AXIS and the gap is filled by extruding the cut section.  Pick a cut whose
section crosses only a web, so no bore or fork tab is distorted.

STRETCH_SIDE=above moves the side above the cut by +STRETCH instead.

Optional BORE = "x,y,z,dx,dy,dz,r" cuts a through bore (the tibia knee bore
the smoothing pass never cut).

    STRETCH_SRC=... STRETCH_OUT=... STRETCH_AXIS=x STRETCH_CUT=-12 STRETCH_MM=4.5 \
    freecad.cmd -c "exec(open('scripts/stretch_part.py').read())"
"""
import os
import FreeCAD
import Part

SRC = os.environ["STRETCH_SRC"]
OUT = os.environ["STRETCH_OUT"]
AXIS = os.environ.get("STRETCH_AXIS", "x").lower()
CUT = float(os.environ["STRETCH_CUT"])
S = float(os.environ["STRETCH_MM"])
BORE = os.environ.get("STRETCH_BORE")
SIDE = os.environ.get("STRETCH_SIDE", "below")

i = "xyz".index(AXIS)
n = [0.0, 0.0, 0.0]
n[i] = 1.0
N = FreeCAD.Vector(*n)

s = Part.read(SRC)
solid = s.Solids[0] if s.Solids else Part.makeSolid(s)
big = 400.0
lo = [-big / 2] * 3
lo[i] = CUT - big
below = Part.makeBox(big if i != 0 else big, big if i != 1 else big, big if i != 2 else big,
                     FreeCAD.Vector(*lo))
lo2 = [-big / 2] * 3
lo2[i] = CUT
above = Part.makeBox(big, big, big, FreeCAD.Vector(*lo2))

low = solid.common(below)
high = solid.common(above)
section = solid.slice(N, CUT)
face = Part.makeFace(section, "Part::FaceMakerBullseye")
if SIDE == "above":
    high.translate(N * S)
    filler = face.extrude(N * S)
else:
    low.translate(N * -S)
    filler = face.extrude(N * -S)

out = high.fuse([filler, low]).removeSplitter()
out = out.Solids[0] if out.Solids else Part.Solid(out.Shells[0])
if BORE:
    x, y, z, dx, dy, dz, r = (float(v) for v in BORE.split(","))
    d = FreeCAD.Vector(dx, dy, dz)
    out = out.cut(Part.makeCylinder(r, 120.0, FreeCAD.Vector(x, y, z) - d * 60.0, d)).Solids[0]
print("volume src %.1f  out %.1f  filler %.1f" % (solid.Volume, out.Volume, filler.Volume))
print("bbox out", out.BoundBox)
print("valid", out.isValid())
out.exportStep(OUT)
print("wrote", OUT)
