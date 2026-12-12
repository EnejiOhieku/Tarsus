"""Open the hip_link yaw-yoke gap by STRETCH_MM so an MG90S horn fits.

The yoke arms sit at local Z 15..20 (top) and -20..-15 (bottom): a 30 mm
gap, which leaves only 0.7 mm between the servo spline tip and the top arm.
A standard horn hub needs ~3.5 mm, and the bottom arm has to pass under
the chassis' 5 mm floor plate (the servo stands on it), so the stack from
the arm's top face (Z 27.6) to the horn top (Z 66.8) needs a 39.5 mm gap.  The section at Z = CUT_Z crosses only the
central web, so the part is split there, the upper half is lifted STRETCH_MM
and the gap is filled by extruding that section.

Run with freecadcmd:  freecadcmd scripts/stretch_hip_yoke.py
"""
import os
import FreeCAD
import Part

STEP_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"
SRC = os.path.join(STEP_DIR, "hip_link.step")
OUT = os.path.join(STEP_DIR, "hip_link_v2.step")
CUT_Z = 12.0
STRETCH_MM = 9.5

s = Part.read(SRC)
solid = s.Solids[0] if s.Solids else Part.makeSolid(s)
bb = solid.BoundBox
big = 200.0
lower_box = Part.makeBox(big, big, CUT_Z - bb.ZMin + 1, FreeCAD.Vector(-big / 2, -big / 2, bb.ZMin - 1))
upper_box = Part.makeBox(big, big, bb.ZMax - CUT_Z + 1, FreeCAD.Vector(-big / 2, -big / 2, CUT_Z))

lower = solid.common(lower_box)
upper = solid.common(upper_box)
upper.translate(FreeCAD.Vector(0, 0, STRETCH_MM))

section = solid.slice(FreeCAD.Vector(0, 0, 1), CUT_Z)
faces = [Part.Face(w) for w in section if w.isClosed()]
# nested wires (holes in the web) -> face with holes via makeFace
face = Part.makeFace(section, "Part::FaceMakerBullseye")
filler = face.extrude(FreeCAD.Vector(0, 0, STRETCH_MM))

out = lower.fuse([filler, upper]).removeSplitter()
out = Part.Solid(out.Shells[0]) if not out.Solids else out.Solids[0]
print("volume src %.1f  out %.1f  filler %.1f" % (solid.Volume, out.Volume, filler.Volume))
print("bbox out", out.BoundBox)
print("valid", out.isValid(), "solids", len(out.Solids) if hasattr(out, "Solids") else 1)
out.exportStep(OUT)
print("wrote", OUT)
