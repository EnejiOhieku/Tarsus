"""tibia_link_v3: FSR402 foot + hidden wiring on the (fork-stretched) tibia.

Tibia local frame: shank along +Z (knee bore at Z -7.92, old ball tip at
Z 71.55), leg centre plane X 0, Y 10.  -Y is the calf side (faces the body
in the stance), +X is the horn-side plate (outer face X 20).

- The old V tip and ball (Z > 56) are replaced by a lofted ankle and a
  24 mm puck (Z 64..69).  Its ground face carries a 18.8 x 0.6 mm recess for
  the FSR402 disc (18.3 mm, active area 12.7 mm).
- Tail path: an 8.4 x 0.8 mm slot from the recess to the calf edge, a notch
  through the puck rim, then a channel up the calf face of the ankle and a
  new centre spine to a solder pocket at Z 28..34, where the tail's tabs
  meet two 28 AWG wires.  (FSR402 tail ~38 mm past the disc: check the part
  you buy; the channel runs to Z 34.)
- Wires: a 2.4 x 1.5 mm groove along a new cross-bar to the +X plate's
  outer face, then up its calf member to Z -4, beside the knee axis.

    freecad.cmd -c "exec(open('scripts/tibia_fsr_foot.py').read())"
"""
import FreeCAD
import Part

V = FreeCAD.Vector
STEP = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/"

PUCK_R, PUCK_Z0, PUCK_Z1 = 12.0, 64.0, 69.0
FSR_R, FSR_DEPTH = 9.4, 0.6
TAIL_W, TAIL_D = 8.4, 0.8
CALF_Y = 4.8                 # calf face of the ankle / spine
SPINE_Y1 = 8.0
POCKET_Z = (28.0, 34.0)
GROOVE_W, GROOVE_D = 2.4, 1.5


def box(x0, x1, y0, y1, z0, z1):
    return Part.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))


t = Part.read(STEP + "tibia_link_v2.step").Solids[0]
v0 = t.Volume

# 1. drop the old tip.  The two side plates were joined only there, so this
# leaves two solids; the ankle and the cross-bar join them again.
t = t.cut(box(-60, 60, -20, 40, 56.0, 90.0))

# 2. ankle: loft from the rails' footprint at Z 52 to the puck at Z 64
r_lo = Part.makePolygon([V(-24, CALF_Y, 52), V(16, CALF_Y, 52), V(16, 15.2, 52),
                         V(-24, 15.2, 52), V(-24, CALF_Y, 52)])
c_hi = Part.Wire(Part.makeCircle(8.0, V(0, 10, PUCK_Z0), V(0, 0, 1)))
ankle = Part.makeLoft([r_lo, c_hi], True)
puck = Part.makeCylinder(PUCK_R, PUCK_Z1 - PUCK_Z0, V(0, 10, PUCK_Z0), V(0, 0, 1))
spine = box(-TAIL_W / 2 - 1.6, TAIL_W / 2 + 1.6, CALF_Y, SPINE_Y1, POCKET_Z[0] - 2, 56.0)
bar = box(-26.0, 16.0, CALF_Y, SPINE_Y1, POCKET_Z[0] - 2, POCKET_Z[1])
t = t.fuse([ankle, puck, spine, bar]).removeSplitter()
assert len(t.Solids) == 1, f"tibia is {len(t.Solids)} pieces"
t = t.Solids[0]

# 3. FSR recess, tail slot, rim notch, tail channel, solder pocket
cuts = [
    Part.makeCylinder(FSR_R, FSR_DEPTH + 1, V(0, 10, PUCK_Z1 - FSR_DEPTH), V(0, 0, 1)),
    box(-TAIL_W / 2, TAIL_W / 2, 10 - PUCK_R - 1, 10 - FSR_R + 0.5, PUCK_Z1 - TAIL_D, PUCK_Z1 + 1),
    box(-TAIL_W / 2, TAIL_W / 2, 10 - PUCK_R - 1, CALF_Y + TAIL_D, PUCK_Z0 - 0.5, PUCK_Z1 + 1),
    box(-TAIL_W / 2, TAIL_W / 2, CALF_Y - 1, CALF_Y + TAIL_D, POCKET_Z[1], PUCK_Z1),
    box(-6.0, 6.0, CALF_Y - 1, CALF_Y + 2.2, POCKET_Z[0], POCKET_Z[1]),
    # wire groove: along the bar to the +X plate, then up its calf member
    box(0, 21, CALF_Y - 1, CALF_Y + GROOVE_D, 31 - GROOVE_W / 2, 31 + GROOVE_W / 2),
    box(20 - GROOVE_D, 21, 1.3, CALF_Y + GROOVE_D, 31 - GROOVE_W / 2, 31 + GROOVE_W / 2),
    box(20 - GROOVE_D, 21, 1.3, 1.3 + GROOVE_W, -4.0, 31 + GROOVE_W / 2),
]
t = t.cut(cuts).Solids[0]
print("volume %.1f -> %.1f  valid %s  bbox %s" % (v0, t.Volume, t.isValid(), t.BoundBox))
t.exportStep(STEP + "tibia_link_v3.step")
print("wrote tibia_link_v3.step")
