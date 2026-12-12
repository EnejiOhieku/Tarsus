#!/usr/bin/env python3
"""Add hand-placed tracks/vias and move footprints from a JSON spec.
  $PY scripts/hand_items.py board.kicad_pcb spec.json
spec: {"move": [[ref, x, y, rot_deg]], "tracks": [[net, layer, w, [[x,y],...]]], "vias": [[net, x, y, dia, drill]]}"""
import json
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1]); F = pcbnew.FromMM
spec = json.load(open(sys.argv[2]))
P = lambda x, y: pcbnew.VECTOR2I(F(x), F(y))
for ref, x, y, rot in spec.get("move", []):
    f = b.FindFootprintByReference(ref)
    f.SetPosition(P(x, y)); f.SetOrientationDegrees(rot)
    print(ref, [(p.GetNumber(), p.GetNetname(), round(pcbnew.ToMM(p.GetPosition().x), 3), round(pcbnew.ToMM(p.GetPosition().y), 3)) for p in f.Pads()])
LID = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In2.Cu": pcbnew.In2_Cu}
n = 0
for net, L, w, pts in spec.get("tracks", []):
    for a, c in zip(pts, pts[1:]):
        t = pcbnew.PCB_TRACK(b); t.SetStart(P(*a)); t.SetEnd(P(*c)); t.SetWidth(F(w)); t.SetLayer(LID[L]); t.SetNet(b.FindNet(net)); b.Add(t); n += 1
for net, x, y, d, dr in spec.get("vias", []):
    v = pcbnew.PCB_VIA(b); v.SetPosition(P(x, y)); v.SetWidth(F(d)); v.SetDrill(F(dr)); v.SetNet(b.FindNet(net)); v.SetViaType(pcbnew.VIATYPE_THROUGH); b.Add(v)
pcbnew.SaveBoard(sys.argv[1], b)
print("added %d tracks, %d vias" % (n, len(spec.get("vias", []))))
