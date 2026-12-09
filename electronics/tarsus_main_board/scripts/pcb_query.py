#!/usr/bin/env python3
"""List tracks, vias and pads inside a box: $PY scripts/pcb_query.py board x0 y0 x1 y1 [layer]"""
import sys
import pcbnew
b = pcbnew.LoadBoard(sys.argv[1])
x0, y0, x1, y1 = map(float, sys.argv[2:6])
lay = sys.argv[6] if len(sys.argv) > 6 else None
M = pcbnew.ToMM
inb = lambda p: x0 <= M(p.x) <= x1 and y0 <= M(p.y) <= y1
for t in b.GetTracks():
    if lay and t.Type() != pcbnew.PCB_VIA_T and b.GetLayerName(t.GetLayer()) != lay:
        continue
    if t.Type() == pcbnew.PCB_VIA_T:
        if inb(t.GetPosition()):
            p = t.GetPosition(); print("via  %-14s %.3f,%.3f d=%.2f" % (t.GetNetname(), M(p.x), M(p.y), M(t.GetWidth(pcbnew.F_Cu))))
    elif inb(t.GetStart()) or inb(t.GetEnd()):
        a, e = t.GetStart(), t.GetEnd()
        print("trk  %-14s %s %.3f,%.3f -> %.3f,%.3f w=%.2f" % (t.GetNetname(), b.GetLayerName(t.GetLayer()), M(a.x), M(a.y), M(e.x), M(e.y), M(t.GetWidth())))
for f in b.GetFootprints():
    for p in f.Pads():
        if inb(p.GetPosition()):
            q = p.GetPosition(); s = p.GetSize(pcbnew.F_Cu)
            print("pad  %-14s %s.%s %.3f,%.3f %.2fx%.2f" % (p.GetNetname(), f.GetReference(), p.GetNumber(), M(q.x), M(q.y), M(s.x), M(s.y)))
