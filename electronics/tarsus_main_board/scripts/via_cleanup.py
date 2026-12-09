#!/usr/bin/env python3
"""Merge same-net vias whose holes sit closer than the hole-to-hole rule.
The removed via's tracks are bridged to the kept via on each layer they used.
Run with KiCad's bundled Python: $PY scripts/via_cleanup.py board.kicad_pcb"""
import math
import sys

import pcbnew

MIN_H2H = 0.25  # mm, hole edge to hole edge
b = pcbnew.LoadBoard(sys.argv[1])
vias = [t for t in b.GetTracks() if t.Type() == pcbnew.PCB_VIA_T]
gone = set()
merged = 0
for i, a in enumerate(vias):
    if id(a) in gone:
        continue
    for c in vias[i + 1:]:
        if id(c) in gone or c.GetNetCode() != a.GetNetCode():
            continue
        pa, pc = a.GetPosition(), c.GetPosition()
        d = pcbnew.ToMM(math.hypot(pa.x - pc.x, pa.y - pc.y))
        if d - pcbnew.ToMM(a.GetDrillValue() + c.GetDrillValue()) / 2 >= MIN_H2H:
            continue
        # keep the larger via; bridge c's tracks to a
        if c.GetWidth(pcbnew.F_Cu) > a.GetWidth(pcbnew.F_Cu):
            a, c = c, a
            pa, pc = pc, pa
        layers = set()
        for t in b.GetTracks():
            if t.Type() == pcbnew.PCB_VIA_T or t.GetNetCode() != c.GetNetCode():
                continue
            if t.GetStart() == pc or t.GetEnd() == pc:
                layers.add((t.GetLayer(), t.GetWidth()))
        if d > 0.001:
            for L, w in layers:
                t = pcbnew.PCB_TRACK(b)
                t.SetStart(pc); t.SetEnd(pa); t.SetWidth(w); t.SetLayer(L); t.SetNet(c.GetNet()); b.Add(t)
        b.Remove(c)
        gone.add(id(c))
        merged += 1
        if id(a) in gone:
            break
pcbnew.SaveBoard(sys.argv[1], b)
print("merged %d vias" % merged)
