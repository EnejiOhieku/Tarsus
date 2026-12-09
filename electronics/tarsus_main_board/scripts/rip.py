#!/usr/bin/env python3
"""Delete tracks/vias by net and endpoint, dedupe identical tracks.
  $PY scripts/rip.py board.kicad_pcb spec.json
spec: {"tracks": [[net, x1, y1, x2, y2], ...], "vias": [[net, x, y], ...], "dedupe": true}
Coordinates match within 0.01 mm, track ends in either order."""
import json
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1]); M = pcbnew.ToMM
spec = json.load(open(sys.argv[2]))
near = lambda p, x, y: abs(M(p.x) - x) < 0.01 and abs(M(p.y) - y) < 0.01
kill, seen, n_dup = [], set(), 0
for t in b.GetTracks():
    n = t.GetNetname()
    if t.Type() == pcbnew.PCB_VIA_T:
        if any(n == v[0] and near(t.GetPosition(), v[1], v[2]) for v in spec.get("vias", [])):
            kill.append(t)
        continue
    a, e = t.GetStart(), t.GetEnd()
    for s in spec.get("tracks", []):
        if n == s[0] and ((near(a, s[1], s[2]) and near(e, s[3], s[4])) or (near(e, s[1], s[2]) and near(a, s[3], s[4]))):
            kill.append(t); break
    else:
        if spec.get("dedupe"):
            k = (n, t.GetLayer(), t.GetWidth()) + tuple(sorted([(a.x, a.y), (e.x, e.y)]))
            if k in seen:
                kill.append(t); n_dup += 1
            seen.add(k)
for t in kill:
    b.Remove(t)
pcbnew.SaveBoard(sys.argv[1], b)
print("removed %d items (%d duplicates)" % (len(kill), n_dup))
