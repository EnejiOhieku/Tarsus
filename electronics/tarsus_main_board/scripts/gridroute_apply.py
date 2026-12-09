#!/usr/bin/env python3
"""Grid router, step 3 of 3 (KiCad Python): write WORKDIR/routes.json to the
board as tracks (collinear runs merged) and 0.6/0.3 mm vias."""
import json
import sys

import pcbnew

PCB, WD = sys.argv[1], sys.argv[2]
SKIP = set(a[7:] for a in sys.argv[3:] if a.startswith("--skip="))  # nets to leave out
R = json.load(open(WD + "/routes.json"))
X0, Y0, RES = R["X0"], R["Y0"], R["RES"]
LAYER = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In2.Cu": pcbnew.In2_Cu}
b = pcbnew.LoadBoard(PCB)
P = lambda x, y: pcbnew.VECTOR2I(pcbnew.FromMM(X0 + x * RES), pcbnew.FromMM(Y0 + y * RES))
nt = nv = 0
for r in R["routes"]:
    if r["net"] in SKIP:
        continue
    net = b.FindNet(r["net"])
    path = r["path"]
    # split into same-layer runs, then merge collinear steps
    runs, cur = [], [path[0]]
    for a, c in zip(path, path[1:]):
        if c[0] != a[0]:
            runs.append(cur); cur = [c]
        else:
            cur.append(c)
    runs.append(cur)
    for run in runs:
        if len(run) < 2:
            continue
        pts = [run[0]]
        for i in range(1, len(run) - 1):
            d1 = (run[i][1] - pts[-1][1], run[i][2] - pts[-1][2])
            d2 = (run[i + 1][1] - run[i][1], run[i + 1][2] - run[i][2])
            if d1[0] * d2[1] - d1[1] * d2[0] != 0:
                pts.append(run[i])
        pts.append(run[-1])
        L = R["layers"][run[0][0]]
        for a, c in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(b)
            t.SetStart(P(a[1], a[2])); t.SetEnd(P(c[1], c[2])); t.SetWidth(pcbnew.FromMM(r["width"]))
            t.SetLayer(LAYER[L]); t.SetNet(net); b.Add(t); nt += 1
    for (x, y) in r["vias"]:
        v = pcbnew.PCB_VIA(b)
        v.SetPosition(P(x, y)); v.SetWidth(pcbnew.FromMM(0.6)); v.SetDrill(pcbnew.FromMM(0.3))
        v.SetNet(net); v.SetViaType(pcbnew.VIATYPE_THROUGH); b.Add(v); nv += 1
pcbnew.SaveBoard(PCB, b)
print("added %d tracks, %d vias" % (nt, nv))
