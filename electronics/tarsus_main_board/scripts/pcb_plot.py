#!/usr/bin/env python3
"""Plot one board region with net names, for routing work.
  $PY scripts/pcb_plot.py dump board.kicad_pcb out.json     (KiCad Python)
  python3 scripts/pcb_plot.py plot out.json x0 y0 x1 y1 out.png   (matplotlib)"""
import json
import sys

if sys.argv[1] == "dump":
    import pcbnew
    b = pcbnew.LoadBoard(sys.argv[2]); M = pcbnew.ToMM
    D = dict(pads=[], tracks=[], vias=[])
    for f in b.GetFootprints():
        for p in f.Pads():
            q = p.GetPosition(); s = p.GetSize(pcbnew.F_Cu)
            ang = p.GetOrientation().AsDegrees()
            w, h = (M(s.y), M(s.x)) if round(ang) % 180 == 90 else (M(s.x), M(s.y))
            D["pads"].append([f.GetReference(), p.GetNumber(), p.GetNetname(), M(q.x), M(q.y), w, h,
                              "B" if f.IsFlipped() and p.GetDrillSizeX() == 0 else ("T" if p.GetDrillSizeX() > 0 else "F")])
    for t in b.GetTracks():
        if t.Type() == pcbnew.PCB_VIA_T:
            p = t.GetPosition(); D["vias"].append([t.GetNetname(), M(p.x), M(p.y), M(t.GetWidth(pcbnew.F_Cu))])
        else:
            a, e = t.GetStart(), t.GetEnd()
            D["tracks"].append([t.GetNetname(), b.GetLayerName(t.GetLayer()), M(a.x), M(a.y), M(e.x), M(e.y), M(t.GetWidth())])
    json.dump(D, open(sys.argv[3], "w"))
else:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle, Circle
    D = json.load(open(sys.argv[2])); x0, y0, x1, y1 = map(float, sys.argv[3:7])
    col = {"F.Cu": "#d22", "B.Cu": "#22d", "In2.Cu": "#2a2"}
    fig, ax = plt.subplots(figsize=(14, 14 * (y1 - y0) / (x1 - x0)))
    inb = lambda x, y, m=1: x0 - m <= x <= x1 + m and y0 - m <= y <= y1 + m
    for n, L, ax_, ay, bx, by, w in D["tracks"]:
        if (inb(ax_, ay) or inb(bx, by)) and L in col:
            ax.plot([ax_, bx], [ay, by], color=col[L], lw=w * 72 * 14 / (x1 - x0) / 25.4 * 25.4 / 1.0 * 0.04 * (x1 - x0) / 1.0 if False else max(0.5, w * 700 / (x1 - x0)), alpha=0.55, solid_capstyle="round")
    for ref, num, n, x, y, w, h, side in D["pads"]:
        if inb(x, y):
            ax.add_patch(Rectangle((x - w / 2, y - h / 2), w, h, fc={"F": "#f99", "B": "#99f", "T": "#c9c"}[side], ec="k", lw=0.3, alpha=0.8))
            ax.text(x, y, "%s.%s\n%s" % (ref, num, n[:10]), fontsize=5, ha="center", va="center")
    for n, x, y, d in D["vias"]:
        if inb(x, y):
            ax.add_patch(Circle((x, y), d / 2, fc="#999", ec="k", lw=0.3))
            ax.text(x, y, n[:8], fontsize=4, ha="center", va="center")
    ax.set_xlim(x0, x1); ax.set_ylim(y1, y0); ax.set_aspect("equal"); ax.grid(alpha=0.3)
    ax.set_xticks([x0 + i * 0.5 for i in range(int((x1 - x0) * 2) + 1)], minor=True)
    plt.tight_layout(); plt.savefig(sys.argv[7], dpi=90)
