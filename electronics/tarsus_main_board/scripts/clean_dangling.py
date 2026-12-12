#!/usr/bin/env python3
"""Remove dead-end track stubs and unused vias reported by DRC, keeping T-junctions:
a dangling segment that another track or via touches part-way along is cut back,
along its own line, to the farthest such attach point instead of being deleted.
  kicad-cli pcb drc --format json -o drc.json board.kicad_pcb
  $PY scripts/clean_dangling.py board.kicad_pcb drc.json"""
import json
import math
import sys

import pcbnew

b = pcbnew.LoadBoard(sys.argv[1])
d = json.load(open(sys.argv[2]))
ids = {v["items"][0]["uuid"] for v in d["violations"] if v["type"] in ("track_dangling", "via_dangling")}
items = {t.m_Uuid.AsString(): t for t in b.GetTracks()}
b.BuildConnectivity()
conn = b.GetConnectivity()
TOL = pcbnew.FromMM(0.005)


def touches(net, pt, skip, layer):
    """is pt connected to something other than `skip` on `layer`?"""
    for t in b.GetTracks():
        if t is skip or t.GetNetCode() != net:
            continue
        if t.Type() == pcbnew.PCB_VIA_T:
            if (t.GetPosition() - pt).EuclideanNorm() <= t.GetWidth(layer) / 2:
                return True
        elif t.GetLayer() == layer and t.HitTest(pt, t.GetWidth() // 2):
            return True
    for f in b.GetFootprints():
        for p in f.Pads():
            if p.GetNetCode() == net and p.IsOnLayer(layer) and p.HitTest(pt):
                return True
    for z in b.Zones():
        if z.GetNetCode() == net and not z.GetIsRuleArea() and z.IsOnLayer(layer) and z.HitTestFilledArea(layer, pt):
            return True
    return False


removed = trimmed = 0
for uid in ids:
    t = items.get(uid)
    if t is None:
        continue
    if t.Type() == pcbnew.PCB_VIA_T:
        b.Remove(t); removed += 1
        continue
    net, L = t.GetNetCode(), t.GetLayer()
    a, e = t.GetStart(), t.GetEnd()
    pos = pcbnew.VECTOR2I(0, 0)
    if not conn.TestTrackEndpointDangling(t, False, pos):
        continue
    keep = e if (pos - a).EuclideanNorm() < (pos - e).EuclideanNorm() else a
    free = a if keep is e else e
    # farthest point along the segment (from keep) where another item attaches
    best = None
    ln = (free - keep).EuclideanNorm()
    for o in b.GetTracks():
        if o is t or o.GetNetCode() != net:
            continue
        pts = [o.GetPosition()] if o.Type() == pcbnew.PCB_VIA_T else ([o.GetStart(), o.GetEnd()] if o.GetLayer() == L else [])
        for p in pts:
            if p == keep:
                continue
            if t.HitTest(p, TOL):
                # signed distance along the segment from keep towards free
                dist = ((p.x - keep.x) * (free.x - keep.x) + (p.y - keep.y) * (free.y - keep.y)) / max(ln, 1)
                if pcbnew.FromMM(0.05) < dist < ln - pcbnew.FromMM(0.01) and (best is None or dist > best[0]):
                    best = (dist, p)
    if best is None:
        b.Remove(t); removed += 1
    else:
        # project the attach point onto the segment so the direction does not change
        dx, dy = free.x - keep.x, free.y - keep.y
        k = ((best[1].x - keep.x) * dx + (best[1].y - keep.y) * dy) / float(dx * dx + dy * dy)
        cut = pcbnew.VECTOR2I(int(round(keep.x + k * dx)), int(round(keep.y + k * dy)))
        t.SetStart(keep); t.SetEnd(cut); trimmed += 1
pcbnew.SaveBoard(sys.argv[1], b)
print("removed %d, trimmed %d" % (removed, trimmed))
