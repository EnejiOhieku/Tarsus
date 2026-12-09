#!/usr/bin/env python3
"""Grid router, step 1 of 3 (KiCad Python): rasterize copper and list the
connections to route.

  PY=~/.local/share/kicad-appimage/bin/python3.11
  kicad-cli pcb drc --format json -o drc.json tarsus_main_board.kicad_pcb
  $PY scripts/gridroute_raster.py tarsus_main_board.kicad_pcb drc.json WORKDIR
  python3 scripts/gridroute.py WORKDIR            # system Python, numpy+scipy
  $PY scripts/gridroute_apply.py tarsus_main_board.kicad_pcb WORKDIR

Writes WORKDIR/grid.npz-compatible raw files (owner_<layer>.bin, int32,
row-major H x W, value = net code, 0 = free, -2 = keepout) and jobs.json.
Routing layers: F.Cu, B.Cu, In2.Cu. In1.Cu stays solid GND; a GND job is
"reach any via-able cell" and ends in a via to In1.
"""
import json
import math
import os
import re
import struct
import sys

import pcbnew

PCB, DRC, OUT = sys.argv[1], sys.argv[2], sys.argv[3]
RES = float(os.environ.get("GR_RES", "0.1"))  # mm per cell (GR_RES=0.05 for tight spots)
EXCL = {"V_SERVO", "VBAT_SW_RAW", "BUCK_10A_SW", "CHG_SW", "CHG_SNS"}
LAYERS = {"F.Cu": pcbnew.F_Cu, "B.Cu": pcbnew.B_Cu, "In2.Cu": pcbnew.In2_Cu}

b = pcbnew.LoadBoard(PCB)
bb = b.GetBoardEdgesBoundingBox()
# snap the grid origin to the cell size so 0.5/0.25 mm pin pitches land on cell centres
X0 = math.floor(pcbnew.ToMM(bb.GetX()) / RES) * RES
Y0 = math.floor(pcbnew.ToMM(bb.GetY()) / RES) * RES
W = int(math.ceil((pcbnew.ToMM(bb.GetRight()) - X0) / RES)) + 1
H = int(math.ceil((pcbnew.ToMM(bb.GetBottom()) - Y0) / RES)) + 1
grids = {L: [0] * (W * H) for L in LAYERS}


def cell_pt(ix, iy):
    return pcbnew.VECTOR2I(pcbnew.FromMM(X0 + ix * RES), pcbnew.FromMM(Y0 + iy * RES))


def bbox_cells(box, pad_mm=0.0):
    x0 = max(0, int((pcbnew.ToMM(box.GetX()) - pad_mm - X0) / RES))
    y0 = max(0, int((pcbnew.ToMM(box.GetY()) - pad_mm - Y0) / RES))
    x1 = min(W - 1, int((pcbnew.ToMM(box.GetRight()) + pad_mm - X0) / RES) + 1)
    y1 = min(H - 1, int((pcbnew.ToMM(box.GetBottom()) + pad_mm - Y0) / RES) + 1)
    return x0, y0, x1, y1


def paint(L, shape, box, val):
    g = grids[L]
    x0, y0, x1, y1 = bbox_cells(box)
    for iy in range(y0, y1 + 1):
        row = iy * W
        for ix in range(x0, x1 + 1):
            if shape.Collide(cell_pt(ix, iy), 0):
                cur = g[row + ix]
                g[row + ix] = val if cur in (0, val) else -2


def item_cells(item, layers):
    """cells covered by an item's copper, per routing layer"""
    out = []
    for name, L in LAYERS.items():
        if L not in layers:
            continue
        if isinstance(item, pcbnew.ZONE):
            if not item.IsOnLayer(L):
                continue
            box = item.GetBoundingBox()
            x0, y0, x1, y1 = bbox_cells(box)
            for iy in range(y0, y1 + 1, 2):
                for ix in range(x0, x1 + 1, 2):
                    if item.HitTestFilledArea(L, cell_pt(ix, iy)):
                        out.append((name, ix, iy))
            continue
        if not item.IsOnLayer(L):
            continue
        sh = item.GetEffectiveShape(L) if not isinstance(item, pcbnew.PCB_TRACK) or item.Type() == pcbnew.PCB_VIA_T else item.GetEffectiveShape()
        x0, y0, x1, y1 = bbox_cells(item.GetBoundingBox())
        for iy in range(y0, y1 + 1):
            for ix in range(x0, x1 + 1):
                if sh.Collide(cell_pt(ix, iy), 0):
                    out.append((name, ix, iy))
    return out


# pads
for f in b.GetFootprints():
    for p in f.Pads():
        net = p.GetNetCode()
        for name, L in LAYERS.items():
            if p.IsOnLayer(L) or (p.GetDrillSizeX() > 0):
                sh = p.GetEffectiveShape(L) if p.IsOnLayer(L) else p.GetEffectiveHoleShape()
                paint(name, sh, p.GetBoundingBox(), net if net > 0 else -2)
# tracks and vias
for t in b.GetTracks():
    net = t.GetNetCode() or -2
    if t.Type() == pcbnew.PCB_VIA_T:
        for name, L in LAYERS.items():
            paint(name, t.GetEffectiveShape(L), t.GetBoundingBox(), net)
    else:
        for name, L in LAYERS.items():
            if t.GetLayer() == L:
                paint(name, t.GetEffectiveShape(), t.GetBoundingBox(), net)
# zones: every non-GND copper zone except the In2 V_SERVO plane counts as its net's copper
for z in b.Zones():
    if z.GetIsRuleArea():
        # track keepouts (e.g. the In2 servo-supply band) block routing on their layers
        if z.GetDoNotAllowTracks():
            for name, L in LAYERS.items():
                if z.IsOnLayer(L):
                    x0, y0, x1, y1 = bbox_cells(z.GetBoundingBox())
                    for iy in range(y0, y1 + 1):
                        for ix in range(x0, x1 + 1):
                            if z.Outline().Contains(cell_pt(ix, iy)):
                                grids[name][iy * W + ix] = -2
        continue
    n = z.GetNetname()
    if n == "GND" or (n == "V_SERVO" and z.IsOnLayer(pcbnew.In2_Cu) and pcbnew.ToMM(z.GetBoundingBox().GetWidth()) > 60):
        continue
    for name, L in LAYERS.items():
        if not z.IsOnLayer(L):
            continue
        g = grids[name]
        x0, y0, x1, y1 = bbox_cells(z.GetBoundingBox())
        for iy in range(y0, y1 + 1):
            for ix in range(x0, x1 + 1):
                if z.HitTestFilledArea(L, cell_pt(ix, iy)):
                    cur = g[iy * W + ix]
                    g[iy * W + ix] = z.GetNetCode() if cur in (0, z.GetNetCode()) else -2
# board edge keepout (0.35 mm)
edge = int(round(0.35 / RES))
for name in LAYERS:
    g = grids[name]
    for iy in range(H):
        for ix in range(W):
            if ix < edge or iy < edge or ix >= W - 1 - edge or iy >= H - 1 - edge:
                g[iy * W + ix] = -2

for name in LAYERS:
    with open("%s/owner_%s.bin" % (OUT, name.replace(".", "_")), "wb") as fh:
        fh.write(struct.pack("<%di" % (W * H), *grids[name]))

# netclass widths from the project's netclass patterns
import fnmatch
import os
pro = json.load(open(os.path.splitext(PCB)[0] + ".kicad_pro"))["net_settings"]
cls_w = {c["name"]: c["track_width"] for c in pro["classes"]}
widths = {}
for n in b.GetNetsByName().keys():
    name = str(n)
    if not name:
        continue
    w = cls_w["Default"]
    for pat in pro.get("netclass_patterns", []):
        if fnmatch.fnmatchcase(name, pat["pattern"]):
            w = cls_w[pat["netclass"]]
            break
    widths[name] = w

# jobs from DRC unconnected items
d = json.load(open(DRC))
by_uuid = {}
for f in b.GetFootprints():
    for p in f.Pads():
        by_uuid[p.m_Uuid.AsString()] = p
for t in b.GetTracks():
    by_uuid[t.m_Uuid.AsString()] = t
for z in b.Zones():
    by_uuid[z.m_Uuid.AsString()] = z
jobs = []
for v in d["unconnected_items"]:
    its = [by_uuid.get(i["uuid"]) for i in v["items"]]
    if any(i is None for i in its):
        continue
    net = its[0].GetNetname()
    if net in EXCL:
        continue
    lay = [L for L in LAYERS.values()]
    A = item_cells(its[0], lay)
    if net == "GND":
        jobs.append(dict(net=net, code=its[0].GetNetCode(), width=0.3, kind="via", A=A,
                         desc=" | ".join(i["description"][:50] for i in v["items"])))
        continue
    B = item_cells(its[1], lay)
    if not A or not B:
        continue
    jobs.append(dict(net=net, code=its[0].GetNetCode(), width=widths.get(net, 0.2), kind="pair", A=A, B=B,
                     desc=" | ".join(i["description"][:50] for i in v["items"])))
json.dump(dict(W=W, H=H, X0=X0, Y0=Y0, RES=RES, layers=list(LAYERS), jobs=jobs), open(OUT + "/jobs.json", "w"))
print("grid %dx%d, %d jobs" % (W, H, len(jobs)))
