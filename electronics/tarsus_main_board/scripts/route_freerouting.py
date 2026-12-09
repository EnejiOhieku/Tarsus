#!/usr/bin/env python3
"""Freerouting round trip that leaves the power copper alone.

Run with KiCad's bundled Python (needs pcbnew):
  PY=~/.local/share/kicad-appimage/bin/python3.11
  $PY scripts/route_freerouting.py prep   board.kicad_pcb out.dsn
  java -jar freerouting.jar -de out.dsn -do out.ses -mp 5 -mt 1 --gui.enabled=false
  $PY scripts/route_freerouting.py import board.kicad_pcb out.ses
  $PY scripts/route_freerouting.py fill   board.kicad_pcb

prep:   exports the DSN, makes In1/In2 power layers (no signal routing there),
        drops every plane, removes the plane-fed power nets from the netlist and
        turns their tracks, vias and the F/B power pours into keepouts, so the
        router routes around them instead of over them.
--in2:  also lets signals use In2 (V_SERVO plane); battery islands and power
        vias on In2 become keepouts. In1 stays solid GND.
import: imports the session (which replaces all tracks) and puts the power
        tracks and vias back exactly as they were.
fill:   refills all zones.

Keep -mp at 5 or less: Freerouting 2.2.4 hits a NullPointerException in
insert_forced_trace_polyline on this board after pass 5 and never writes the
session file.
"""
import math
import re
import sys

import pcbnew

# nets fed by pours/planes and hand-placed vias; never given to the autorouter
EXCL = {"GND", "V_SERVO", "VBAT_SW_RAW", "BUCK_10A_SW", "CHG_SW", "CHG_SNS"}
CLR = 0.2  # mm keepout margin around power copper


def _block_end(t, j):
    d = 0
    k = j
    while True:
        if t[k] == "(":
            d += 1
        elif t[k] == ")":
            d -= 1
            if d == 0:
                return k + 1
        k += 1


def _q(n):
    return '"%s"' % n if re.search(r"[^A-Za-z0-9_]", n) else n


def prep(pcb, dsn, in2=False):
    b = pcbnew.LoadBoard(pcb)
    pcbnew.ExportSpecctraDSN(b, dsn)
    t = open(dsn).read()
    t = re.sub(r"(\(layer In%s\.Cu\s*\(type )signal" % ("1" if in2 else "[12]"), r"\1power", t)
    sig = ("F.Cu", "B.Cu", "In2.Cu") if in2 else ("F.Cu", "B.Cu")
    # drop planes
    while True:
        j = t.find("(plane ")
        if j < 0:
            break
        t = t[:j] + t[_block_end(t, j):]
    # drop excluded nets from the network
    for n in EXCL:
        for head in ("(net %s\n" % _q(n), "(net %s " % _q(n)):
            while True:
                j = t.find(head)
                if j < 0:
                    break
                t = t[:j] + t[_block_end(t, j):]

    def fix_class(m):
        head, rest = m.group(0).split("(circuit", 1)
        return " ".join(x for x in head.split() if x not in EXCL) + "\n      (circuit" + rest

    t = re.sub(r"\(class [^()]*\(circuit", fix_class, t)
    # drop their wires/vias from the wiring section
    keep = []
    for line in t.split("\n"):
        m = re.search(r'\(net ("[^"]+"|[^ )]+)\)', line)
        if m and ("(wire" in line or "(via" in line) and m.group(1).strip('"') in EXCL:
            continue
        keep.append(line)
    t = "\n".join(keep)
    # keepouts for the power copper
    U = lambda v: pcbnew.ToMM(v) * 1000
    ko = []
    for tr in b.GetTracks():
        if tr.GetNetname() not in EXCL:
            continue
        if tr.Type() == pcbnew.PCB_VIA_T:
            p = tr.GetPosition()
            dia = U(tr.GetWidth(pcbnew.F_Cu)) + 2000 * CLR
            for L in sig:
                ko.append('(keepout "" (circle %s %.0f %.0f %.0f))' % (L, dia, U(p.x), -U(p.y)))
        else:
            L = b.GetLayerName(tr.GetLayer())
            if L not in ("F.Cu", "B.Cu"):
                continue
            a, e = tr.GetStart(), tr.GetEnd()
            w = U(tr.GetWidth()) / 2 + 1000 * CLR
            x0, y0, x1, y1 = U(a.x), -U(a.y), U(e.x), -U(e.y)
            dx, dy = x1 - x0, y1 - y0
            ln = math.hypot(dx, dy)
            if ln < 10:  # zero-length stub (its pad/via already blocks the spot); a collapsed polygon hangs Freerouting
                continue
            ux, uy = dx / ln, dy / ln
            nx, ny = -uy * w, ux * w
            x0 -= ux * w; y0 -= uy * w; x1 += ux * w; y1 += uy * w
            pts = [(x0 + nx, y0 + ny), (x1 + nx, y1 + ny), (x1 - nx, y1 - ny), (x0 - nx, y0 - ny), (x0 + nx, y0 + ny)]
            ko.append('(keepout "" (polygon %s 0 %s))' % (L, " ".join("%.0f %.0f" % q for q in pts)))
    for z in b.Zones():
        if z.GetIsRuleArea() or z.GetNetname() == "GND":
            continue
        L = b.GetLayerName(z.GetFirstLayer())
        if L not in sig or (L == "In2.Cu" and z.GetNetname() == "V_SERVO"):
            continue
        o = z.Outline().Outline(0)
        pts = [(U(o.CPoint(i).x), -U(o.CPoint(i).y)) for i in range(o.PointCount())]
        pts.append(pts[0])
        ko.append('(keepout "" (polygon %s 0 %s))' % (L, " ".join("%.0f %.0f" % q for q in pts)))
    k = t.find("(boundary")
    e = _block_end(t, k)
    t = t[:e] + "\n    " + "\n    ".join(ko) + t[e:]
    open(dsn, "w").write(t)
    print("dsn written, %d keepouts" % len(ko))


def sanitize_ses(ses):
    """Drop wires whose path has fewer than two points; KiCad rejects the whole
    session file on one of these, and Freerouting 2.2.4 writes them."""
    t = open(ses).read()
    out, i, dropped = [], 0, 0
    while True:
        j = t.find("(wire", i)
        if j < 0:
            out.append(t[i:])
            break
        e = _block_end(t, j)
        blk = t[j:e]
        m = re.search(r"\(path \S+ \d+((?:\s+-?[\d.]+)*)\s*\)", blk)
        if m and len(m.group(1).split()) < 4:
            out.append(t[i:j])
            dropped += 1
        else:
            out.append(t[i:e])
        i = e
    open(ses, "w").write("".join(out))
    return dropped


def do_import(pcb, ses):
    print("dropped %d degenerate wires" % sanitize_ses(ses))
    b = pcbnew.LoadBoard(pcb)
    saved = []
    for tr in b.GetTracks():
        if tr.GetNetname() not in EXCL:
            continue
        if tr.Type() == pcbnew.PCB_VIA_T:
            p = tr.GetPosition()
            saved.append(("via", tr.GetNetname(), (p.x, p.y), int(tr.GetWidth(pcbnew.F_Cu)), int(tr.GetDrillValue())))
        else:
            a, e = tr.GetStart(), tr.GetEnd()
            saved.append(("trk", tr.GetNetname(), (a.x, a.y), (e.x, e.y), int(tr.GetWidth()), int(tr.GetLayer())))
    ok = pcbnew.ImportSpecctraSES(b, ses)
    if not ok:
        print("import failed, board left unchanged")
        return
    for s in saved:
        if s[0] == "via":
            _, n, p, w, dr = s
            v = pcbnew.PCB_VIA(b)
            v.SetPosition(pcbnew.VECTOR2I(*p)); v.SetWidth(w); v.SetDrill(dr)
            v.SetNet(b.FindNet(n)); v.SetViaType(pcbnew.VIATYPE_THROUGH); b.Add(v)
        else:
            _, n, a, e, w, L = s
            tr = pcbnew.PCB_TRACK(b)
            tr.SetStart(pcbnew.VECTOR2I(*a)); tr.SetEnd(pcbnew.VECTOR2I(*e)); tr.SetWidth(w)
            tr.SetLayer(L); tr.SetNet(b.FindNet(n)); b.Add(tr)
    pcbnew.SaveBoard(pcb, b)
    print("import %s, restored %d power items, %d tracks total" % (ok, len(saved), len(b.GetTracks())))


def fill(pcb):
    b = pcbnew.LoadBoard(pcb)
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(pcb, b)


if __name__ == "__main__":
    cmd = sys.argv[1]
    if cmd == "prep":
        prep(sys.argv[2], sys.argv[3], in2="--in2" in sys.argv)
    elif cmd == "import":
        do_import(sys.argv[2], sys.argv[3])
    elif cmd == "fill":
        fill(sys.argv[2])
