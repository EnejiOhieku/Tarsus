"""Silkscreen cleanup for the Tarsus main board.

* Reference designators: one size (0.8 mm / 0.15 mm stroke, 0.7 / 0.15 when
  space is short), placed just outside their own courtyard and clear of every
  pad, courtyard, footprint silk art, other text and the board edge. A
  designator that cannot fit is hidden (it stays on F.Fab for assembly).
* Functional labels: servo bank leg tags (LF, LM ...), joint letters (C F T),
  "S + -" pin legends and leg separators; FSR channel numbers; I2C / UART pin
  names; button names; connector names.
* Branding: a small front mark and a centred, mirrored block on the back.

The per-pin header outlines of the servo, FSR and debug headers are removed
(the legends replace them). Every board-level silk text and line is rebuilt on
each run, so the script is idempotent: change labels here, not by hand.

  $PY scripts/silk_cleanup.py            (run from the project folder)
"""
import math
import re
import subprocess
import sys

import pcbnew

BOARD = "tarsus_main_board.kicad_pcb"
MM = 1e6
F, B = pcbnew.F_SilkS, pcbnew.B_SilkS


def mm(v):
    return int(round(v * MM))


class R:
    __slots__ = ("x0", "y0", "x1", "y1")

    def __init__(self, x0, y0, x1, y1):
        self.x0, self.y0, self.x1, self.y1 = min(x0, x1), min(y0, y1), max(x0, x1), max(y0, y1)

    @staticmethod
    def of(box, grow=0.0):
        return R(box.GetLeft() / MM - grow, box.GetTop() / MM - grow,
                 box.GetRight() / MM + grow, box.GetBottom() / MM + grow)

    def hit(self, o, g=0.0):
        return not (self.x1 + g <= o.x0 or o.x1 + g <= self.x0 or self.y1 + g <= o.y0 or o.y1 + g <= self.y0)

    def union(self, o):
        return R(min(self.x0, o.x0), min(self.y0, o.y0), max(self.x1, o.x1), max(self.y1, o.y1))


# ---------------------------------------------------------------- strip old silk
# Removing items breaks later SWIG container iteration in the same process, so
# the strip runs as a child process that saves, and this process reloads.
STRIP_ART = re.compile(r"^(J_L\d_[CFT]1|J_FSR_[LR]1|J_UART1|J_I2C1)$")
if len(sys.argv) > 1 and sys.argv[1] == "--strip":
    b = pcbnew.LoadBoard(BOARD)
    kill = [d for d in b.GetDrawings() if d.GetLayer() in (F, B) and d.GetClass() in ("PCB_TEXT", "PCB_SHAPE")]
    fk = []
    for f in b.GetFootprints():
        if STRIP_ART.match(f.GetReference()):
            fk += [(f, g) for g in f.GraphicalItems() if g.GetLayer() in (F, B) and g.GetClass() != "PCB_TEXT"]
    for d in kill:
        b.Remove(d)
    for f, g in fk:
        f.Remove(g)
    b.Save(BOARD)
    print("stripped %d board silk items, %d header outline items" % (len(kill), len(fk)))
    sys.exit(0)
subprocess.run([sys.executable, __file__, "--strip"], check=True)
b = pcbnew.LoadBoard(BOARD)
edge = None
for d in b.GetDrawings():
    if d.GetLayer() == pcbnew.Edge_Cuts:
        rr = R.of(d.GetBoundingBox())
        edge = rr if edge is None else edge.union(rr)
bom = {f.GetReference(): f for f in b.GetFootprints()}

# ---------------------------------------------------------------- obstacles
pads = {F: [], B: []}
crt = {}
art = []
for f in b.GetFootprints():
    ref = f.GetReference()
    for p in f.Pads():
        r = R.of(p.GetBoundingBox(), 0.05)
        th = p.GetAttribute() in (pcbnew.PAD_ATTRIB_PTH, pcbnew.PAD_ATTRIB_NPTH)
        if th or p.IsOnLayer(pcbnew.F_Cu):
            pads[F].append(r)
        if th or p.IsOnLayer(pcbnew.B_Cu):
            pads[B].append(r)
    c = None
    for gi in f.GraphicalItems():
        if gi.GetLayer() == pcbnew.F_CrtYd:
            rr = R.of(gi.GetBoundingBox())
            c = rr if c is None else c.union(rr)
        elif gi.GetLayer() in (F, B):
            if gi.GetClass() == "PCB_TEXT" and not gi.IsVisible():
                continue
            art.append((ref, gi.GetLayer(), R.of(gi.GetBoundingBox())))
    crt[ref] = c if c is not None else R.of(f.GetBoundingBox(False))

placed = {F: [], B: []}


def fits(r, layer, ignore_crt=(), inset=0.5):
    if r.x0 < edge.x0 + inset or r.y0 < edge.y0 + inset or r.x1 > edge.x1 - inset or r.y1 > edge.y1 - inset:
        return False
    for p in pads[layer]:
        if r.hit(p, 0.12):
            return False
    if layer == F:
        for ref, c in crt.items():
            if ref not in ignore_crt and r.hit(c):
                return False
    for ref, lay, a in art:
        if lay == layer and r.hit(a, 0.12):
            return False
    for t in placed[layer]:
        if r.hit(t, 0.2):
            return False
    return True


def text_rect(t):
    return R.of(t.GetEffectiveTextShape().BBox())


def style(t, h, w):
    t.SetTextSize(pcbnew.VECTOR2I(mm(h), mm(h)))
    t.SetTextThickness(mm(w))
    t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
    t.SetVertJustify(pcbnew.GR_TEXT_V_ALIGN_CENTER)


def new_text(s, layer, h=0.8, w=0.15, angle=0, bold=False):
    t = pcbnew.PCB_TEXT(b)
    t.SetText(s)
    t.SetLayer(layer)
    style(t, h, w)
    t.SetBold(bold)
    t.SetTextAngle(pcbnew.EDA_ANGLE(angle, pcbnew.DEGREES_T))
    if layer == B:
        t.SetMirrored(True)
    return t


def put(t, x, y):
    t.SetPosition(pcbnew.VECTOR2I(mm(x), mm(y)))


report = []


def label(s, cands, layer=F, h=0.8, w=0.15, ignore_crt=(), inset=0.5, bold=False):
    """place s at the first candidate (x, y[, angle]) that fits; 0.7 mm fallback"""
    for hh, ww in ((h, w), (0.7, 0.15)) if h > 0.7 else ((h, w),):
        for c in cands:
            x, y = c[0], c[1]
            a = c[2] if len(c) > 2 else 0
            t = new_text(s, layer, hh, ww, a, bold)
            put(t, x, y)
            r = text_rect(t)
            if fits(r, layer, ignore_crt, inset):
                b.Add(t)
                placed[layer].append(r)
                return t
    report.append("label skipped: %s near (%.1f, %.1f)" % (s, cands[0][0], cands[0][1]))
    return None


def scan(s, layer, h, w, region, pref, bold=False, step=0.25):
    x0, y0, x1, y1 = region
    pts = []
    x = x0
    while x <= x1 + 1e-6:
        y = y0
        while y <= y1 + 1e-6:
            pts.append((math.hypot(x - pref[0], y - pref[1]), x, y))
            y += step
        x += step
    return label(s, [(x, y) for _, x, y in sorted(pts)], layer, h, w, bold=bold)


def line(x0, y0, x1, y1, layer=F, w=0.12):
    s = pcbnew.PCB_SHAPE(b)
    s.SetShape(pcbnew.SHAPE_T_SEGMENT)
    s.SetStart(pcbnew.VECTOR2I(mm(x0), mm(y0)))
    s.SetEnd(pcbnew.VECTOR2I(mm(x1), mm(y1)))
    s.SetLayer(layer)
    s.SetWidth(mm(w))
    b.Add(s)
    placed[layer].append(R(x0 - w / 2, y0 - w / 2, x1 + w / 2, y1 + w / 2))


def pxy(p):
    return p.GetPosition().x / MM, p.GetPosition().y / MM


hide_refs = set()

# ---------------------------------------------------------------- servo banks
legs = {}
for ref, f in bom.items():
    m = re.match(r"J_L(\d)_([CFT])1$", ref)
    if m:
        legs[ref] = (int(m.group(1)), m.group(2), f)
        hide_refs.add(ref)
bank = {}
for ref, (n, j, f) in legs.items():
    right = f.GetPosition().x / MM > 30
    xs = sorted(pxy(p)[0] for p in f.Pads())
    bank.setdefault(right, set()).update(xs)
    y = f.GetPosition().y / MM
    if right:
        label(j, [(max(xs) + 1.95, y)], ignore_crt=(ref,))
    else:
        label(j, [(min(xs) - 1.85, y)], ignore_crt=(ref,), inset=0.4)
for n in range(1, 7):
    trip = [v for v in legs.values() if v[0] == n]
    ys = [v[2].GetPosition().y / MM for v in trip]
    f0 = trip[0][2]
    right = f0.GetPosition().x / MM > 30
    xs = sorted(pxy(p)[0] for p in f0.Pads())
    tag = f0.GetValue()[:2]
    refs = tuple(r for r, v in legs.items() if v[0] == n)
    x = max(xs) + 3.3 if right else min(xs) - 3.05
    label(tag, [(x, sum(ys) / len(ys), 90)], h=0.8, ignore_crt=refs, inset=0.4)   # RR: no room beside C_VBAT1
    # separator below each leg except the last one in the bank
    ymax = max(ys)
    others = [v[2].GetPosition().y / MM for v in legs.values() if (v[2].GetPosition().x / MM > 30) == right]
    if ymax < max(others) - 0.1:
        ysep = ymax + 1.27
        if right:
            line(min(xs) - 0.6, ysep, max(xs) + 3.85, ysep)
        else:
            line(min(xs) - 3.55, ysep, max(xs) + 0.6, ysep)
rows = sorted({round(v[2].GetPosition().y / MM, 2) for v in legs.values()})
allrefs = tuple(legs)
xr = sorted(bank[True])    # pin3 S, pin2 +, pin1 - (left to right)
for s, x in zip(("S", "+", "-"), xr):
    label(s, [(x, rows[0] - 1.7), (x, rows[0] - 1.55)], h=0.9, ignore_crt=allrefs + ("R_L1_C1",))   # only its courtyard reaches here
xl = sorted(bank[False])   # pin1 -, pin2 +, pin3 S
for s, x in zip(("-", "+", "S"), xl):   # between the FSR header and the first servo row
    label(s, [(x, (rows[0] + 20.64) / 2)], h=0.7, w=0.15, ignore_crt=allrefs + ("J_FSR_L1",), inset=0.3)

# ---------------------------------------------------------------- FSR
for ref in ("J_FSR_L1", "J_FSR_R1"):
    f = bom[ref]
    hide_refs.add(ref)
    sig = [p for p in f.Pads() if p.GetNetname().startswith("FSR")]
    gnd = [p for p in f.Pads() if p.GetNetname() == "GND"]
    ys, yg = pxy(sig[0])[1], pxy(gnd[0])[1]
    xs = sorted(pxy(p)[0] for p in f.Pads())
    for p in sig:
        ch = re.sub(r"\D", "", p.GetNetname())
        if ref == "J_FSR_L1":   # squeezed under C_TOF_OUT2's pads (outside its body)
            label(ch, [(pxy(p)[0], ys - 1.53), (pxy(p)[0], ys - 1.46)], h=0.7, w=0.15, ignore_crt=(ref, "C_TOF_OUT2"))
        else:
            label(ch, [(pxy(p)[0], min(ys, yg) - 1.7)], ignore_crt=(ref,))
    if ref == "J_FSR_L1":   # same columns as the servo bank letters and tags
        label("S", [(min(xs) - 1.85, ys)], ignore_crt=(ref,), inset=0.4)
        label("G", [(min(xs) - 1.85, yg)], ignore_crt=(ref,), inset=0.4)
        label("FSR", [(min(xs) - 3.05, (ys + yg) / 2, 90)], ignore_crt=(ref,), inset=0.4)
    else:
        label("S", [(max(xs) + 1.6, ys), (min(xs) - 1.6, ys)], ignore_crt=(ref,))
        label("G", [(max(xs) + 1.6, yg), (min(xs) - 1.6, yg)], ignore_crt=(ref,))
        label("FSR", [(min(xs) - 1.75, (ys + yg) / 2, 90), (min(xs) - 2.9, (ys + yg) / 2, 90)],
              ignore_crt=(ref,))

# ---------------------------------------------------------------- debug headers
dbg = ("J_UART1", "J_I2C1")
for ref, names, dy in (("J_UART1", ("3V3", "GND", "TX", "RX"), 1.9),
                       ("J_I2C1", ("3V3", "GND", "SCL", "SDA"), 1.65)):
    f = bom[ref]
    hide_refs.add(ref)
    ps = sorted(f.Pads(), key=lambda p: int(p.GetNumber()))
    y = pxy(ps[0])[1]
    for p, s in zip(ps, names):
        label(s, [(pxy(p)[0], y + dy)], h=0.7, w=0.15, ignore_crt=dbg)
    tag = "UART" if "UART" in ref else "I2C"
    x0, x1 = pxy(ps[0])[0], pxy(ps[-1])[0]
    label(tag, [(x0 - 2.7, y), (x0 - 3.2, y), (x0 - 2.7, y + dy), (x0 - 3.2, y + dy)], ignore_crt=dbg)

# ---------------------------------------------------------------- buttons
for ref, s, above in (("SW1", "RESET", True), ("SW2", "BOOT", True),
                      ("SW_VIS_BOOT1", "VIS BOOT", False), ("SW_RST_VIS1", "VIS RST", False)):
    f = bom[ref]
    hide_refs.add(ref)
    x = f.GetPosition().x / MM
    py = [pxy(p)[1] for p in f.Pads()]
    sgn = -1 if above else 1
    y = min(py) if above else max(py)
    label(s, [(x, y + sgn * d) for d in (1.25, 1.15, 1.35, 1.1)], h=0.75, w=0.15, ignore_crt=(ref,))

# ---------------------------------------------------------------- connector and indicator names
for ref, s in (("J_BAT1", "BATT"), ("J_SW_EXT1", "PWR SW"), ("J4", "BAL"), ("J_TOF1", "TOF"),
               ("J_GAS1", "GAS"), ("J_LIGHT1", "LIGHT"),
               ("J_CAM1", "CAM"), ("J1", "USB"),
               ("LED_3V3", "3V3"), ("LED_5V5", "5V"),
               ("D_STAT1", "STAT"), ("LED_RGB_MAIN1", "RGB")):
    if ref not in bom:
        continue
    c = crt[ref]
    cx, cy = (c.x0 + c.x1) / 2, (c.y0 + c.y1) / 2
    half = 0.33 * len(s) + 0.1          # approx. half width of a 0.8 mm label
    cands = [(cx, c.y0 - 0.65), (cx, c.y1 + 0.65), (c.x0 - 0.25 - half, cy), (c.x1 + 0.25 + half, cy),
             (c.x0 - 0.65, cy, 90), (c.x1 + 0.65, cy, 90)]
    for k in (2, 4):
        cands += [(cx - k, c.y0 - 0.65), (cx + k, c.y0 - 0.65), (cx - k, c.y1 + 0.65), (cx + k, c.y1 + 0.65)]
    if ref == "J_SW_EXT1":     # crowded on all four sides: nearest gap to its right
        cands += [(x / 4, y / 4) for y in range(196, 180, -1) for x in range(289, 304)]
    if ref == "J_BAT1":        # between F1 and the mounting hole
        cands += [(62.9, 60.9), (62.9, 60.6), (62.9, 61.2)]
    if label(s, cands) is not None:
        hide_refs.add(ref)

# charge LEDs sit stacked 1.75 mm apart in a 1.4 mm strip between USB-C and their
# own silk: short vertical labels, each shifted away from the other LED
for ref, s_, dys in (("LED_CHG1", "CHG", (-0.3, -0.5, -0.1, 0)), ("LED_FULL1", "OK", (0.15, 0.3, 0))):
    c = crt[ref]
    cy = (c.y0 + c.y1) / 2
    xs_ = [c.x0 - 0.55 - k for k in (0.0, 0.08)]
    if label(s_, [(x, cy + d, 90) for d in dys for x in xs_], h=0.7) is not None:
        hide_refs.add(ref)

# ---------------------------------------------------------------- branding
scan("TARSUS", F, 2.0, 0.3, (1.5, 50.0, 30.0, 60.0), (8.0, 55.0), bold=True)
scan("REV 1.0", F, 0.9, 0.15, (1.5, 50.0, 30.0, 61.0), (8.0, 57.6))
cx = (edge.x0 + edge.x1) / 2
for s, h, w, y, bold in (("TARSUS", 3.0, 0.45, 27.0, True),
                         ("18-DOF HEXAPOD CONTROLLER", 1.3, 0.2, 31.0, False),
                         ("MAIN BOARD  REV 1.0  2026", 1.0, 0.15, 33.6, False),
                         ("ENEJI OHIEKU", 1.0, 0.15, 35.8, False)):
    scan(s, B, h, w, (cx - 10, y - 3, cx + 10, y + 3), (cx, y), bold=bold)


# ---------------------------------------------------------------- reference designators
def area(f):
    c = crt[f.GetReference()]
    return (c.x1 - c.x0) * (c.y1 - c.y0)


shown = 0
fails = []
for f in sorted(bom.values(), key=lambda f: -area(f)):
    ref = f.GetReference()
    t = f.Reference()
    if ref in hide_refs or re.match(r"^(MH|FID|TP|H)\d", ref):
        t.SetVisible(False)
        continue
    t.SetLayer(F)
    t.SetKeepUpright(True)
    c = crt[ref]
    cx_, cy_ = (c.x0 + c.x1) / 2, (c.y0 + c.y1) / 2
    vertical = (c.y1 - c.y0) > 1.3 * (c.x1 - c.x0)
    best = None
    for h, w, pen in ((0.8, 0.15, 0), (0.7, 0.15, 30)):
        style(t, h, w)
        for ang in ((90, 0) if vertical else (0, 90)):
            t.SetTextAngle(pcbnew.EDA_ANGLE(ang, pcbnew.DEGREES_T))
            put(t, cx_, cy_)
            r0 = text_rect(t)
            dx0, dy0 = (r0.x0 + r0.x1) / 2 - cx_, (r0.y0 + r0.y1) / 2 - cy_
            tw, th = r0.x1 - r0.x0, r0.y1 - r0.y0
            pen_a = 0 if ang == (90 if vertical else 0) else 2
            for gi, g in enumerate((0.1, 0.3, 0.6)):
                cands = []
                k = 0.0
                while k <= max((c.x1 - c.x0) / 2, 0.75) + 0.01:
                    for s in ((0,) if k == 0 else (-1, 1)):
                        cands.append((cx_ + s * k, c.y0 - g - th / 2, k))
                        cands.append((cx_ + s * k, c.y1 + g + th / 2, k))
                    k += 0.2
                k = 0.0
                while k <= max((c.y1 - c.y0) / 2, 0.75) + 0.01:
                    for s in ((0,) if k == 0 else (-1, 1)):
                        cands.append((c.x0 - g - tw / 2, cy_ + s * k, k))
                        cands.append((c.x1 + g + tw / 2, cy_ + s * k, k))
                    k += 0.2
                for x, y, k in cands:
                    put(t, x - dx0, y - dy0)
                    if fits(text_rect(t), F):
                        score = pen + pen_a + gi * 3 + k
                        if best is None or score < best[0]:
                            best = (score, h, w, ang, x - dx0, y - dy0)
        if best is not None:
            break
    if best is None:
        t.SetVisible(False)
        fails.append(ref)
        continue
    _, h, w, ang, x, y = best
    style(t, h, w)
    t.SetTextAngle(pcbnew.EDA_ANGLE(ang, pcbnew.DEGREES_T))
    put(t, x, y)
    t.SetVisible(True)
    placed[F].append(text_rect(t))
    shown += 1

for f in bom.values():
    if f.Value().GetLayer() in (F, B):
        f.Value().SetLayer(pcbnew.F_Fab)

for line_ in report:
    print(" ", line_)
print("designators shown %d, hidden for space %d, replaced by labels %d"
      % (shown, len(fails), len(hide_refs)))
print("hidden:", " ".join(sorted(fails)))
b.Save(BOARD)
