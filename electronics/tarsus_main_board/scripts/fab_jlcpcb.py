#!/usr/bin/env python3
"""JLCPCB assembly files from the board: BOM (Comment, Designator, Footprint, LCSC)
and CPL (Designator, Mid X, Mid Y, Layer, Rotation).

Run with KiCad's bundled Python (it needs the pcbnew module):
  ~/.local/share/kicad-appimage/bin/python3.11 scripts/fab_jlcpcb.py

Parts with an empty LCSC field are left out of both files and listed as
not assembled (mounting holes).
Rotation offsets started from the Bouni "JLCPCB Tools" KiCad plugin table and
were corrected against the JLCPCB placement preview. A new part or a changed
LCSC code can need a different offset, so check the preview before paying.
"""
import csv
import math
import os
import re
import sys
from collections import OrderedDict

import pcbnew

HERE = os.path.dirname(os.path.abspath(__file__))
PROJ = os.path.dirname(HERE)
BOARD = os.path.join(PROJ, "tarsus_main_board.kicad_pcb")
OUT = os.path.join(PROJ, "fabrication", "jlcpcb")

# footprint-name regex -> rotation offset in degrees (JLC = KiCad + offset)
ROT = [
    (r"^SOT-223", 180), (r"^SOT-23", 180), (r"^SOT-353", 180), (r"^SOT-363", 180),
    (r"^QFN-", 270), (r"^VQFN-", 270), (r"^Texas_RGE", 270), (r"^Texas_RNN", 270),
    (r"^LQFP-", 270), (r"^TQFP-", 270), (r"^MSOP-", 270),
    (r"^SOIC-", 270), (r"^DFN-", 270), (r"^AO_DFN-", 270),
    (r"^PinHeader_", 90), (r"^AMASS_XT30PW-M", 180),
]
# LCSC code -> offset for parts whose JLCPCB model is turned differently from the
# footprint rule above. The first three were checked in the JLCPCB placement preview, December 2026,
# all of them against JLCPCB's own footprints by check_order.py.
ROT_PART = {
    "C7519": 270,    # USBLC6-2SC6, SOT-23-6
    "C157928": 180,  # JST S3B-XH-A, balance connector
    "C202112": 180,  # Hirose FH12-24S, camera connector
    "C13417": 270,   # SPX3819, SOT-23-5, gas sensor supply
    "C131339": 180,  # JST B3B-PH-K, gas sensor. Turned wrongly, its plug would swap the pins
    "C131337": 180,  # JST B2B-PH-K, camera light and power switch
}
# LCSC code -> (x, y) shift in mm from the pad centre, in the footprint frame (y down),
# for parts whose JLCPCB model is not centred on the pads
OFFSET = {
    "C431092": (0, -0.525),   # XT30PW-M
    "C2681567": (0, 0.175),   # MSK13C02 slide switch
}


def rot_offset(fp_name, lcsc):
    if lcsc in ROT_PART:
        return ROT_PART[lcsc]
    for pat, off in ROT:
        if re.search(pat, fp_name):
            return off
    return 0


def main():
    b = pcbnew.LoadBoard(BOARD)
    os.makedirs(OUT, exist_ok=True)
    origin = b.GetDesignSettings().GetAuxOrigin()
    bom = OrderedDict()
    cpl = []
    skipped = []
    for f in sorted(b.GetFootprints(), key=lambda f: f.GetReference()):
        ref = f.GetReference()
        lcsc = f.GetFieldText("LCSC") if f.HasField("LCSC") else ""
        if f.IsDNP() or f.IsExcludedFromBOM() or not lcsc.strip():
            skipped.append(ref)
            continue
        fp_name = f.GetFPID().GetLibItemName().wx_str() if hasattr(f.GetFPID().GetLibItemName(), "wx_str") else str(f.GetFPID().GetLibItemName())
        ent = bom.setdefault(lcsc, [f.GetValue(), fp_name, []])
        ent[2].append(ref)
        pos = f.GetPosition()
        # body centre: use pad bounding box centre (matches JLC's centroid better for THT/odd origins)
        pads = list(f.Pads())
        if pads:
            bb = pads[0].GetBoundingBox()
            for p in pads[1:]:
                bb.Merge(p.GetBoundingBox())
            pos = bb.Centre()
        if lcsc.strip() in OFFSET:
            dx, dy = OFFSET[lcsc.strip()]
            t = math.radians(f.GetOrientationDegrees())
            pos = pcbnew.VECTOR2I(
                pos.x + pcbnew.FromMM(dx * math.cos(t) + dy * math.sin(t)),
                pos.y + pcbnew.FromMM(dy * math.cos(t) - dx * math.sin(t)))
        x = pcbnew.ToMM(pos.x - origin.x)
        y = -pcbnew.ToMM(pos.y - origin.y)
        layer = "Bottom" if f.IsFlipped() else "Top"
        rot = (f.GetOrientationDegrees() + rot_offset(fp_name, lcsc.strip())) % 360
        if layer == "Bottom":
            rot = (180 - rot) % 360
        cpl.append((ref, "%.3f" % x, "%.3f" % y, layer, "%.1f" % rot))

    def natkey(s):
        return [int(t) if t.isdigit() else t for t in re.split(r"(\d+)", s)]

    with open(os.path.join(OUT, "tarsus_main_board-bom-jlcpcb.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Comment", "Designator", "Footprint", "LCSC"])
        for lcsc, (val, fp, refs) in sorted(bom.items(), key=lambda kv: natkey(kv[1][2][0])):
            w.writerow([val, ",".join(sorted(refs, key=natkey)), fp, lcsc])
    with open(os.path.join(OUT, "tarsus_main_board-cpl-jlcpcb.csv"), "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["Designator", "Mid X", "Mid Y", "Layer", "Rotation"])
        for row in sorted(cpl, key=lambda r: natkey(r[0])):
            w.writerow(row)
    print("BOM lines: %d, placed parts: %d" % (len(bom), len(cpl)))
    print("Not assembled (no LCSC code): %s" % ", ".join(sorted(skipped, key=natkey)))


if __name__ == "__main__":
    sys.exit(main())
