"""Verify the v8 build: joints, and a full interference sweep named by component.

Body names are the importer's generic ones, so each interference pair is
mapped back to its component through component.list.

    TARSUS_CHECK=... python3 scripts/verify_v2.py
"""

import json
import os
import sys
from collections import Counter

from verify_hex60 import C

SC = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft"
TARGET = os.environ.get("TARSUS_CHECK", os.path.join(SC, "tarsus_hex60_v2.sc"))
BUDGET = float(os.environ.get("TARSUS_BUDGET", "1500"))
OUT = os.path.join(os.path.dirname(SC), "exports", "analysis", "interference_v2.json")


def main():
    c = C()
    try:
        print("open", c.tool("open", {"path": TARGET}), flush=True)
        d = c.tool("inspect_design", {"sketches": False, "measure": False, "joints": True})
        joints = d.get("joints") or []
        bad = [j["name"] for j in joints if j.get("errors")]
        print(f"bodies={len(d.get('bodies') or [])} joints={len(joints)} joint_errors={bad}")
        warn = [f["name"] for f in d.get("timeline", []) if f.get("warning")]
        print(f"features with warnings: {len(warn)} {Counter(warn)}")

        comps = c.tool("execute", {"command": "component.list",
                                   "params": {"compact": True, "bodies": True}})
        owner = {}
        for comp in comps.get("components", comps if isinstance(comps, list) else []):
            for b in comp.get("bodies") or []:
                owner[b] = comp.get("name")

        r = c.tool("execute", {"command": "inspect.interference",
                               "params": {"budget_s": BUDGET}})
        hits = r.get("interferences", [])
        rows = []
        for h in hits:
            a, b = owner.get(h["a"], h["a"]), owner.get(h["b"], h["b"])
            rows.append({"a": a, "b": b, "volume_mm3": round(h.get("volume_mm3", 0.0), 2),
                         "centre": [round(v, 1) for v in h.get("center", [])]})
        rows.sort(key=lambda x: -x["volume_mm3"])
        print(f"\ninterferences: {len(rows)}  unchecked: {len(r.get('unchecked', []))}  "
              f"budget_exceeded: {r.get('budget_exceeded')}")
        for x in rows:
            print(f"  {x['volume_mm3']:9.2f} mm3  {x['a']:>18} <> {x['b']:<18} at {x['centre']}")
        json.dump({"target": TARGET, "interferences": rows,
                   "unchecked": r.get("unchecked", [])}, open(OUT, "w"), indent=1)
        print("wrote", OUT)
    finally:
        c.close()


if __name__ == "__main__":
    sys.exit(main())
