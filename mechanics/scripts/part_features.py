"""
Tarsus link feature extractor (FreeCAD headless).

For each part it reports:
  * solid volume / bbox / centroid
  * planar faces grouped by plane, with area and bbox
  * cylindrical faces classified as HOLE (material outside, void inside)
    or BOSS, with axis / radius / centre / inferred depth
  * concave planar face clusters = pockets & slots, located by ray casting
    (a face is concave if a ray leaves it along its outward normal and then
    re-enters the solid), which is exactly how the MG90S pockets show up.

Written to run under:  freecad.cmd -c "exec(open(...).read())"
"""

import json
import os

import FreeCAD
import Part

from collections import defaultdict

OUT_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/analysis"
STEP_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"

PARTS = [
    ("hip_link", os.path.join(STEP_DIR, "hip_link.step")),
    ("femur_link", os.path.join(STEP_DIR, "femur_link.step")),
    ("tibia_link", os.path.join(STEP_DIR, "tibia_link.step")),
    ("chassis_body", os.path.join(STEP_DIR, "chassis_body.step")),
    ("body_cover", os.path.join(STEP_DIR, "body_cover.step")),
]


# ---------------------------------------------------------------- ray casting
class RayCaster:
    """Moller-Trumbore over the tessellated solid, to test face concavity."""

    def __init__(self, shape, tol=0.05):
        verts, tris = shape.tessellate(tol)
        self.v = [(p.x, p.y, p.z) for p in verts]
        self.t = tris
        self._cache = {}

    def _arrays(self):
        if self._cache:
            return self._cache
        import numpy as np
        V = np.array(self.v, dtype=float)
        T = np.array(self.t, dtype=int)
        self._cache = {"V": V, "T": T,
                       "A": V[T[:, 0]], "B": V[T[:, 1]], "C": V[T[:, 2]]}
        return self._cache

    def hits_ahead(self, origin, direction, eps=0.02, max_t=5000.0):
        """True if the ray re-enters the solid after leaving `origin`."""
        import numpy as np
        d = self._arrays()
        O = np.array(origin, dtype=float)
        D = np.array(direction, dtype=float)
        n = np.linalg.norm(D)
        if n < 1e-12:
            return False
        D = D / n
        A, B, C = d["A"], d["B"], d["C"]
        e1, e2 = B - A, C - A
        h = np.cross(D, e2)
        a = np.einsum("ij,ij->i", e1, h)
        ok = np.abs(a) > 1e-9
        f = np.zeros_like(a)
        f[ok] = 1.0 / a[ok]
        s = O - A
        u = f * np.einsum("ij,ij->i", s, h)
        ok &= (u >= 0.0) & (u <= 1.0)
        q = np.cross(s, e1)
        v = f * np.dot(q, D)
        ok &= (v >= 0.0) & (u + v <= 1.0)
        t = f * np.einsum("ij,ij->i", e2, q)
        ok &= (t > eps) & (t < max_t)
        return bool(np.any(ok))


def vec(v):
    return [round(float(v.x), 3), round(float(v.y), 3), round(float(v.z), 3)]


# ---------------------------------------------------------- face inventory
def face_inventory(shape, rc=None):
    planes = []
    cyls = []
    others = []
    concave_faces = []
    for i, f in enumerate(shape.Faces):
        surf = f.Surface
        k = surf.__class__.__name__
        c = f.CenterOfMass
        n = None
        try:
            n = f.normalAt(0.5, 0.5)
        except Exception:
            n = None
        fb = f.BoundBox
        rec = {"i": i, "type": k, "area": round(f.Area, 3),
               "centroid": vec(c),
               "bbox": [vec(FreeCAD.Vector(fb.XMin, fb.YMin, fb.ZMin)),
                        vec(FreeCAD.Vector(fb.XMax, fb.YMax, fb.ZMax))],
               "orient": f.Orientation}
        if n is not None:
            rec["normal"] = vec(n)
        if k == "Plane":
            rec["plane_offset"] = round(float(surf.Axis.dot(surf.Position)), 4) if n else None
            planes.append(rec)
        elif k == "Cylinder":
            rec["radius"] = round(float(surf.Radius), 3)
            rec["axis"] = vec(surf.Axis)
            rec["centre"] = vec(surf.Center)
            # hole or boss: does the outward normal point at the axis?
            if n is not None:
                radial = FreeCAD.Vector(c.x - surf.Center.x,
                                        c.y - surf.Center.y,
                                        c.z - surf.Center.z)
                proj = radial - surf.Axis.multiply(radial.dot(surf.Axis))
                if proj.Length > 1e-6:
                    rec["hole"] = bool(proj.normalize().dot(n) < -0.5)
            cyls.append(rec)
        else:
            others.append(rec)
        if k == "Plane" and rc is not None and n is not None:
            if rc.hits_ahead([c.x + n.x * 0.03, c.y + n.y * 0.03, c.z + n.z * 0.03], n):
                rec["concave"] = True
                concave_faces.append(rec)
    return planes, cyls, others, concave_faces


def cluster_pockets(concave, planes):
    """Group concave planar faces whose planes face a common small region."""
    # Two concave faces belong to the same pocket if their (outward) normals
    # point roughly toward each other's centroids, or they are close together.
    groups = []
    used = [False] * len(concave)
    for i, a in enumerate(concave):
        if used[i]:
            continue
        g = [i]
        used[i] = True
        changed = True
        while changed:
            changed = False
            for j, b in enumerate(concave):
                if used[j]:
                    continue
                for k in g:
                    if near_same_pocket(concave[k], b):
                        g.append(j)
                        used[j] = True
                        changed = True
                        break
        groups.append([concave[k] for k in g])
    return groups


def near_same_pocket(a, b, gap=26.0):
    import math
    ca = a["centroid"]
    cb = b["centroid"]
    dist = math.dist(ca, cb)
    if dist > gap:
        return False
    na = a.get("normal", [0, 0, 0])
    nb = b.get("normal", [0, 0, 0])
    # a's normal points toward b, or b's normal points toward a, or parallel walls
    d = [cb[k] - ca[k] for k in range(3)]
    dn = sum(d[k] * na[k] for k in range(3))
    en = sum([ca[k] - cb[k]][0] * nb[k] for k in range(3))
    dot = sum(na[k] * nb[k] for k in range(3))
    toward = (dist > 1e-6 and (dn / dist) > 0.85) or (dist > 1e-6 and (en / dist) > 0.85)
    opposing = dot < -0.85
    return toward or opposing


def bbox_of(faces):
    inf = float("inf")
    lo = [inf] * 3
    hi = [-inf] * 3
    for f in faces:
        for k in range(3):
            lo[k] = min(lo[k], f["bbox"][0][k])
            hi[k] = max(hi[k], f["bbox"][1][k])
    return [round(v, 3) for v in lo], [round(v, 3) for v in hi]


def analyse(name, path):
    shape = Part.Shape()
    shape.read(path)
    solids = shape.Solids
    rc = RayCaster(shape)
    planes, cyls, others, concave = face_inventory(shape, rc)

    print(f"\n{'='*70}\n{name}  ({os.path.basename(path)})\n{'='*70}")
    print(f"  solids={len(solids)} faces={len(shape.Faces)} "
          f"volume={round(shape.Volume,1)} mm3")
    bb = shape.BoundBox
    print(f"  bbox X[{bb.XMin:.2f},{bb.XMax:.2f}] "
          f"Y[{bb.YMin:.2f},{bb.YMax:.2f}] Z[{bb.ZMin:.2f},{bb.ZMax:.2f}]")

    types = defaultdict(int)
    for f in shape.Faces:
        types[f.Surface.__class__.__name__] += 1
    print(f"  face types: {dict(types)}")

    holes = [c for c in cyls if c.get("hole")]
    bosses = [c for c in cyls if not c.get("hole")]
    print(f"  cylinders: {len(holes)} hole-walls, {len(bosses)} bosses")
    for c in sorted(holes, key=lambda x: -x["area"])[:14]:
        print(f"    HOLE r={c['radius']:5.2f} axis={c['axis']} "
              f"centre={c['centre']} area={c['area']}")
    for c in sorted(bosses, key=lambda x: -x["area"])[:8]:
        print(f"    BOSS r={c['radius']:5.2f} axis={c['axis']} "
              f"centre={c['centre']} area={c['area']}")

    if others:
        for o in sorted(others, key=lambda x: -x["area"])[:8]:
            print(f"    OTHER {o['type']:18s} area={o['area']} "
                  f"centroid={o['centroid']}")

    groups = cluster_pockets(concave, planes)
    groups = [g for g in groups if len(g) >= 2]
    print(f"  concave planar faces: {len(concave)} -> {len(groups)} pocket-ish clusters")
    pock_recs = []
    for g in sorted(groups, key=lambda x: -sum(f["area"] for f in x))[:10]:
        lo, hi = bbox_of(g)
        size = [round(hi[k] - lo[k], 2) for k in range(3)]
        area = round(sum(f["area"] for f in g), 1)
        normals = [f["normal"] for f in g]
        pock_recs.append({"n_faces": len(g), "bbox": [lo, hi], "size": size,
                          "area": area, "normals": normals})
        print(f"    POCKET faces={len(g):2d} size={size} area={area} "
              f"at {[round((lo[k]+hi[k])/2,2) for k in range(3)]}")

    rec = {
        "part": name,
        "volume": round(shape.Volume, 3),
        "bbox": [vec(FreeCAD.Vector(bb.XMin, bb.YMin, bb.ZMin)),
                 vec(FreeCAD.Vector(bb.XMax, bb.YMax, bb.ZMax))],
        "centroid": vec(shape.CenterOfMass),
        "n_solids": len(solids),
        "n_faces": len(shape.Faces),
        "face_types": dict(types),
        "holes": holes,
        "bosses": bosses,
        "others": others,
        "planes": planes,
        "pockets": pock_recs,
    }
    os.makedirs(OUT_DIR, exist_ok=True)
    out = os.path.join(OUT_DIR, f"{name}.json")
    with open(out, "w") as fh:
        json.dump(rec, fh, indent=1)
    print(f"  -> {out}")
    return rec


def main():
    for name, path in PARTS:
        if not os.path.exists(path):
            print(f"!! missing {path}")
            continue
        try:
            analyse(name, path)
        except Exception as e:
            import traceback
            print(f"!! {name} failed: {e}")
            traceback.print_exc()


main()
print("\n[OK] feature extraction complete")
