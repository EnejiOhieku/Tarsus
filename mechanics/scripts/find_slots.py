"""
Slot / pocket finder v2  (FreeCAD headless).

A face is part of a recess ("concave") if a ray leaving it along its outward
normal RE-ENTERS the solid.  Concave faces that share an edge belong to the
same feature.  So:

  1. tessellate once, build a numpy ray caster
  2. flag every planar face concave / convex
  3. union-find concave faces across shared edges  -> one cluster per recess
  4. report each recess: bbox, size, face count, dominant normals, and the
     open direction (the axis along which it is NOT bounded)

Cylindrical faces are also classified HOLE / BOSS with axis, radius, centre.

Runs under:  freecad.cmd -c "exec(open(...).read())"
"""

import json
import os
from collections import defaultdict

import FreeCAD
import Part
import numpy as np

STEP_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"
OUT_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/analysis"

PARTS = ["hip_link", "femur_link", "tibia_link", "chassis_body", "body_cover"]


# ------------------------------------------------------------------ ray cast
class RayCaster:
    def __init__(self, shape, tol=0.05):
        verts, tris = shape.tessellate(tol)
        V = np.array([[p.x, p.y, p.z] for p in verts], dtype=float)
        T = np.array(tris, dtype=int)
        self.A = V[T[:, 0]]
        self.B = V[T[:, 1]]
        self.C = V[T[:, 2]]
        self.e1 = self.B - self.A
        self.e2 = self.C - self.A

    def reenters(self, origin, direction, eps=0.05):
        O = np.asarray(origin, float)
        D = np.asarray(direction, float)
        n = np.linalg.norm(D)
        if n < 1e-12:
            return False
        D = D / n
        h = np.cross(D, self.e2)
        a = np.einsum("ij,ij->i", self.e1, h)
        ok = np.abs(a) > 1e-12
        f = np.zeros_like(a)
        f[ok] = 1.0 / a[ok]
        s = O - self.A
        u = f * np.einsum("ij,ij->i", s, h)
        ok &= (u >= -1e-9) & (u <= 1 + 1e-9)
        q = np.cross(s, self.e1)
        v = f * np.dot(q, D)
        ok &= (v >= -1e-9) & (u + v <= 1 + 1e-9)
        t = f * np.einsum("ij,ij->i", self.e2, q)
        ok &= (t > eps) & (t < 5000.0)
        return bool(ok.any())


def v3(v):
    return [round(float(v.x), 3), round(float(v.y), 3), round(float(v.z), 3)]


def edge_key(e):
    p = e.CenterOfMass
    return (round(p.x, 2), round(p.y, 2), round(p.z, 2), round(e.Length, 2))


def uv(a):
    a = np.asarray(a, float)
    a /= np.linalg.norm(a)
    b = np.array([1.0, 0.0, 0.0])
    if abs(b @ a) > 0.9:
        b = np.array([0.0, 1.0, 0.0])
    b = b - a * (b @ a)
    b /= np.linalg.norm(b)
    return b, np.cross(a, b), a


def analyse(name, path):
    sh = Part.Shape()
    sh.read(path)
    rc = RayCaster(sh)
    faces = list(sh.Faces)
    print(f"\n{'='*74}\n{name}   faces={len(faces)}  vol={sh.Volume:.0f}\n{'='*74}")

    meta = []
    concave = []
    cyl = []
    for i, f in enumerate(faces):
        try:
            n = f.normalAt(0.5, 0.5)
        except Exception:
            n = None
        c = f.CenterOfMass
        kind = f.Surface.__class__.__name__
        rec = {"i": i, "kind": kind, "area": round(f.Area, 3),
               "c": [c.x, c.y, c.z], "n": v3(n) if n else None}
        if kind == "Plane" and n is not None:
            o = [c.x + n.x * 0.05, c.y + n.y * 0.05, c.z + n.z * 0.05]
            isc = rc.reenters(o, [n.x, n.y, n.z])
            rec["concave"] = isc
            if isc:
                concave.append(i)
        elif kind == "Cylinder":
            s = f.Surface
            radial = FreeCAD.Vector(c.x - s.Center.x, c.y - s.Center.y,
                                    c.z - s.Center.z)
            proj = radial - s.Axis.multiply(radial.dot(s.Axis))
            hole = None
            if proj.Length > 1e-6 and n is not None:
                hole = bool(proj.normalize().dot(n) < -0.5)
            rec.update({"r": round(float(s.Radius), 3),
                        "axis": v3(s.Axis), "centre": v3(s.Center),
                        "hole": hole})
            cyl.append(rec)
        meta.append(rec)

    # ---- union-find over concave faces via shared edges
    parent = {i: i for i in concave}

    def find(x):
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    def union(a, b):
        ra, rb = find(a), find(b)
        if ra != rb:
            parent[rb] = ra

    edge_faces = defaultdict(list)
    for i, f in enumerate(faces):
        if i not in parent:
            continue
        for e in f.Edges:
            edge_faces[edge_key(e)].append(i)
    for k, fl in edge_faces.items():
        for j in fl[1:]:
            union(fl[0], j)

    groups = defaultdict(list)
    for i in concave:
        groups[find(i)].append(i)

    out = []
    print(f"  concave planar faces: {len(concave)} in {len(groups)} recesses")
    for g in sorted(groups.values(), key=lambda g: -len(g)):
        if len(g) < 3:
            continue
        pts = np.array([meta[i]["c"] for i in g])
        lo, hi = pts.min(0), pts.max(0)
        size = hi - lo
        area = sum(meta[i]["area"] for i in g)
        normals = np.array([meta[i]["n"] for i in g if meta[i]["n"]])
        # open direction: the world axis least represented by the wall normals
        ax = np.abs(normals).mean(0)
        open_axis = "XYZ"[int(np.argmin(ax))]
        rec = {"n_faces": len(g), "area": round(area, 1),
               "bbox": [np.round(lo, 2).tolist(), np.round(hi, 2).tolist()],
               "size": np.round(size, 2).tolist(),
               "centre": np.round((lo + hi) / 2, 2).tolist(),
               "open_axis": open_axis,
               "normal_spread": np.round(ax, 3).tolist()}
        out.append(rec)
        print(f"    RECESS {len(g):3d} faces size={rec['size']} "
              f"centre={rec['centre']} open={open_axis} area={rec['area']}")

    out.sort(key=lambda r: -r["area"])
    holes = [c for c in cyl if c.get("hole")]
    print(f"  cylindrical: {len(holes)} hole-walls, {len(cyl)-len(holes)} bosses")
    seen = set()
    for c in sorted(holes, key=lambda x: -x["area"])[:12]:
        key = (tuple(np.round(c["axis"], 2)), c["r"],
               tuple(np.round(c["centre"], 1)))
        if key in seen:
            continue
        seen.add(key)
        print(f"    HOLE r={c['r']:5.2f} axis={c['axis']} centre={c['centre']} "
              f"area={c['area']}")

    os.makedirs(OUT_DIR, exist_ok=True)
    json.dump({"part": name, "volume": round(sh.Volume, 1),
               "recesses": out, "holes": holes, "bosses": [c for c in cyl if not c.get("hole")]},
              open(os.path.join(OUT_DIR, f"slots_{name}.json"), "w"), indent=1)


for nm in PARTS:
    p = os.path.join(STEP_DIR, f"{nm}.step")
    if os.path.exists(p):
        try:
            analyse(nm, p)
        except Exception as e:
            import traceback
            print(f"!! {nm}: {e}")
            traceback.print_exc()
    else:
        print(f"!! missing {p}")
print("\n[OK] slots done")