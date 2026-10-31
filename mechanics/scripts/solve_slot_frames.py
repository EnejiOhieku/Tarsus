"""
Pocket frame solver (FreeCAD headless).

For every recess found by the ray-cast + adjacency pass, solve the ORIENTED BOX
that bounds it:

  * take the recess faces' outward normals
  * cluster them into directions (|n_i . n_j| > 0.97)
  * keep the three mutually orthogonal directions  -> the pocket's axes
  * project every recess face vertex onto those axes -> extents
  * origin = box centre, size = extents, plus the open face

That is the frame a servo has to be dropped into.
"""

import json
import os
from collections import defaultdict

import FreeCAD
import Part
import numpy as np

STEP_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"
OUT_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/analysis"

PARTS = [
    ("chassis_body", 100.0),
    ("hip_link", 40.0),
    ("femur_link", 20.0),
    ("tibia_link", 40.0),
    ("body_cover", 60.0),
]


class RayCaster:
    def __init__(self, shape, tol=0.08):
        verts, tris = shape.tessellate(tol)
        V = np.array([[p.x, p.y, p.z] for p in verts], float)
        T = np.array(tris, int)
        self.A, self.B, self.C = V[T[:, 0]], V[T[:, 1]], V[T[:, 2]]
        self.e1, self.e2 = self.B - self.A, self.C - self.A

    def reenters(self, O, D, eps=0.05):
        O = np.asarray(O, float)
        D = np.asarray(D, float)
        D /= np.linalg.norm(D)
        h = np.cross(D, self.e2)
        a = np.einsum("ij,ij->i", self.e1, h)
        ok = np.abs(a) > 1e-12
        f = np.zeros_like(a)
        f[ok] = 1.0 / a[ok]
        s = O - self.A
        u = f * np.einsum("ij,ij->i", s, h)
        ok &= (u >= 0) & (u <= 1)
        q = np.cross(s, self.e1)
        v = f * np.dot(q, D)
        ok &= (v >= 0) & (u + v <= 1)
        t = f * np.einsum("ij,ij->i", self.e2, q)
        ok &= (t > eps) & (t < 5000)
        return bool(ok.any())


def ek(e):
    p = e.CenterOfMass
    return (round(p.x, 2), round(p.y, 2), round(p.z, 2), round(e.Length, 2))


def cluster_normals(ns, tol=0.97):
    groups = []
    for n in ns:
        for g in groups:
            if abs(float(np.dot(n, g[0]))) > tol:
                g.append(n)
                break
        else:
            groups.append([n])
    return groups


def solve_box(faces):
    """Oriented box of a set of B-Rep faces."""
    ns, pts = [], []
    for f in faces:
        try:
            n = f.normalAt(0.5, 0.5)
        except Exception:
            continue
        if n is None:
            continue
        ns.append(np.array([n.x, n.y, n.z]))
        for e in f.Vertexes:
            pts.append([e.Point.x, e.Point.y, e.Point.z])
    if len(ns) < 3 or len(pts) < 4:
        return None
    ns = np.array([n / np.linalg.norm(n) for n in ns])
    pts = np.array(pts)

    groups = sorted(cluster_normals(ns), key=len, reverse=True)
    axes = []
    for g in groups:
        a = g[0] / np.linalg.norm(g[0])
        if all(abs(float(np.dot(a, b))) < 0.15 for b in axes):
            axes.append(a)
        if len(axes) == 3:
            break
    if len(axes) < 3:
        # complete the basis if the pocket only exposes 2 wall directions
        for cand in [[1, 0, 0], [0, 1, 0], [0, 0, 1]]:
            c = np.array(cand, float)
            if all(abs(float(np.dot(c, b))) < 0.15 for b in axes):
                axes.append(c)
            if len(axes) == 3:
                break
    if len(axes) < 3:
        return None

    A = np.column_stack(axes[:3])
    # make it a proper rotation
    if np.linalg.det(A) < 0:
        A[:, 2] *= -1
    proj = pts @ A
    lo, hi = proj.min(0), proj.max(0)
    centre = A @ ((lo + hi) / 2)
    size = hi - lo
    return {"axes": np.round(A, 3).tolist(),
            "centre": np.round(centre, 2).tolist(),
            "size": np.round(size, 2).tolist(),
            "n_faces": len(faces)}


def analyse(name, min_area):
    sh = Part.Shape()
    sh.read(os.path.join(STEP_DIR, f"{name}.step"))
    rc = RayCaster(sh)
    faces = list(sh.Faces)

    concave = {}
    for i, f in enumerate(faces):
        if f.Surface.__class__.__name__ != "Plane":
            continue
        try:
            n = f.normalAt(0.5, 0.5)
        except Exception:
            continue
        c = f.CenterOfMass
        o = [c.x + n.x * 0.06, c.y + n.y * 0.06, c.z + n.z * 0.06]
        if rc.reenters(o, [n.x, n.y, n.z]):
            concave[i] = True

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

    em = defaultdict(list)
    for i in concave:
        for e in faces[i].Edges:
            em[ek(e)].append(i)
    for k, fl in em.items():
        for j in fl[1:]:
            union(fl[0], j)

    groups = defaultdict(list)
    for i in concave:
        groups[find(i)].append(i)

    print(f"\n{'='*76}\n{name}   {len(faces)} faces, {len(concave)} concave, "
          f"{len(groups)} recesses\n{'='*76}")
    recs = []
    for g in groups.values():
        area = sum(faces[i].Area for i in g)
        if area < min_area:
            continue
        box = solve_box([faces[i] for i in g])
        if not box:
            continue
        box["area"] = round(area, 1)
        recs.append(box)
        print(f"  pocket area={box['area']:8.1f} size={box['size']} "
              f"centre={box['centre']} faces={box['n_faces']}")
        for a in box["axes"]:
            print(f"        axis {a}")

    recs.sort(key=lambda r: -r["area"])
    json.dump({"part": name, "pockets": recs},
              open(os.path.join(OUT_DIR, f"frames_{name}.json"), "w"), indent=1)


os.makedirs(OUT_DIR, exist_ok=True)
for nm, ma in PARTS:
    if os.path.exists(os.path.join(STEP_DIR, f"{nm}.step")):
        try:
            analyse(nm, ma)
        except Exception as e:
            import traceback
            print(f"!! {nm}: {e}")
            traceback.print_exc()
print("\n[OK] frames done")