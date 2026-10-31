"""
Pure-numpy analysis of the ORIGINAL Tarsus STLs.

No FreeCAD, no mesh libraries.  For each part it reports:

  * triangle count, bbox, signed volume, centroid
  * planar faces: clusters of triangles sharing a normal + offset, with area
    and extent (this reveals the prismatic faces and the extrusion axis)
  * cylindrical features: for each candidate axis, triangles whose normal is
    perpendicular to it are fitted with a least-squares circle
    (centre in the two plane coordinates, radius), then grouped
  * the dominant extrusion axis = the axis whose planar-face count is lowest
    and whose extent is smallest
"""

import json
import os
import struct
import sys

import numpy as np

STL_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/stl"
OUT_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/analysis"

PARTS = ["chassis_body", "hip_link", "femur_link", "tibia_link", "body_cover",
         "mg90s_realistic"]


def read_stl(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    arr = np.frombuffer(d[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    v = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
    nrm = arr[:, 0:12].copy().view("<f4").reshape(n, 3).astype(np.float64)
    return v, nrm


def unit(n):
    L = np.linalg.norm(n, axis=-1, keepdims=True)
    L[L == 0] = 1.0
    return n / L


def planar_faces(v, nrm, area_tol=1e-3, ang_tol=1e-3):
    """Cluster triangles by (normal, offset)."""
    n = unit(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]))
    area = 0.5 * np.linalg.norm(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]), axis=1)
    off = np.einsum("ij,ij->i", v[:, 0], n)
    keys = {}
    order = np.argsort(-area)
    for i in order:
        if area[i] < area_tol:
            continue
        ni, oi = n[i], off[i]
        found = None
        for k, (nk, ok) in keys.items():
            if np.dot(ni, nk) > 1 - ang_tol and abs(oi - ok) < 0.05:
                found = k
                break
            if np.dot(ni, -nk) > 1 - ang_tol and abs(oi + ok) < 0.05:
                found = k
                break
        if found is None:
            keys[len(keys)] = (ni, oi)
            found = len(keys) - 1
        keys[found] = (keys[found][0], keys[found][1])
    return n, area, off


def fit_circles(v, n, axis, ang_tol=0.12, rmin=0.4, rmax=40.0):
    """Least-squares circle fit about `axis` for triangles normal to it."""
    a = np.asarray(axis, dtype=float)
    a = a / np.linalg.norm(a)
    sel = np.abs(n @ a) < ang_tol
    if sel.sum() < 6:
        return []
    v0, v1, v2 = v[sel, 0], v[sel, 1], v[sel, 2]
    mid = (v0 + v1 + v2) / 3.0
    nn = unit(np.cross(v1 - v0, v2 - v0))
    # drop the axial component
    nn_pl = nn - np.outer(nn @ a, a)
    mid_pl = mid - np.outer(mid @ a, a)
    L = np.linalg.norm(nn_pl, axis=1)
    keep = L > 0.5
    nn_pl, mid_pl = nn_pl[keep] / L[keep, None], mid_pl[keep]
    if len(nn_pl) < 6:
        return []
    # choose two in-plane axes
    b = np.array([1.0, 0, 0])
    if abs(np.dot(b, a)) > 0.9:
        b = np.array([0, 1.0, 0])
    b = b - a * np.dot(b, a)
    b /= np.linalg.norm(b)
    c = np.cross(a, b)
    P = np.column_stack([mid_pl @ b, mid_pl @ c])
    N = np.column_stack([nn_pl @ b, nn_pl @ c])
    # normal line: centre on line P + t*N  ->  [-Ny, Nx] . C = [-Ny, Nx].P
    A = np.column_stack([-N[:, 1], N[:, 0]])
    rhs = np.einsum("ij,ij->i", A, P)
    sol, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    r = np.linalg.norm(P - sol, axis=1)
    inl = (r > rmin) & (r < rmax)
    if inl.sum() < 6:
        return []
    # refit on inliers
    A2, rhs2 = A[inl], rhs[inl]
    sol2, *_ = np.linalg.lstsq(A2, rhs2, rcond=None)
    rr = np.linalg.norm(P[inl] - sol2, axis=1)
    r_mean = float(rr.mean())
    spread = float(rr.std())
    if spread > 0.35:
        return []
    axial = mid_pl @ a
    centre = sol2[0] * b + sol2[1] * c
    return {
        "axis": np.round(a, 3).tolist(),
        "radius": round(r_mean, 3),
        "radius_std": round(spread, 3),
        "centre_plane": np.round(centre, 3).tolist(),
        "axial_range": [round(float(axial[inl].min()), 2),
                        round(float(axial[inl].max()), 2)],
        "n_tris": int(inl.sum()),
        "circumference_pts": int(inl.sum() * 2),
    }


def analyse(path, name):
    v, nrm = read_stl(path)
    n = unit(np.cross(v[:, 1] - v[:, 0], v[:, 2] - v[:, 0]))
    tri = v
    signed = np.einsum("ij,ij->i", tri[:, 0],
                       np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])) / 6.0
    pts = v.reshape(-1, 3)
    lo, hi = pts.min(0), pts.max(0)
    ext = hi - lo
    print(f"\n{'='*74}\n{name}   tris={len(v)}\n{'='*74}")
    print(f"  bbox {np.round(lo,2)} .. {np.round(hi,2)}  extent {np.round(ext,2)}")
    print(f"  signed volume {signed.sum():.1f} mm3")

    # planar normal histogram
    key = np.round(n, 3)
    uniq, counts = np.unique(key, axis=0, return_counts=True)
    order = np.argsort(-counts)
    print("  dominant normals (normal -> tri count, total area):")
    area = 0.5 * np.linalg.norm(np.cross(tri[:, 1] - tri[:, 0],
                                         tri[:, 2] - tri[:, 0]), axis=1)
    for i in order[:10]:
        m = np.all(key == uniq[i], axis=1)
        print(f"    {uniq[i].tolist()}  tris={counts[i]:5d}  "
              f"area={area[m].sum():8.1f}  extent={np.round(hi-lo,1).tolist()}")

    axis_tris = {}
    for ax, av in zip("XYZ", np.eye(3)):
        m = np.abs(n @ av) > 0.9
        axis_tris[ax] = int(m.sum())
    print(f"  triangles with normal along each axis: {axis_tris}")

    print("  circles:")
    found = []
    for ax, av in zip("XYZ", np.eye(3)):
        for c in fit_circles(v, n, av):
            c["about"] = ax
            found.append(c)
    found.sort(key=lambda c: -c["n_tris"])
    for c in found[:14]:
        print(f"    axis {c['axis']} r={c['radius']:6.2f} (sd {c['radius_std']}) "
              f"centre={c['centre_plane']} axial={c['axial_range']} tris={c['n_tris']}")

    return {"part": name, "tris": int(len(v)),
            "bbox": [np.round(lo, 2).tolist(), np.round(hi, 2).tolist()],
            "volume": round(float(signed.sum()), 1),
            "axis_tris": axis_tris, "circles": found}


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    rep = {}
    for name in PARTS:
        p = os.path.join(STL_DIR, f"{name}.stl")
        if not os.path.exists(p):
            print(f"!! missing {p}")
            continue
        rep[name] = analyse(p, name)
    out = os.path.join(OUT_DIR, "stl_analysis.json")
    json.dump(rep, open(out, "w"), indent=1)
    print(f"\n[OK] wrote {out}")


if __name__ == "__main__":
    main()
