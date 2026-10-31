"""
RANSAC cylinder/hole extraction from the ORIGINAL Tarsus STLs (pure numpy).

For each candidate hinge axis (X/Y/Z and every distinct face normal) the
triangles whose normal is perpendicular to that axis are projected to 2D and
searched for circles by RANSAC:

    * two side-wall triangles define two lines, mid + t * n
    * for a HOLE wall the outward normal points at the axis, for a BOSS away
    * their intersection is a candidate centre; count inliers (|dist - r| tol)
    * keep the best circle, remove its inliers, repeat

Output per part: list of holes/bosses as (axis, radius, centre, axial extent).
"""

import json
import os
import struct

import numpy as np

STL_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/stl"
OUT_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/analysis"
PARTS = ["hip_link", "femur_link", "tibia_link", "body_cover", "chassis_body",
         "mg90s_realistic"]

RNG = np.random.default_rng(7)


def read_stl(path):
    d = open(path, "rb").read()
    n = struct.unpack("<I", d[80:84])[0]
    arr = np.frombuffer(d[84:84 + n * 50], dtype=np.uint8).reshape(n, 50)
    v = arr[:, 12:48].copy().view("<f4").reshape(n, 3, 3).astype(np.float64)
    return v


def unit(x, ax=-1):
    L = np.linalg.norm(x, axis=ax, keepdims=True)
    L[L == 0] = 1.0
    return x / L


def inplane(a):
    b = np.array([1.0, 0.0, 0.0])
    if abs(b @ a) > 0.9:
        b = np.array([0.0, 1.0, 0.0])
    b = b - a * (b @ a)
    b /= np.linalg.norm(b)
    return b, np.cross(a, b)


def ransac_circles(v, axis, ang_tol=0.1, rmin=0.5, rmax=30.0,
                   n_iter=4000, tol=0.25, min_in=10):
    a = np.asarray(axis, float)
    a = a / np.linalg.norm(a)
    tri = v
    n = unit(np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0]))
    sel = np.abs(n @ a) < ang_tol
    if sel.sum() < min_in:
        return []
    t = tri[sel]
    mid = t.mean(1)
    nn = unit(np.cross(t[:, 1] - t[:, 0], t[:, 2] - t[:, 0]))
    b, c = inplane(a)
    P = np.column_stack([mid @ b, mid @ c])
    N = np.column_stack([nn @ b, nn @ c])
    L = np.linalg.norm(N, axis=1)
    ok = L > 0.4
    P, N = P[ok], N[ok] / L[ok, None]
    axial = mid @ a
    axial = axial[ok]

    live = np.ones(len(P), bool)
    found = []
    for _ in range(40):
        idx = np.where(live)[0]
        if len(idx) < min_in:
            break
        best = None
        Pi, Ni = P[idx], N[idx]
        for _ in range(n_iter):
            i, j = RNG.integers(0, len(idx), 2)
            if i == j:
                continue
            A = np.array([[-Ni[i, 1], Ni[i, 0]], [-Ni[j, 1], Ni[j, 0]]])
            rhs = np.array([Ni[i] @ Pi[i], Ni[j] @ Pi[j]])
            if abs(np.linalg.det(A)) < 0.35:
                continue
            cen = np.linalg.solve(A, rhs)
            r = np.linalg.norm(Pi[0] - cen)
            if not (rmin < r < rmax):
                continue
            d = np.linalg.norm(Pi - cen, axis=1)
            radial = (Pi - cen) / np.maximum(d, 1e-9)[:, None]
            align = np.abs(np.einsum("ij,ij->i", radial, Ni))
            inl = (np.abs(d - r) < tol) & (align > 0.97)
            cnt = int(inl.sum())
            if best is None or cnt > best[0]:
                best = (cnt, cen, r, inl)
        if best is None or best[0] < min_in:
            break
        cnt, cen, r, inl = best
        A2 = np.column_stack([-Ni[inl, 1], Ni[inl, 0]])
        rhs2 = np.einsum("ij,ij->i", A2, Pi[inl])
        cen2, *_ = np.linalg.lstsq(A2, rhs2, rcond=None)
        d2 = np.linalg.norm(Pi[inl] - cen2, axis=1)
        r2 = float(d2.mean())
        sd = float(d2.std())
        radial2 = (Pi[inl] - cen2) / np.maximum(d2, 1e-9)[:, None]
        dot = float(np.einsum("ij,ij->i", radial2, Ni[inl]).mean())
        kinds = "HOLE" if dot < 0 else "BOSS"
        centre3 = cen2[0] * b + cen2[1] * c
        ax_pos = axial[idx][inl]
        found.append({
            "axis": np.round(a, 3).tolist(),
            "radius": round(r2, 3), "radius_sd": round(sd, 3),
            "kind": kinds,
            "centre": np.round(centre3, 3).tolist(),
            "axial": [round(float(ax_pos.min()), 2), round(float(ax_pos.max()), 2)],
            "n": cnt,
        })
        live[idx[inl]] = False
    found.sort(key=lambda f: -f["n"])
    return found


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    rep = {}
    for name in PARTS:
        p = os.path.join(STL_DIR, f"{name}.stl")
        if not os.path.exists(p):
            continue
        v = read_stl(p)
        pts = v.reshape(-1, 3)
        lo, hi = pts.min(0), pts.max(0)
        print(f"\n{'='*74}\n{name}  tris={len(v)}  bbox {np.round(lo,1)}..{np.round(hi,1)}\n{'='*74}")
        allc = []
        for ax_name, ax in [("X", [1, 0, 0]), ("Y", [0, 1, 0]), ("Z", [0, 0, 1])]:
            for c in ransac_circles(v, ax):
                c["about"] = ax_name
                allc.append(c)
        allc.sort(key=lambda c: -c["n"])
        for c in allc[:16]:
            print(f"  {c['kind']} about {c['about']}  r={c['radius']:6.2f} "
                  f"(sd {c['radius_sd']})  centre={c['centre']}  "
                  f"axial={c['axial']}  tris={c['n']}")
        if not allc:
            print("  (no circular features found)")
        rep[name] = {"bbox": [np.round(lo, 2).tolist(), np.round(hi, 2).tolist()],
                     "circles": allc}
    json.dump(rep, open(os.path.join(OUT_DIR, "stl_circles.json"), "w"), indent=1)
    print("\n[OK] wrote stl_circles.json")


if __name__ == "__main__":
    main()
