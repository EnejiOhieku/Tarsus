import Mesh
import numpy as np

def find_hole_centers(path, name):
    m = Mesh.Mesh(path)
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    facets = np.array([f.PointIndices for f in m.Facets])
    
    # Check vertical holes (along Y)
    # A vertical hole has facet normals in XZ plane (normal_y ~ 0)
    v0 = pts[facets[:, 0]]
    v1 = pts[facets[:, 1]]
    v2 = pts[facets[:, 2]]
    normals = np.cross(v1 - v0, v2 - v0)
    norm_lens = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norm_lens, where=norm_lens > 1e-6)
    
    # normals perpendicular to Y
    mask = abs(normals[:, 1]) < 0.1
    mids = (v0[mask] + v1[mask] + v2[mask]) / 3.0
    norms = normals[mask]
    
    # In XZ plane, find clusters where rays (mid + t*norm) intersect
    p2d = mids[:, [0, 2]] # X, Z
    n2d = norms[:, [0, 2]]
    
    # Let's find centers for R between 1.0 and 4.0
    centers = []
    for i in range(len(p2d)):
        # Ray extends inward: for a hole, normal points inward to center!
        for R in [1.5, 2.0, 2.5, 3.0, 3.5]:
            c = p2d[i] + R * n2d[i]
            centers.append((round(c[0], 1), round(c[1], 1)))
            c_opp = p2d[i] - R * n2d[i]
            centers.append((round(c_opp[0], 1), round(c_opp[1], 1)))
            
    from collections import Counter
    counts = Counter(centers)
    print(f"\n=== Top Hole Centers in {name} (X, Z) ===")
    for c, cnt in counts.most_common(12):
        if cnt > 10:
            print(f"  Center: ({c[0]:.2f}, {c[1]:.2f}), count: {cnt}")

find_hole_centers('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl', 'Body Cover')
find_hole_centers('/home/peacemaker/Downloads/STLs/Body 6 v22.stl', 'Chassis Body')
