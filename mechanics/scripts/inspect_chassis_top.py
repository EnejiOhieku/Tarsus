import Mesh
import numpy as np

def inspect_chassis_top_rim():
    m = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body 6 v22.stl')
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    # Points near top rim: Y > 14
    top_mask = pts[:, 1] > 14.0
    top_pts = pts[top_mask]
    print(f"Total points near top rim (Y > 14): {len(top_pts)}")
    
    # Check hole locations at top rim
    facets = np.array([f.PointIndices for f in m.Facets])
    v0 = pts[facets[:, 0]]
    v1 = pts[facets[:, 1]]
    v2 = pts[facets[:, 2]]
    mids = (v0 + v1 + v2) / 3.0
    top_facets = facets[mids[:, 1] > 14.0]
    top_mids = mids[mids[:, 1] > 14.0]
    
    # Normals
    normals = np.cross(v1 - v0, v2 - v0)
    top_normals = normals[mids[:, 1] > 14.0]
    norm_lens = np.linalg.norm(top_normals, axis=1, keepdims=True)
    top_normals = np.divide(top_normals, norm_lens, where=norm_lens > 1e-6)
    
    # Find circular holes at top rim (normals perpendicular to Y)
    hole_facets = abs(top_normals[:, 1]) < 0.1
    h_mids = top_mids[hole_facets]
    h_norms = top_normals[hole_facets]
    
    p2d = h_mids[:, [0, 2]]
    n2d = h_norms[:, [0, 2]]
    
    centers = []
    for i in range(len(p2d)):
        for R in [1.0, 1.2, 1.5]:
            c = p2d[i] + R * n2d[i]
            centers.append((round(c[0], 1), round(c[1], 1)))
            
    from collections import Counter
    counts = Counter(centers)
    print("\nTop rim screw hole centers in Chassis Body (Y > 14):")
    for c, cnt in counts.most_common(10):
        print(f"  Center (X, Z): ({c[0]:.2f}, {c[1]:.2f}), votes: {cnt}")

inspect_chassis_top_rim()
