import Mesh
import numpy as np

def inspect_cover_surfaces():
    m = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl')
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    
    # Check Y=0 vs Y=11
    facets = np.array([f.PointIndices for f in m.Facets])
    v0 = pts[facets[:, 0]]
    v1 = pts[facets[:, 1]]
    v2 = pts[facets[:, 2]]
    normals = np.cross(v1 - v0, v2 - v0)
    norm_lens = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norm_lens, where=norm_lens > 1e-6)
    
    # Check normal of facets at Y=0
    mask_y0 = (v0[:, 1] < 0.1) & (v1[:, 1] < 0.1) & (v2[:, 1] < 0.1)
    print("Normal at Y=0 (sample 5):", normals[mask_y0][:5])
    
    # Check normal of facets at Y=11
    mask_y11 = (v0[:, 1] > 10.9) & (v1[:, 1] > 10.9) & (v2[:, 1] > 10.9)
    print("Normal at Y=11 (sample 5):", normals[mask_y11][:5])
    
    # Check volume and hollow cavity:
    # Does the cover have a hollow underside?
    # Let's see points between Y=0 and Y=5 inside the perimeter
    mid_pts = pts[(pts[:, 1] > 1.0) & (pts[:, 1] < 9.0)]
    print(f"Points between Y=1 and Y=9: {len(mid_pts)}")

inspect_cover_surfaces()
