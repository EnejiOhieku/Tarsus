import Mesh
import numpy as np

def find_circular_features(path, name):
    m = Mesh.Mesh(path)
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    facets = np.array([f.PointIndices for f in m.Facets])
    
    # Compute facet normals
    v0 = pts[facets[:, 0]]
    v1 = pts[facets[:, 1]]
    v2 = pts[facets[:, 2]]
    normals = np.cross(v1 - v0, v2 - v0)
    norm_lens = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norm_lens, where=norm_lens > 1e-6)
    
    print(f"\n==================== {name} ====================")
    
    # Check for planar facets perpendicular to major axes
    for ax_idx, ax_name in enumerate(['X', 'Y', 'Z']):
        pos_planes = []
        for d in [-1.0, 1.0]:
            mask = abs(normals[:, ax_idx] - d) < 1e-3
            if np.any(mask):
                vals = v0[mask, ax_idx]
                unique_vals = np.unique(np.round(vals, 2))
                for uv in unique_vals:
                    count = np.sum(np.abs(vals - uv) < 0.05)
                    if count > 4:
                        pos_planes.append((uv, count))
        print(f"Major planes along {ax_name}: {sorted(pos_planes)}")

find_circular_features('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl', 'Body Cover')
find_circular_features('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl', 'Femur')
find_circular_features('/home/peacemaker/Downloads/STLs/Hip 3 v12.stl', 'Hip')
find_circular_features('/home/peacemaker/Downloads/STLs/Tibia 5 v2.stl', 'Tibia')
