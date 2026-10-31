import Mesh
import numpy as np

def detect_cylinders(path, name):
    m = Mesh.Mesh(path)
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    facets = np.array([f.PointIndices for f in m.Facets])
    
    # Compute facet normals & midpoints
    v0 = pts[facets[:, 0]]
    v1 = pts[facets[:, 1]]
    v2 = pts[facets[:, 2]]
    mids = (v0 + v1 + v2) / 3.0
    normals = np.cross(v1 - v0, v2 - v0)
    norm_lens = np.linalg.norm(normals, axis=1, keepdims=True)
    normals = np.divide(normals, norm_lens, where=norm_lens > 1e-6)
    
    print(f"\n==================== CYLINDERS IN {name} ====================")
    # Check for cylinders along X, Y, Z
    for ax_idx, ax_name, (u, v) in [(0, 'X', (1, 2)), (1, 'Y', (0, 2)), (2, 'Z', (0, 1))]:
        # Facets whose normal is perpendicular to axis (i.e. normal[ax_idx] == 0)
        mask = abs(normals[:, ax_idx]) < 0.1
        f_mids = mids[mask]
        f_norms = normals[mask]
        
        # Project mids onto 2D plane (u, v)
        # Normal line: mid + t * norm passes through center (cu, cv)
        # So: (cu - mid_u)*norm_v - (cv - mid_v)*norm_u = 0
        # Let's cluster or vote for centers
        if len(f_mids) < 6:
            continue
            
        # Group candidate points
        # Test known candidate centers
        p2d = f_mids[:, [u, v]]
        n2d = f_norms[:, [u, v]]
        
        # Let's sample pairs of rays and find intersections
        candidates = []
        for i in range(0, min(len(p2d), 300), 5):
            for j in range(i+1, min(len(p2d), 300), 5):
                # Det of normal directions
                det = n2d[i, 0]*n2d[j, 1] - n2d[i, 1]*n2d[j, 0]
                if abs(det) > 0.3: # significant angle
                    # Solve p_i + t_i * n_i = p_j + t_j * n_j
                    A = np.column_stack([n2d[i], -n2d[j]])
                    b = p2d[j] - p2d[i]
                    t = np.linalg.solve(A, b)
                    center = p2d[i] + t[0] * n2d[i]
                    rad = np.linalg.norm(p2d[i] - center)
                    if 0.5 < rad < 35.0:
                        candidates.append((round(center[0], 1), round(center[1], 1), round(rad, 1)))
        
        # Count frequency of candidate centers
        if candidates:
            from collections import Counter
            counts = Counter(candidates)
            common = [c for c, n in counts.most_common(12) if n >= 5]
            if common:
                print(f"  Axis {ax_name}:")
                for c in common[:8]:
                    coords = ['*', '*', '*']
                    coords[u] = str(c[0])
                    coords[v] = str(c[1])
                    print(f"    Radius {c[2]}mm at ({coords[0]}, {coords[1]}, {coords[2]}), votes={counts[c]}")

for name, path in [
    ('Body Cover', '/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl'),
    ('Femur', '/home/peacemaker/Downloads/STLs/Femur 3 v8.stl'),
    ('Hip', '/home/peacemaker/Downloads/STLs/Hip 3 v12.stl'),
    ('Tibia', '/home/peacemaker/Downloads/STLs/Tibia 5 v2.stl'),
    ('Body', '/home/peacemaker/Downloads/STLs/Body 6 v22.stl'),
]:
    detect_cylinders(path, name)
