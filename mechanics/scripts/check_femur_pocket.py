import Mesh
import numpy as np

femur = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl')
pts = np.array([[p.x, p.y, p.z] for p in femur.Points])

# Find the servo pocket in femur:
# Inner rectangular cutouts
pocket_pts = pts[(abs(pts[:, 0]) < 18) & (pts[:, 1] > -4) & (pts[:, 1] < 16) & (abs(pts[:, 2]) < 7)]
print("Pocket points:", len(pocket_pts))
print(f"Pocket X span: {pocket_pts[:, 0].min():.2f} to {pocket_pts[:, 0].max():.2f} (span: {pocket_pts[:, 0].ptp():.2f})")
print(f"Pocket Y span: {pocket_pts[:, 1].min():.2f} to {pocket_pts[:, 1].max():.2f} (span: {pocket_pts[:, 1].ptp():.2f})")
print(f"Pocket Z span: {pocket_pts[:, 2].min():.2f} to {pocket_pts[:, 2].max():.2f} (span: {pocket_pts[:, 2].ptp():.2f})")

# Check screw mounting holes for the servo in femur:
facets = np.array([f.PointIndices for f in femur.Facets])
v0 = pts[facets[:, 0]]
v1 = pts[facets[:, 1]]
v2 = pts[facets[:, 2]]
mids = (v0 + v1 + v2) / 3.0
normals = np.cross(v1 - v0, v2 - v0)
norm_lens = np.linalg.norm(normals, axis=1, keepdims=True)
normals = np.divide(normals, norm_lens, where=norm_lens > 1e-6)

# Look for small cylindrical holes in femur (R ~ 1.0)
for ax, name in enumerate(['X', 'Y', 'Z']):
    mask = abs(normals[:, ax]) < 0.1
    m = mids[mask]
    n = normals[mask]
    # Check rays
    for i in range(len(m)):
        c = m[i] + 1.0 * n[i]
        if abs(c[0]) < 20 and -2 < c[1] < 15:
            # print sample candidate
            pass
