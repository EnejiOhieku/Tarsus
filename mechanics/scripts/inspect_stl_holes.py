import Mesh
import numpy as np

def analyze_mesh(path, name):
    m = Mesh.Mesh(path)
    pts = np.array([[p.x, p.y, p.z] for p in m.Points])
    print(f"=== {name} ({len(pts)} vertices, {m.CountFacets} facets) ===")
    print(f"  X: [{pts[:,0].min():.2f}, {pts[:,0].max():.2f}] (span: {pts[:,0].ptp():.2f})")
    print(f"  Y: [{pts[:,1].min():.2f}, {pts[:,1].max():.2f}] (span: {pts[:,1].ptp():.2f})")
    print(f"  Z: [{pts[:,2].min():.2f}, {pts[:,2].max():.2f}] (span: {pts[:,2].ptp():.2f})")

analyze_mesh('/home/peacemaker/Downloads/STLs/Body 6 v22.stl', 'Body')
analyze_mesh('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl', 'Cover')
analyze_mesh('/home/peacemaker/Downloads/STLs/Hip 3 v12.stl', 'Hip')
analyze_mesh('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl', 'Femur')
analyze_mesh('/home/peacemaker/Downloads/STLs/Tibia 5 v2.stl', 'Tibia')
