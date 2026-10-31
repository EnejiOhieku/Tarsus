import Mesh
import numpy as np

m = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl')
pts = np.array([[p.x, p.y, p.z] for p in m.Points])
r2d = np.sqrt(pts[:, 0]**2 + pts[:, 2]**2)
print("Min distance from (0,0) in XZ plane:", r2d.min())
print("Max distance from (0,0) in XZ plane:", r2d.max())
