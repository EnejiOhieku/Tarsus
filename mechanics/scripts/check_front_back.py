import Mesh
import numpy as np

chassis = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body 6 v22.stl')
cover = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl')

# In chassis, find the front vs back features at Z > 30 vs Z < -30
c_pts = np.array([[p.x, p.y, p.z] for p in chassis.Points])
# Rectangular tab on chassis rim?
# Check boundary points at Y=17 (top rim)
rim_c = c_pts[c_pts[:, 1] > 16.0]
print("Chassis top rim points: Z min =", rim_c[:, 2].min(), "Z max =", rim_c[:, 2].max())

cov_pts = np.array([[p.x, p.y, p.z] for p in cover.Points])
print("Cover points: Z min =", cov_pts[:, 2].min(), "Z max =", cov_pts[:, 2].max())
print("Cover points at max Z: X span =", cov_pts[cov_pts[:, 2] > 48, 0].ptp())
print("Cover points at min Z: X span =", cov_pts[cov_pts[:, 2] < -48, 0].ptp())
