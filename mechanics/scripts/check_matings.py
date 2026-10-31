import Mesh
import numpy as np

# Let's inspect the mating clevis dimensions:
# 1. Hip pitch clevis:
hip = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Hip 3 v12.stl')
# In hip, find points near pitch hole Y=17.51, Z=0
h_pts = np.array([[p.x, p.y, p.z] for p in hip.Points])
pitch_pts = h_pts[(abs(h_pts[:, 1] - 17.51) < 8) & (abs(h_pts[:, 2]) < 8)]
print("Hip pitch clevis X span:", pitch_pts[:, 0].min(), "to", pitch_pts[:, 0].max())
# Find inner and outer ear faces
print("Hip pitch clevis unique X coordinates:", np.unique(np.round(pitch_pts[:, 0], 1)))

# 2. Femur proximal pivot:
femur = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl')
f_pts = np.array([[p.x, p.y, p.z] for p in femur.Points])
f_prox = f_pts[(abs(f_pts[:, 0] - (-27.15)) < 6) & (abs(f_pts[:, 1] - 5.93) < 8)]
print("Femur proximal pivot Z span:", f_prox[:, 2].min(), "to", f_prox[:, 2].max())
print("Femur proximal pivot unique Z coordinates:", np.unique(np.round(f_prox[:, 2], 1)))

# 3. Femur distal pivot:
f_dist = f_pts[(abs(f_pts[:, 0] - 27.04) < 6) & (abs(f_pts[:, 1] - 5.93) < 8)]
print("Femur distal pivot Z span:", f_dist[:, 2].min(), "to", f_dist[:, 2].max())

# 4. Tibia knee clevis:
tibia = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Tibia 5 v2.stl')
t_pts = np.array([[p.x, p.y, p.z] for p in tibia.Points])
t_knee = t_pts[(abs(t_pts[:, 1] - 10.0) < 8) & (abs(t_pts[:, 2] - (-5.95)) < 8)]
print("Tibia knee clevis X span:", t_knee[:, 0].min(), "to", t_knee[:, 0].max())
print("Tibia knee unique X coordinates:", np.unique(np.round(t_knee[:, 0], 1)))
