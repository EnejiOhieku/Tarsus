import Mesh
import numpy as np

def check_visor():
    cover = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body Cover 2 v32.stl')
    chassis = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Body 6 v22.stl')
    
    # In cover, find the visor or asymmetric features
    # Check bounds along X, Y, Z
    pts = np.array([[p.x, p.y, p.z] for p in cover.Points])
    print("Cover Z min:", pts[:,2].min(), "Z max:", pts[:,2].max())
    
    # Look at points with max Y at Z > 0 vs Z < 0
    pos_z_pts = pts[pts[:, 2] > 20]
    neg_z_pts = pts[pts[:, 2] < -20]
    print(f"Cover pts with Z > 20: {len(pos_z_pts)}, max Y: {pos_z_pts[:,1].max():.2f}")
    print(f"Cover pts with Z < -20: {len(neg_z_pts)}, max Y: {neg_z_pts[:,1].max():.2f}")
    
    # In chassis, check front vs back
    c_pts = np.array([[p.x, p.y, p.z] for p in chassis.Points])
    c_pos_z = c_pts[c_pts[:, 2] > 20]
    c_neg_z = c_pts[c_pts[:, 2] < -20]
    print(f"Chassis pts with Z > 20: {len(c_pos_z)}, max Y: {c_pos_z[:,1].max():.2f}")
    print(f"Chassis pts with Z < -20: {len(c_neg_z)}, max Y: {c_neg_z[:,1].max():.2f}")

check_visor()
