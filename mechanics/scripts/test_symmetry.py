import numpy as np

# Chassis top rim screw holes:
chassis_holes = np.array([
    [ 25.0, 23.3],
    [-25.0, 23.3],
    [ 30.0,  0.0],
    [-30.0,  0.0],
    [ 25.0, -23.3],
    [-25.0, -23.3]
])

# Cover screw holes in raw STL:
cover_holes = np.array([
    [ 25.0, 23.3],
    [-25.0, 23.3],
    [ 30.0,  0.0],
    [-30.0,  0.0],
    [ 25.0, -23.3],
    [-25.0, -23.3]
])

print("Raw Cover holes equal Chassis holes?", np.allclose(sorted(chassis_holes.tolist()), sorted(cover_holes.tolist())))

# What rotations preserve the 6 hole locations?
# The 6 holes have 2-fold symmetry (180 deg) and bilateral symmetry:
# Holes:
# (30, 0), (-30, 0)
# (25, 23.3), (-25, 23.3)
# (25, -23.3), (-25, -23.3)

# Transformations:
# 1. Identity: X -> X, Z -> Z
# 2. 180 deg around Y: X -> -X, Z -> -Z (preserves all 6 holes!)
# 3. Mirror X: X -> -X, Z -> Z (preserves all 6 holes!)
# 4. Mirror Z: X -> X, Z -> -Z (preserves all 6 holes!)

# In 3D:
# Flip upside down: rotate 180 deg about X (Y -> -Y, Z -> -Z)
# Or rotate 180 deg about Z (X -> -X, Y -> -Y)
print("Symmetry analysis complete.")
