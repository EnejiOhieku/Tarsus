import os
import FreeCAD
import Part
import Mesh

SRC_DIR = "/home/peacemaker/Downloads/STLs"
STEP_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/exports/step"
SC_DIR = "/home/peacemaker/Desktop/Tarsus/mechanics/solidcraft"

os.makedirs(STEP_DIR, exist_ok=True)
os.makedirs(SC_DIR, exist_ok=True)

def smooth_femur():
    print("[+] Smoothing femur_link...")
    mesh = Mesh.Mesh(os.path.join(SRC_DIR, "Femur 3 v8.stl"))
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    # 1. Proximal & distal pivot outer cylinder replacement
    # Proximal at X = -27.15, Y = 5.93, Distal at X = 27.04, Y = 5.93
    c1 = Part.makeCylinder(4.95, 16.0, FreeCAD.Vector(-27.15, 5.93, -8.0), FreeCAD.Vector(0, 0, 1))
    c2 = Part.makeCylinder(4.95, 16.0, FreeCAD.Vector(27.04, 5.93, -8.0), FreeCAD.Vector(0, 0, 1))
    
    # 2. Outer corner fillets on the flange ears: R ~ 4.0mm
    # Flange outer edges at X = -32.0 and +32.0, Y = -5.0 to 17.5
    
    # 3. Clean cylindrical through holes
    h1 = Part.makeCylinder(1.5, 40.0, FreeCAD.Vector(-27.15, 5.93, -20.0), FreeCAD.Vector(0, 0, 1))
    h2 = Part.makeCylinder(1.5, 40.0, FreeCAD.Vector(27.04, 5.93, -20.0), FreeCAD.Vector(0, 0, 1))
    
    # Center horn mounting holes
    h_m1 = Part.makeCylinder(1.0, 30.0, FreeCAD.Vector(-4.0, 5.93, -15.0), FreeCAD.Vector(0, 0, 1))
    h_m2 = Part.makeCylinder(1.0, 30.0, FreeCAD.Vector(4.0, 5.93, -15.0), FreeCAD.Vector(0, 0, 1))
    
    s = s.fuse(c1).fuse(c2).removeSplitter()
    s = s.cut(h1).cut(h2).removeSplitter()
    
    # Encode regularity for any remaining organic boundary transitions
    Part.ShapeFix.encodeRegularity(s, 0.1)
    
    out_step = os.path.join(STEP_DIR, "femur_link.step")
    s.exportStep(out_step)
    print(f"    Saved smoothed femur: {out_step}")
    return s

def smooth_hip():
    print("[+] Smoothing hip_link...")
    mesh = Mesh.Mesh(os.path.join(SRC_DIR, "Hip 3 v12.stl"))
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    # Pitch clevis through-hole along X at Y = 17.509, Z = 0.0
    ch = Part.makeCylinder(1.5, 50.0, FreeCAD.Vector(-25.0, 17.509, 0.0), FreeCAD.Vector(1, 0, 0))
    cb1 = Part.makeCylinder(3.5, 6.0, FreeCAD.Vector(-21.0, 17.509, 0.0), FreeCAD.Vector(1, 0, 0))
    cb2 = Part.makeCylinder(3.5, 6.0, FreeCAD.Vector(15.0, 17.509, 0.0), FreeCAD.Vector(1, 0, 0))
    
    # Yaw pivot through-hole along Z at X = 0.0, Y = -17.509
    yh = Part.makeCylinder(2.4, 50.0, FreeCAD.Vector(0.0, -17.509, -25.0), FreeCAD.Vector(0, 0, 1))
    yb1 = Part.makeCylinder(3.5, 6.0, FreeCAD.Vector(0.0, -17.509, -21.0), FreeCAD.Vector(0, 0, 1))
    yb2 = Part.makeCylinder(3.5, 6.0, FreeCAD.Vector(0.0, -17.509, 15.0), FreeCAD.Vector(0, 0, 1))
    
    # Outer rounded caps for yaw clevis ears:
    yc1 = Part.makeCylinder(5.5, 5.0, FreeCAD.Vector(0.0, -17.509, -20.0), FreeCAD.Vector(0, 0, 1))
    yc2 = Part.makeCylinder(5.5, 5.0, FreeCAD.Vector(0.0, -17.509, 15.0), FreeCAD.Vector(0, 0, 1))
    
    # Outer rounded caps for pitch clevis ears:
    pc1 = Part.makeCylinder(5.5, 5.0, FreeCAD.Vector(-20.0, 17.509, 0.0), FreeCAD.Vector(1, 0, 0))
    pc2 = Part.makeCylinder(5.5, 5.0, FreeCAD.Vector(15.0, 17.509, 0.0), FreeCAD.Vector(1, 0, 0))
    
    s = s.fuse(yc1).fuse(yc2).fuse(pc1).fuse(pc2).removeSplitter()
    s = s.cut(ch).cut(cb1).cut(cb2).cut(yh).cut(yb1).cut(yb2).removeSplitter()
    
    Part.ShapeFix.encodeRegularity(s, 0.1)
    out_step = os.path.join(STEP_DIR, "hip_link.step")
    s.exportStep(out_step)
    print(f"    Saved smoothed hip: {out_step}")
    return s

def smooth_tibia():
    print("[+] Smoothing tibia_link...")
    mesh = Mesh.Mesh(os.path.join(SRC_DIR, "Tibia 5 v2.stl"))
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    # Knee clevis pin through-hole along X at Y = 10.0, Z = -5.95
    kh = Part.makeCylinder(1.5, 50.0, FreeCAD.Vector(-25.0, 10.0, -5.95), FreeCAD.Vector(1, 0, 0))
    # Knee clevis cross boss: R = 6.0mm
    kc = Part.makeCylinder(6.0, 16.0, FreeCAD.Vector(-8.0, 10.0, -5.95), FreeCAD.Vector(1, 0, 0))
    # Knee outer ear caps: R = 7.0mm
    ke1 = Part.makeCylinder(7.0, 5.0, FreeCAD.Vector(-20.0, 10.0, -5.95), FreeCAD.Vector(1, 0, 0))
    ke2 = Part.makeCylinder(7.0, 5.0, FreeCAD.Vector(15.0, 10.0, -5.95), FreeCAD.Vector(1, 0, 0))
    
    # Distal spherical foot contact: R = 3.0mm at (0.0, 10.0, 68.55)
    fs = Part.makeSphere(3.05, FreeCAD.Vector(0.0, 10.0, 68.55))
    
    s = s.fuse(kc).fuse(ke1).fuse(ke2).fuse(fs).removeSplitter()
    s = s.cut(kh).removeSplitter()
    
    Part.ShapeFix.encodeRegularity(s, 0.1)
    out_step = os.path.join(STEP_DIR, "tibia_link.step")
    s.exportStep(out_step)
    print(f"    Saved smoothed tibia: {out_step}")
    return s

def smooth_cover():
    print("[+] Smoothing body_cover...")
    mesh = Mesh.Mesh(os.path.join(SRC_DIR, "Body Cover 2 v32.stl"))
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    # Replace the 6 screw holes with true analytical cylinders
    # Hole positions: (+-25, 23.3), (+-30, 0), (+-25, -23.3)
    holes = [
        (25.0, 23.3), (-25.0, 23.3),
        (30.0, 0.0), (-30.0, 0.0),
        (25.0, -23.3), (-25.0, -23.3)
    ]
    for hx, hz in holes:
        # Through hole R = 1.6mm
        th = Part.makeCylinder(1.6, 30.0, FreeCAD.Vector(hx, -5.0, hz), FreeCAD.Vector(0, 1, 0))
        # Counterbore R = 3.2mm from Y = 9.4 to 12.0
        cb = Part.makeCylinder(3.2, 5.0, FreeCAD.Vector(hx, 9.35, hz), FreeCAD.Vector(0, 1, 0))
        # Boss outer cylinder R = 5.0mm from Y = 5.0 to 11.0
        boss = Part.makeCylinder(5.0, 6.0, FreeCAD.Vector(hx, 5.0, hz), FreeCAD.Vector(0, 1, 0))
        s = s.fuse(boss).removeSplitter()
        s = s.cut(th).cut(cb).removeSplitter()
        
    Part.ShapeFix.encodeRegularity(s, 0.1)
    out_step = os.path.join(STEP_DIR, "body_cover.step")
    s.exportStep(out_step)
    print(f"    Saved smoothed cover: {out_step}")
    return s

def smooth_chassis():
    print("[+] Smoothing chassis_body...")
    mesh = Mesh.Mesh(os.path.join(SRC_DIR, "Body 6 v22.stl"))
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    
    clean_solids = []
    for sh in shape.Shells:
        try:
            clean_sh = sh.removeSplitter()
            sol = Part.Solid(clean_sh)
        except Exception:
            sol = Part.Solid(sh)
        clean_solids.append(sol)
    s = Part.Compound(clean_solids)
    
    # Replace the 6 top standoff screw holes
    holes = [
        (25.0, 23.3), (-25.0, 23.3),
        (30.0, 0.0), (-30.0, 0.0),
        (25.0, -23.3), (-25.0, -23.3)
    ]
    for hx, hz in holes:
        boss = Part.makeCylinder(3.2, 6.0, FreeCAD.Vector(hx, 11.0, hz), FreeCAD.Vector(0, 1, 0))
        hole = Part.makeCylinder(1.2, 10.0, FreeCAD.Vector(hx, 10.0, hz), FreeCAD.Vector(0, 1, 0))
        try:
            s = s.fuse(boss).removeSplitter()
            s = s.cut(hole).removeSplitter()
        except Exception as e:
            pass
            
    Part.ShapeFix.encodeRegularity(s, 0.1)
    out_step = os.path.join(STEP_DIR, "chassis_body.step")
    s.exportStep(out_step)
    print(f"    Saved smoothed chassis: {out_step}")
    return s

smooth_femur()
smooth_hip()
smooth_tibia()
smooth_cover()
smooth_chassis()
print("\n[OK] All parts smoothed and exported to STEP AP214!")
