import Part
import FreeCAD

def test_clean_femur():
    # Load raw mesh shape
    import Mesh
    mesh = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl')
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    print("Initial faces in femur:", len(s.Faces))
    
    # In femur, the holes at X = -27.15 and X = 27.04
    # Cut with R=1.6 cylinder (consuming the faceted hole of R~1.5)
    h1 = Part.makeCylinder(1.55, 50.0, FreeCAD.Vector(-27.15, 5.93, -25.0), FreeCAD.Vector(0, 0, 1))
    h2 = Part.makeCylinder(1.55, 50.0, FreeCAD.Vector(27.04, 5.93, -25.0), FreeCAD.Vector(0, 0, 1))
    
    # Outer cylinders at X = -27.15 and X = 27.04:
    # Outer radius is ~4.85mm. If we fuse R=4.95mm cylinder, it envelops all facet peaks!
    c1 = Part.makeCylinder(4.95, 16.0, FreeCAD.Vector(-27.15, 5.93, -8.0), FreeCAD.Vector(0, 0, 1))
    c2 = Part.makeCylinder(4.95, 16.0, FreeCAD.Vector(27.04, 5.93, -8.0), FreeCAD.Vector(0, 0, 1))
    
    s_fused = s.fuse(c1).fuse(c2).removeSplitter()
    s_clean = s_fused.cut(h1).cut(h2).removeSplitter()
    
    # Check faces
    types = {}
    for f in s_clean.Faces:
        t = type(f.Surface).__name__
        types[t] = types.get(t, 0) + 1
    print("Cleaned femur faces:", len(s_clean.Faces), types)
    s_clean.exportStep('/tmp/clean_femur.step')

test_clean_femur()
