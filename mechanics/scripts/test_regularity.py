import Part
import Mesh

def test_regularity():
    mesh = Mesh.Mesh('/home/peacemaker/Downloads/STLs/Femur 3 v8.stl')
    shape = Part.Shape()
    shape.makeShapeFromMesh(mesh.Topology, 0.05)
    s = Part.makeSolid(shape).removeSplitter()
    
    # Run encodeRegularity
    Part.ShapeFix.encodeRegularity(s, 0.1)
    s.exportStep('/tmp/femur_regularity.step')

test_regularity()
