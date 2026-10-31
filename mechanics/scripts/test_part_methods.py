import FreeCAD
import Part

print("FreeCAD Part methods:")
print([m for m in dir(Part) if 'fix' in m.lower() or 'smooth' in m.lower() or 'convert' in m.lower() or 'surface' in m.lower() or 'approx' in m.lower() or 'shape' in m.lower() or 'face' in m.lower()])
