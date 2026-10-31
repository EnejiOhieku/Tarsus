import Part, FreeCAD
s=Part.Shape(); s.read("exports/step/mg90s_realistic.step")
so=s.Solids[0]; bb=so.BoundBox
print("bbox", [round(v,2) for v in (bb.XMin,bb.YMin,bb.ZMin,bb.XMax,bb.YMax,bb.ZMax)])
cyls=[]
for f in so.Faces:
    if str(f.Surface.__class__.__name__)=="Cylinder":
        ax=f.Surface.Axis; r=f.Surface.Radius
        cyls.append((round(r,2), (round(ax.x,2),round(ax.y,2),round(ax.z,2)), (round(f.CenterOfMass.x,1),round(f.CenterOfMass.y,1),round(f.CenterOfMass.z,1)), round(f.Area,1)))
from collections import Counter
big=[c for c in cyls if c[0]>2.0]
print("cyl radii histogram:", Counter(c[0] for c in cyls).most_common(10))
print("largest cylinders (r>2):")
for c in sorted(big, key=lambda x:-x[3])[:8]: print("  ", c)
# planar faces with large area -> mounting faces
planes=[(round(f.Area,1), (round(f.Surface.Axis.x,2),round(f.Surface.Axis.y,2),round(f.Surface.Axis.z,2)), (round(f.CenterOfMass.x,1),round(f.CenterOfMass.y,1),round(f.CenterOfMass.z,1))) for f in so.Faces if str(f.Surface.__class__.__name__)=="Plane"]
print("largest planes:")
for p in sorted(planes,key=lambda x:-x[0])[:6]: print("  ", p)
