import Part
s=Part.Shape(); s.read("exports/step/femur_link.step")
so=s.Solids[0]
bb=so.BoundBox
print("bbox", [round(v,2) for v in (bb.XMin,bb.YMin,bb.ZMin,bb.XMax,bb.YMax,bb.ZMax)])
# holes: cylindrical faces (planar facets dominate; list any true cylinders)
for f in so.Faces:
    t=str(f.Surface.__class__.__name__)
    if t!="Plane":
        c=f.CenterOfMass
        print(f"  {t} r~{getattr(f.Surface,'Radius',0):.2f} center=({c.x:.2f},{c.y:.2f},{c.z:.2f}) area={f.Area:.1f}")
# slice at a few heights to find the servo pocket
import FreeCAD
for y in (0,3,6,9,12,15):
    sec=so.section(FreeCAD.Vector(0,1,0), y)
    xs=[]
    for w in sec.Wires:
        pts=[v.Point for v in w.Vertexes]
        xs.append((round(min(p.x for p in pts),1), round(max(p.x for p in pts),1), round(min(p.z for p in pts),1), round(max(p.z for p in pts),1)))
    print(f"  Y={y}: {sorted(xs)}")
