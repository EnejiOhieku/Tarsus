import Part, FreeCAD
for n in ["femur_link.step","femur_link_v2.step"]:
    s=Part.read('/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/'+n).Solids[0]
    print(n,"bbox",s.BoundBox,"vol %.1f"%s.Volume)
    for x in [-1.0,-0.5,0.0,0.5,1.0]:
        sec=s.slice(FreeCAD.Vector(1,0,0),x)
        f=Part.makeFace(sec,"Part::FaceMakerBullseye")
        print("  x %5.2f wires %d area %.2f"%(x,len(sec),f.Area))
