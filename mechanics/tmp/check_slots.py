import Part, FreeCAD, math
c=Part.read("/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/chassis_body_v2.step").Solids[0]
for a in [0,59.6,-59.6,180,120.4,-120.4]:
    r=math.radians(a); p=FreeCAD.Vector(22*math.cos(r),-2.5,22*math.sin(r)); q=FreeCAD.Vector(28*math.cos(r),-2.5,28*math.sin(r))
    print(a,"slot open:",not c.isInside(p,0.01,True),"floor beside:",c.isInside(q,0.01,True))
