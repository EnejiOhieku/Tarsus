import Part, FreeCAD
S="/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/"
c=Part.read(S+"chassis_body_v2.step").Solids[0]
for x,z in [(30,0),(58,0),(-58,0),(25,23.25),(25,51.25),(-25,-51.25)]:
    print("chassis",(x,z),"hole@17.9:",not c.isInside(FreeCAD.Vector(x,17.9,z),0.01,True),"pad@+2.2:",c.isInside(FreeCAD.Vector(x+2.2,17.9,z),0.01,True),"post@16:",c.isInside(FreeCAD.Vector(x+2.2,16,z),0.01,True))
f=Part.read(S+"femur_link_v2.step").Solids[0]
for x in [2.2,-2.2,30,-30]:
    print("femur",x,"hole:",not f.isInside(FreeCAD.Vector(x,-5.9,0),0.01,True),"pad:",f.isInside(FreeCAD.Vector(x+2.0,-5.9,0),0.01,True))
