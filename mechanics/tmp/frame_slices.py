import Part, FreeCAD
s=Part.read('/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/mg90s_servo_frame.step')
print("bbox",s.BoundBox)
for z in [-31,-25,-20,-15,-12,-10,-8,-5,-3,-1,0]:
    sec=s.slice(FreeCAD.Vector(0,0,1),z)
    if not sec: print(z,"none"); continue
    bb=sec[0].BoundBox
    for w in sec[1:]: bb.add(w.BoundBox)
    print(z,"x %.2f..%.2f y %.2f..%.2f"%(bb.XMin,bb.XMax,bb.YMin,bb.YMax), "nwires",len(sec))
