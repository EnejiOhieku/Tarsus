import Part, FreeCAD
s=Part.read('/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/mg90s_servo_frame.step')
for z in [-14.5,-14.2,-14.0,-13.8,-13.6,-13.4,-13.3,-13.2,-13.1,-13.0,-12.0,-11.0,-10.6,-10.4,-10.2]:
    sec=s.slice(FreeCAD.Vector(0,0,1),z); bb=sec[0].BoundBox
    for w in sec[1:]: bb.add(w.BoundBox)
    print(z,"x %.2f..%.2f"%(bb.XMin,bb.XMax))
