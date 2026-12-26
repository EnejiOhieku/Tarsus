import Part, FreeCAD
s=Part.read('/home/peacemaker/Desktop/Tarsus/mechanics/exports/step/mg90s_servo_frame.step')
print("bbox",s.BoundBox)
# x extent per z, and y extent of the material at the extreme -x end
for z in [-31,-25,-20,-15,-14,-13.6,-13,-12,-11,-10.5,-10,-8,-5,-2,0,1]:
    sec=s.slice(FreeCAD.Vector(0,0,1),z)
    if not sec: print(z,"none"); continue
    bb=sec[0].BoundBox
    for w in sec[1:]: bb.add(w.BoundBox)
    print("z %6.2f x %7.2f..%7.2f y %6.2f..%6.2f"%(z,bb.XMin,bb.XMax,bb.YMin,bb.YMax))
