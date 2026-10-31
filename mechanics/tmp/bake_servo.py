import Part, FreeCAD, math
s=Part.Shape(); s.read("exports/step/mg90s_realistic.step")
so=s.Solids[0]
# spline tip: max Y over the spline-tooth cylinders (r~2.45)
ys=[]
for f in so.Faces:
    if str(f.Surface.__class__.__name__)=="Cylinder" and abs(f.Surface.Radius-2.45)<0.1:
        bb=f.BoundBox; ys.append(bb.YMax)
spline_y=max(ys) if ys else 21.4
print("spline tip y =", round(spline_y,2))
m=FreeCAD.Matrix(); m.rotateX(math.radians(90)); m.move(FreeCAD.Vector(-9.1,0.0,-spline_y))
so2=so.transformGeometry(m)
bb=so2.BoundBox
print("bbox", [round(v,2) for v in (bb.XMin,bb.YMin,bb.ZMin,bb.XMax,bb.YMax,bb.ZMax)])
print("solids", len(so2.Solids), "closed", so2.isClosed(), "vol", round(so2.Volume,1))
so2.exportStep("exports/step/mg90s_servo_frame.step")
