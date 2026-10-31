import Part
s=Part.Shape(); s.read("tmp/scblobs/chassis_body.step")
sols=sorted(s.Solids,key=lambda x:-x.Volume)
keep=sols[0]
print(f"kept vol={keep.Volume:.1f} faces={len(keep.Faces)}; dropping {len(sols)-1} solids")
keep.exportStep("exports/step/chassis_body.step")
c=Part.Shape(); c.read("exports/step/chassis_body.step")
bb=c.BoundBox
print("re-read:",len(c.Solids),"solid(s) closed=",c.isClosed(),"bbox",[round(v,1) for v in (bb.XMin,bb.YMin,bb.ZMin,bb.XMax,bb.YMax,bb.ZMax)])
