import Part

OUT="exports/step"
for name in ["hip_link","femur_link","tibia_link"]:
    s=Part.Shape(); s.read(f"tmp/scblobs/{name}.step")
    sols=sorted(s.Solids, key=lambda x:-x.Volume)
    keep=sols[0]
    dropped=[(round(x.Volume,1), tuple(round(v,1) for v in x.BoundBox.Center)) for x in sols[1:]]
    print(f"{name}: kept vol={keep.Volume:.1f} faces={len(keep.Faces)}; dropped {dropped}")
    keep.exportStep(f"{OUT}/{name}.step")
    chk=Part.Shape(); chk.read(f"{OUT}/{name}.step")
    print(f"   re-read -> {len(chk.Solids)} solid(s), closed={chk.isClosed()}, vol={chk.Volume:.1f}")
